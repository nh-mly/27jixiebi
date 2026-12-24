#include "gravity_urdf.h"
#include "gravity_payload_urdf.h"

#include <math.h>

/* 调参只看下面这一段。
 * 所有六个数的数组，顺序都是：J0、J1、J2、J3、J4、J5（CAN0～CAN5），不含夹爪。
 * J1对应第二个数，J2对应第三个数。角度单位rad，1rad约57.3度。
 * 当前上电FREE+2kg，收到有效目标才进入模式3；负载参数见gravity_payload_urdf.c。
 * 源码改值需要重新编译烧录；调试器临时改值，重启后恢复源码值。
 */

/* 控制模式：0=位置控制，不加重力；1=自由补偿；2=固定位置保持；3=位置跟随+重力补偿；4=移动后停在哪就保持在哪。
 * 启动模式还由 manipulator_config.h 的 MANIP_GRAVITY_MODE 设置，当前为1。 */
volatile uint8_t  g_gravity_mode = 1;
volatile uint8_t  g_gravity_active = 1;
/* 参与重力补偿的轴：0x3F=全部六轴。它不是跟随选轴开关，通常保持原值。 */
volatile uint32_t g_gravity_mask = 0x3FU;

volatile uint8_t  g_gravity_reset = 0U;
volatile uint8_t  g_gravity_abort = 0U;
volatile uint8_t  g_gravity_fault = 0U;

/* 全部电机的重力倍率：1.0=100%，0.5=50%。只调一个电机时，改下面scale中对应的数。 */
volatile float g_gravity_gain = 1.0f;

/* 每个电机的重力倍率：数越大，补偿力矩幅值越大。最终倍率=gain×scale。
 * 例如只调J1，就改第二个数1.1；1.1表示110%。 */
volatile float g_gravity_scale[GRAVITY_DOF] = {1.0, 1.1, 1.3, 1.0, 1.0, 1.0};

/* 每个电机的重力补偿方向：只填1或-1。改符号会反转补偿力矩，不改变跟随方向。 */
volatile int8_t g_gravity_dir[GRAVITY_DOF] = {1, 1, 1, 1,-1, 1};

/* 每个电机的补偿力矩上限，单位N·m。当前模式3下只限制前馈，不限制位置环的总力矩。 */
volatile float g_gravity_limit[GRAVITY_DOF] = {0.2f, 28.0f, 18.0f, 8.0f, 1.0f, 0.02f};

/* 运动阻力：数越大，运动阻力越大。单位N·m/(rad/s)。模式1、4使用，当前模式3不使用。 */
volatile float g_gravity_damping[GRAVITY_DOF] = {0, 0, 0, 0, 0, 0};

/* 摩擦助力大小，单位N·m：运动后沿运动方向加力；数越大，助力越大。模式1、3使用。 */
volatile float g_gravity_friction_c[GRAVITY_DOF] = {0, 0.1, 0.1, 0.6f, 0.2f, 0};
/* 随速度增加的助力，单位N·m/(rad/s)：数越大，速度越快时增加的助力越多。0=关闭这一项。 */
volatile float g_gravity_friction_v[GRAVITY_DOF] = {0, 0, 0, 0,0.0,0};

/* 摩擦助力的启动速度，单位rad/s：速度不超过此值时不加助力；数越大，越不容易启动助力。 */
volatile float g_gravity_friction_deadband[GRAVITY_DOF] = {0.05f, 0.05f, 0.6f, 0.05f, 0.1f, 0.05f};

/* 位置保持力度：数越大，偏离保持位置后拉回的力越大。单位N·m/rad。只供模式2、4使用。 */
volatile float g_gravity_hold_kp[GRAVITY_DOF] = {0.5f, 150.0f, 100.0f, 8.0f, 10.0f, 0.0f};
/* 位置保持的阻尼：数越大，越抑制运动。单位N·m/(rad/s)。只供模式2、4使用。
 * 当前模式3的位置Kp、Kd在 manipulator_params.h，修改这里不会改变正常跟随的Kp、Kd。 */
volatile float g_gravity_hold_kd[GRAVITY_DOF] = {0.05f, 5.0f, 6.0f, 0.2f, 0.2f, 0.0f};

/* 模式2允许偏离保持位置的最大角度，单位rad；超过后中止。当前模式3不使用。 */
volatile float g_gravity_hold_err[GRAVITY_DOF] = {0.35f, 0.35f, 0.6f, 0.35f, 0.6f, 0.35f};

/* 模式4松开保持的角度，单位rad：偏离保持位置超过此值，就允许重新移动。 */
volatile float g_gravity_hold_release_err[GRAVITY_DOF] = {0.10f, 0.10f, 0.10f, 0.10f, 0.10f, 0.10f};
/* 模式4判断正在移动的速度，单位rad/s：超过此值松开保持；低于阈值且无角度超差时捕获位置。 */
volatile float g_gravity_hold_vel = 0.08f;
volatile uint8_t g_gravity_hold_active = 0U;
volatile float g_gravity_hold_target[GRAVITY_DOF];

/* 补偿逐渐加到设定值需要的时间，单位秒：越大，加力越慢。模式1、2切到0时也按此时间降力。 */
volatile float g_gravity_ramp_s = 1.0f;
/* 实际速度保护阈值，单位rad/s：任一关节速度绝对值超过此值，中止正常补偿。 */
volatile float g_gravity_max_speed = 3.0f;
/* 模式1、2、4的刹车速度边界，单位rad/s：达到此值不再施加阻尼刹车。需大于max_speed。 */
volatile float g_gravity_brake_abort_speed = 5.0f;
/* 模式1、2、4的阻尼刹车最长时间，单位秒：超时结束刹车。当前模式3故障时直接撤掉输出。 */
volatile float g_gravity_brake_timeout = 1.0f;
/* 刹车时判断已降到低速的标准，单位rad/s。 */
volatile float g_gravity_brake_stop_speed = 0.5f;
/* 满足低速判断后，继续等待多久结束刹车，单位秒。 */
volatile float g_gravity_brake_settle = 0.1f;
/* 过温阈值，单位℃：J0～J5任一电机的MOS或转子温度超过此值，触发过温处理；不含夹爪。 */
volatile float g_gravity_max_temp = 80.0f;
/* 阻尼刹车力度：数越大，请求的刹车越强；实际值还会受力矩上限约束。 */
volatile float g_gravity_brake_kd = 5.0f;

volatile float g_gravity_encoder[GRAVITY_DOF];
volatile float g_gravity_q[GRAVITY_DOF];
volatile float g_gravity_velocity[GRAVITY_DOF];
volatile float g_gravity_temp[GRAVITY_DOF];
volatile float g_gravity_model[GRAVITY_DOF];
volatile float g_gravity_gravity_term[GRAVITY_DOF];
volatile float g_gravity_damping_term[GRAVITY_DOF];
volatile float g_gravity_friction_term[GRAVITY_DOF];
volatile float g_gravity_hold_term[GRAVITY_DOF];
volatile float g_gravity_error[GRAVITY_DOF];
volatile float g_gravity_kd_out[GRAVITY_DOF];
volatile float g_gravity_out[GRAVITY_DOF];
volatile float g_gravity_ramp = 0.0f;

typedef struct { float x, y, z; } Vec3;
typedef struct { float m[4][4]; } Mat4;

static const float kGravityAccel = 9.79665f;
static const float kMitKdMax = 5.0f;
static const float kMitKdStep = 5.0f / 4095.0f;

static const float kMass[GRAVITY_DOF] = {
    2.0106f, 2.986673832f, 2.029224000f, 0.664983780f, 0.073296774f, 0.270662334f
};

static const Vec3 kCom[GRAVITY_DOF] = {
    { 0.0007754f,  0.008139f,   0.072691f},
    { 0.330424589f, 0.028275429f, -0.028816f},
    { 0.166871797f, 0.002764901f, 0.040593f},
    { 0.000000018123f, 0.010567f, 0.07276f},
    { 0.019756f,   0.00000000019185f, 0.00063656f},
    { 0.00011626f, -0.00000000017146f, 0.090593f}
};

static const Vec3 kJointXyz[GRAVITY_DOF] = {
    {0.0f, 0.0f, 0.0f},
    {0.0f, 0.064f, 0.085f},
    {0.36f, 0.0f, 0.023f},
    {0.177f, 0.0f, 0.041f},
    {0.0f, 0.0f, 0.126f},
    {0.036f, 0.0f, 0.0f}
};

static const Vec3 kJointRpy[GRAVITY_DOF] = {
    {0.0f, 0.0f, 0.0f},
    {1.5707963267949f, -1.5707963267949f, 0.0f},
    {0.0f, 0.0f, -1.5708f},
    {1.5707963267949f, 0.0f, 1.5707963267949f},
    {1.5708f, -1.5708f, 0.0f},
    {1.57079632679489f, 0.0f, 1.5707963267949f}
};

static const Vec3 kJointAxis[GRAVITY_DOF] = {
    {0.0f, 0.0f, -1.0f},
    {0.0f, 0.0f, 1.0f},
    {0.0f, 0.0f, -1.0f},
    {0.0f, 0.0f, -1.0f},
    {0.0f, 0.0f, 1.0f},
    {0.0f, 0.0f, -1.0f}
};

static const float kEncoderZero[GRAVITY_DOF] = {
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
};

static const int8_t kPositionSign[GRAVITY_DOF] = {-1, -1, -1, -1, 1, 1};

static Mat4 mat4_identity(void)
{
    Mat4 t = {{{0.0f}}};
    t.m[0][0] = t.m[1][1] = t.m[2][2] = t.m[3][3] = 1.0f;
    return t;
}

static Mat4 mat4_mul(Mat4 a, Mat4 b)
{
    Mat4 c = {{{0.0f}}};
    for (int r = 0; r < 4; r++)
        for (int k = 0; k < 4; k++)
            for (int col = 0; col < 4; col++)
                c.m[r][col] += a.m[r][k] * b.m[k][col];
    return c;
}

static Mat4 mat4_rot_x(float a)
{
    Mat4 t = mat4_identity();
    const float c = cosf(a), s = sinf(a);
    t.m[1][1] = c;  t.m[1][2] = -s;
    t.m[2][1] = s;  t.m[2][2] = c;
    return t;
}

static Mat4 mat4_rot_y(float a)
{
    Mat4 t = mat4_identity();
    const float c = cosf(a), s = sinf(a);
    t.m[0][0] = c;  t.m[0][2] = s;
    t.m[2][0] = -s; t.m[2][2] = c;
    return t;
}

static Mat4 mat4_rot_z(float a)
{
    Mat4 t = mat4_identity();
    const float c = cosf(a), s = sinf(a);
    t.m[0][0] = c;  t.m[0][1] = -s;
    t.m[1][0] = s;  t.m[1][1] = c;
    return t;
}

static Mat4 mat4_rpy(Vec3 rpy, Vec3 xyz)
{
    Mat4 t = mat4_mul(mat4_mul(mat4_rot_z(rpy.z), mat4_rot_y(rpy.y)),
                      mat4_rot_x(rpy.x));
    t.m[0][3] = xyz.x;
    t.m[1][3] = xyz.y;
    t.m[2][3] = xyz.z;
    return t;
}

static Mat4 mat4_axis_angle(Vec3 axis, float angle)
{
    Mat4 t = mat4_identity();
    const float x = axis.x, y = axis.y, z = axis.z;
    const float c = cosf(angle), s = sinf(angle), v = 1.0f - c;

    t.m[0][0] = x * x * v + c;
    t.m[0][1] = x * y * v - z * s;
    t.m[0][2] = x * z * v + y * s;
    t.m[1][0] = y * x * v + z * s;
    t.m[1][1] = y * y * v + c;
    t.m[1][2] = y * z * v - x * s;
    t.m[2][0] = z * x * v - y * s;
    t.m[2][1] = z * y * v + x * s;
    t.m[2][2] = z * z * v + c;
    return t;
}

static Vec3 mat4_point(Mat4 t, Vec3 p)
{
    Vec3 out;
    out.x = t.m[0][0] * p.x + t.m[0][1] * p.y + t.m[0][2] * p.z + t.m[0][3];
    out.y = t.m[1][0] * p.x + t.m[1][1] * p.y + t.m[1][2] * p.z + t.m[1][3];
    out.z = t.m[2][0] * p.x + t.m[2][1] * p.y + t.m[2][2] * p.z + t.m[2][3];
    return out;
}

static Vec3 mat4_dir(Mat4 t, Vec3 v)
{
    Vec3 out;
    out.x = t.m[0][0] * v.x + t.m[0][1] * v.y + t.m[0][2] * v.z;
    out.y = t.m[1][0] * v.x + t.m[1][1] * v.y + t.m[1][2] * v.z;
    out.z = t.m[2][0] * v.x + t.m[2][1] * v.y + t.m[2][2] * v.z;
    return out;
}

static Vec3 vec3_sub(Vec3 a, Vec3 b) { Vec3 o = {a.x-b.x, a.y-b.y, a.z-b.z}; return o; }
static Vec3 vec3_scale(Vec3 v, float s) { Vec3 o = {v.x*s, v.y*s, v.z*s}; return o; }
static float vec3_dot(Vec3 a, Vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
static Vec3 vec3_cross(Vec3 a, Vec3 b)
{
    Vec3 o = {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
    return o;
}

static void model_torque(const float q[GRAVITY_DOF], float hold[GRAVITY_DOF])
{
    Mat4 twist = mat4_identity();
    Vec3 pivots[GRAVITY_DOF];
    Vec3 axes[GRAVITY_DOF];
    Vec3 coms[GRAVITY_DOF];
    const Vec3 gravity = {0.0f, 0.0f, -kGravityAccel};

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        Mat4 origin = mat4_rpy(kJointRpy[i], kJointXyz[i]);
        Mat4 at_joint = mat4_mul(twist, origin);
        pivots[i].x = at_joint.m[0][3];
        pivots[i].y = at_joint.m[1][3];
        pivots[i].z = at_joint.m[2][3];
        axes[i] = mat4_dir(at_joint, kJointAxis[i]);
        twist = mat4_mul(at_joint, mat4_axis_angle(kJointAxis[i], q[i]));
        coms[i] = mat4_point(twist, kCom[i]);
    }

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {

        float external = 0.0f;
        for (uint8_t j = i; j < GRAVITY_DOF; j++)
        {
            Vec3 lever = vec3_sub(coms[j], pivots[i]);
            float mass = kMass[j];
            if (j == GRAVITY_DOF - 1U)
                mass += GravityPayload_ExtraMass();
            Vec3 force = vec3_scale(gravity, mass);
            external += vec3_dot(axes[i], vec3_cross(lever, force));
        }
        hold[i] = -external;
    }
}

static void encoder_to_q(const float encoder[GRAVITY_DOF], float q[GRAVITY_DOF])
{
    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
        q[i] = (float)kPositionSign[i] * (encoder[i] - kEncoderZero[i]);
}

void GravityUrdf_Calculate(const float encoder[GRAVITY_DOF],
                           float torque[GRAVITY_DOF])
{
    float q[GRAVITY_DOF];
    float hold[GRAVITY_DOF];

    if (encoder == NULL || torque == NULL)
    {
        g_gravity_fault = 2U;
        return;
    }

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        if (!isfinite(encoder[i]))
        {
            g_gravity_fault = 2U;
            for (uint8_t j = 0U; j < GRAVITY_DOF; j++)
                torque[j] = 0.0f;
            return;
        }
        g_gravity_encoder[i] = encoder[i];
    }

    encoder_to_q(encoder, q);
    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
        g_gravity_q[i] = q[i];

    model_torque(q, hold);

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        g_gravity_model[i] = hold[i];
        float out = hold[i] * (float)kPositionSign[i] *
                    g_gravity_gain * GravityPayload_Scale(i) * (float)GravityPayload_Direction(i);
        if (!isfinite(out))
        {
            g_gravity_fault = 1U;
            out = 0.0f;
        }
        if (out > GravityPayload_Limit(i))
            out = GravityPayload_Limit(i);
        else if (out < -GravityPayload_Limit(i))
            out = -GravityPayload_Limit(i);
        g_gravity_out[i] = out;
        torque[i] = out;
    }
}

static uint8_t s_last_mode = 0U;
static uint8_t s_shutdown = 0U;
static uint8_t s_shutdown_mode = 0U;
static float   s_ramp = 0.0f;
static uint8_t s_lock_captured = 0U;
static float   s_lock_target[GRAVITY_DOF];
static uint8_t s_hold_active = 0U;
static float   s_hold_target[GRAVITY_DOF];
static float   s_brake_elapsed = 0.0f;
static float   s_settle = 0.0f;
static uint8_t s_brake_done = 0U;
volatile uint8_t g_payload_switching = 0U;
volatile float g_payload_switch_s = 0.5f;
static float s_payload_switch_progress = 1.0f;
static float s_payload_switch_from[GRAVITY_DOF];

void GravityControl_BeginPayloadSwitch(uint8_t profile)
{
    for (uint8_t i = 0U; i < GRAVITY_DOF; ++i)
        s_payload_switch_from[i] = g_gravity_gravity_term[i];
    g_payload_profile = profile;
    s_payload_switch_progress = 0.0f;
    g_payload_switching = 1U;
}

static void clear_debug_terms(void)
{
    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        g_gravity_gravity_term[i] = 0.0f;
        g_gravity_damping_term[i] = 0.0f;
        g_gravity_friction_term[i] = 0.0f;
        g_gravity_hold_term[i] = 0.0f;
        g_gravity_error[i] = 0.0f;
        g_gravity_kd_out[i] = 0.0f;
        g_gravity_out[i] = 0.0f;
    }
    g_gravity_ramp = 0.0f;
}

static uint8_t params_valid(void)
{
    if (!isfinite(g_payload_switch_s) || g_payload_switch_s <= 0.0f)
        return 0U;
    if (!GravityPayload_Valid())
        return 0U;
    if (!isfinite(g_gravity_gain) || g_gravity_gain < 0.0f)
        return 0U;
    if (!isfinite(g_gravity_ramp_s) || g_gravity_ramp_s < 0.0f)
        return 0U;
    if (!isfinite(g_gravity_max_speed) || g_gravity_max_speed <= 0.0f)
        return 0U;
    if (!isfinite(g_gravity_brake_abort_speed) ||
        g_gravity_brake_abort_speed <= g_gravity_max_speed)
        return 0U;
    if (!isfinite(g_gravity_brake_timeout) || g_gravity_brake_timeout <= 0.0f)
        return 0U;
    if (!isfinite(g_gravity_brake_stop_speed) || g_gravity_brake_stop_speed < 0.0f)
        return 0U;
    if (!isfinite(g_gravity_brake_settle) || g_gravity_brake_settle < 0.0f)
        return 0U;
    if (!isfinite(g_gravity_max_temp) || g_gravity_max_temp <= 0.0f)
        return 0U;
    if (!isfinite(g_gravity_brake_kd) || g_gravity_brake_kd < 0.0f)
        return 0U;
    if (!isfinite(g_gravity_hold_vel) || g_gravity_hold_vel <= 0.0f)
        return 0U;

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        if (!isfinite(GravityPayload_Scale(i)) || GravityPayload_Scale(i) < 0.0f)
            return 0U;
        if (!isfinite(GravityPayload_Limit(i)) || GravityPayload_Limit(i) < 0.0f)
            return 0U;
        if (GravityPayload_Direction(i) != 1 && GravityPayload_Direction(i) != -1)
            return 0U;
        if (!isfinite(GravityPayload_Damping(i)) || GravityPayload_Damping(i) < 0.0f)
            return 0U;
        if (!isfinite(GravityPayload_FrictionC(i)) || GravityPayload_FrictionC(i) < 0.0f)
            return 0U;
        if (!isfinite(GravityPayload_FrictionV(i)) || GravityPayload_FrictionV(i) < 0.0f)
            return 0U;
        if (!isfinite(GravityPayload_Deadband(i)) ||
            GravityPayload_Deadband(i) <= 0.0f)
            return 0U;
        if (!isfinite(g_gravity_hold_kp[i]) || g_gravity_hold_kp[i] < 0.0f)
            return 0U;
        if (!isfinite(g_gravity_hold_kd[i]) || g_gravity_hold_kd[i] < 0.0f)
            return 0U;
        if (!isfinite(g_gravity_hold_err[i]) || g_gravity_hold_err[i] <= 0.0f)
            return 0U;
        if (!isfinite(g_gravity_hold_release_err[i]) ||
            g_gravity_hold_release_err[i] <= 0.0f)
            return 0U;
    }
    return 1U;
}

static float friction_torque(uint8_t i, float v)
{
    const float deadband = GravityPayload_Deadband(i);
    const float excess = fmaxf(0.0f, fabsf(v) - deadband);
    if (excess <= 0.0f)
        return 0.0f;
    const float blend = fminf(1.0f, excess / deadband);
    const float magnitude = GravityPayload_FrictionC(i) * blend +
                            GravityPayload_FrictionV(i) * excess;
    return copysignf(magnitude, v);
}

static float brake_gain(uint8_t i, const float torque_step[GRAVITY_DOF],
                        const float v_max[GRAVITY_DOF])
{
    const float cap = GravityPayload_Limit(i);
    const float step = torque_step[i];
    if (cap <= step)
        return 0.0f;
    const float velocity_bound = g_gravity_brake_abort_speed + v_max[i] / 4095.0f;
    if (velocity_bound <= 0.0f)
        return 0.0f;
    const float gain_bound = (cap - step) / velocity_bound;
    float allowed = fminf(g_gravity_brake_kd, gain_bound) - kMitKdStep;
    if (allowed <= 0.0f)
        return 0.0f;
    allowed = floorf(allowed / kMitKdStep) * kMitKdStep;
    if (allowed > kMitKdMax)
        allowed = kMitKdMax;
    return allowed;
}

static void abort_outputs(const float encoder[GRAVITY_DOF],
                          const float velocity[GRAVITY_DOF],
                          const float torque_step[GRAVITY_DOF],
                          const float v_max[GRAVITY_DOF],
                          float dt,
                          float t_ff[GRAVITY_DOF],
                          float kd_out[GRAVITY_DOF])
{

    if (g_gravity_active == 0U)
    {
        for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
        {
            t_ff[i] = 0.0f;
            kd_out[i] = 0.0f;
            g_gravity_out[i] = 0.0f;
        }
        return;
    }

    if (s_brake_done != 0U)
    {
        for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
        {
            t_ff[i] = 0.0f;
            kd_out[i] = 0.0f;
            g_gravity_out[i] = 0.0f;
        }
        return;
    }

    s_brake_elapsed += dt;

    uint8_t all_slow = 1U;
    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        t_ff[i] = 0.0f;
        kd_out[i] = 0.0f;
        if ((g_gravity_mask & (1UL << i)) == 0U)
            continue;

        if (fabsf(velocity[i]) >= g_gravity_brake_abort_speed)
        {

            g_gravity_fault = 4U;
            continue;
        }

        const float kd = brake_gain(i, torque_step, v_max);
        if (kd <= 0.0f)
        {
            g_gravity_fault = 8U;
            continue;
        }
        kd_out[i] = kd;
        g_gravity_kd_out[i] = kd;
        if (fabsf(velocity[i]) > g_gravity_brake_stop_speed)
            all_slow = 0U;
    }

    if (all_slow != 0U)
    {
        s_settle += dt;
        if (s_settle >= g_gravity_brake_settle)
        {

            for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
                kd_out[i] = 0.0f;
            s_brake_done = 1U;
            return;
        }
    }
    else
    {
        s_settle = 0.0f;
    }

    if (s_brake_elapsed > g_gravity_brake_timeout)
    {
        g_gravity_fault = 8U;
        for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
        {
            t_ff[i] = 0.0f;
            kd_out[i] = 0.0f;
        }
        s_brake_done = 1U;
    }

    (void)encoder;
}

void GravityControl_Update(const float encoder[GRAVITY_DOF],
                           const float velocity[GRAVITY_DOF],
                           const float temp_mos[GRAVITY_DOF],
                           const float temp_rotor[GRAVITY_DOF],
                           const float torque_step[GRAVITY_DOF],
                           const float v_max[GRAVITY_DOF],
                           float dt,
                           float t_ff[GRAVITY_DOF],
                           float kd_out[GRAVITY_DOF])
{
    float q[GRAVITY_DOF];
    float hold[GRAVITY_DOF];

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        t_ff[i] = 0.0f;
        kd_out[i] = 0.0f;
    }
    clear_debug_terms();

    if (g_gravity_abort == 0U)
        s_brake_done = 0U;

    if (g_gravity_reset != 0U)
    {
        g_payload_switching = 0U;
        s_payload_switch_progress = 1.0f;
        g_gravity_reset = 0U;
        g_gravity_abort = 0U;
        g_gravity_fault = 0U;
        s_brake_elapsed = 0.0f;
        s_settle = 0.0f;
        s_ramp = 0.0f;
        s_lock_captured = 0U;
        s_shutdown = 0U;
        s_shutdown_mode = 0U;
        s_brake_done = 0U;
    }

    const uint8_t mode = g_gravity_mode;

    if (mode == 0U && s_shutdown == 0U && s_ramp > 0.0f &&
        (s_last_mode == 1U || s_last_mode == 2U))
    {
        s_shutdown = 1U;
        s_shutdown_mode = s_last_mode;
    }

    uint8_t effective_mode = mode;
    if (mode == 0U && s_shutdown != 0U && s_ramp > 0.0f)
        effective_mode = s_shutdown_mode;

    g_gravity_active = (effective_mode == 1U || effective_mode == 2U ||
                        effective_mode == 4U) ? 1U : 0U;

    if (mode == 0U && effective_mode == 0U)
    {
        g_gravity_abort = 0U;
        g_gravity_fault = 0U;
        s_ramp = 0.0f;
        s_lock_captured = 0U;
        s_brake_elapsed = 0.0f;
        s_settle = 0.0f;
        s_brake_done = 0U;
        s_shutdown = 0U;
        s_shutdown_mode = 0U;
        s_last_mode = 0U;
    }
    else if (mode != 0U)
    {
        s_shutdown = 0U;
        s_shutdown_mode = 0U;
    }

    if (mode > 4U)
    {
        g_gravity_fault = 1U;
        g_gravity_abort = 1U;
        return;
    }

    if (encoder == NULL || velocity == NULL || temp_mos == NULL ||
        temp_rotor == NULL || torque_step == NULL || v_max == NULL ||
        t_ff == NULL || kd_out == NULL)
    {
        g_gravity_fault = 1U;
        g_gravity_abort = 1U;
        return;
    }

    if (params_valid() == 0U)
    {
        g_gravity_fault = 1U;
        g_gravity_abort = 1U;
        return;
    }

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        if (!isfinite(encoder[i]) || !isfinite(velocity[i]) ||
            !isfinite(temp_mos[i]) || !isfinite(temp_rotor[i]) ||
            !isfinite(torque_step[i]) || !isfinite(v_max[i]))
        {
            g_gravity_fault = 2U;
            g_gravity_abort = 1U;
            return;
        }
        g_gravity_encoder[i] = encoder[i];
        g_gravity_velocity[i] = velocity[i];
        g_gravity_temp[i] = fmaxf(temp_mos[i], temp_rotor[i]);
    }

    encoder_to_q(encoder, q);
    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
        g_gravity_q[i] = q[i];
    model_torque(q, hold);
    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
        g_gravity_model[i] = hold[i];

    if (effective_mode == 0U)
    {

        g_gravity_ramp = 0.0f;
        return;
    }

    if (s_shutdown == 0U && mode != s_last_mode)
    {
        /* FREE与位置跟随共享同一负载重力项；切换时保留升力进度，
         * 避免收到目标/150ms超时后把已建立的补偿突然降为0再升力。 */
        if (!((mode == 1U && s_last_mode == 3U) ||
              (mode == 3U && s_last_mode == 1U)))
            s_ramp = 0.0f;
        s_last_mode = mode;
        s_brake_elapsed = 0.0f;
        s_settle = 0.0f;
        s_brake_done = 0U;
    }

    if (mode == 2U)
    {
        if (s_lock_captured == 0U)
        {
            for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
                s_lock_target[i] = encoder[i];
            s_lock_captured = 1U;
            s_ramp = 0.0f;
        }
    }
    else if (effective_mode != 2U)
    {
        s_lock_captured = 0U;
    }

    if (effective_mode == 4U)
    {
        if (mode != s_last_mode)
        {
            s_hold_active = 0U;
            for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
                s_hold_target[i] = encoder[i];
        }

        uint8_t moving = 0U;
        for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
        {
            if ((g_gravity_mask & (1UL << i)) == 0U)
                continue;
            if (fabsf(velocity[i]) > g_gravity_hold_vel)
                moving = 1U;
        }
        if (s_hold_active != 0U)
        {
            for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
            {
                if ((g_gravity_mask & (1UL << i)) == 0U)
                    continue;
                if (fabsf(encoder[i] - s_hold_target[i]) >
                    g_gravity_hold_release_err[i])
                    moving = 1U;
            }
        }

        if (moving != 0U)
        {
            s_hold_active = 0U;
            for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
                s_hold_target[i] = encoder[i];
        }
        else if (s_hold_active == 0U)
        {
            s_hold_active = 1U;
            for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
                s_hold_target[i] = encoder[i];
        }

        g_gravity_hold_active = s_hold_active;
        for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
            g_gravity_hold_target[i] = s_hold_target[i];
    }
    else
    {
        s_hold_active = 0U;
        g_gravity_hold_active = 0U;
    }

    if (s_shutdown != 0U)
    {
        if (g_gravity_ramp_s <= 0.0f)
            s_ramp = 0.0f;
        else
            s_ramp = fmaxf(0.0f, s_ramp - dt / g_gravity_ramp_s);

        if (s_ramp <= 0.0f)
        {
            s_shutdown = 0U;
            s_shutdown_mode = 0U;
            s_last_mode = mode;
            g_gravity_active = 0U;
            g_gravity_ramp = 0.0f;
            return;
        }
    }
    else if (g_gravity_ramp_s <= 0.0f)
    {
        s_ramp = 1.0f;
    }
    else
    {
        s_ramp = fminf(1.0f, s_ramp + dt / g_gravity_ramp_s);
    }
    g_gravity_ramp = s_ramp;
    s_last_mode = mode;

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        if (g_gravity_temp[i] > g_gravity_max_temp)
        {
            g_gravity_fault = 5U;
            g_gravity_abort = 1U;
        }
    }

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        const float speed = fabsf(velocity[i]);
        if (speed > g_gravity_max_speed)
        {
            g_gravity_fault = 4U;
            g_gravity_abort = 1U;
        }
        if (speed >= g_gravity_brake_abort_speed)
        {
            g_gravity_fault = 4U;
            g_gravity_abort = 1U;
        }
    }

    if (effective_mode == 2U)
    {
        for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
        {
            if ((g_gravity_mask & (1UL << i)) == 0U)
                continue;
            if (g_gravity_hold_kp[i] <= 0.0f || g_gravity_hold_kd[i] <= 0.0f)
            {
                g_gravity_fault = 1U;
                g_gravity_abort = 1U;
            }
            const float error = s_lock_target[i] - encoder[i];
            g_gravity_error[i] = error;
            if (fabsf(error) > g_gravity_hold_err[i])
            {
                g_gravity_fault = 3U;
                g_gravity_abort = 1U;
            }
        }
    }

    if (g_gravity_abort != 0U)
    {
        abort_outputs(encoder, velocity, torque_step, v_max, dt, t_ff, kd_out);
        return;
    }

    if (g_payload_switching)
    {
        s_payload_switch_progress = fminf(1.0f, s_payload_switch_progress + dt / g_payload_switch_s);
        if (s_payload_switch_progress >= 1.0f)
            g_payload_switching = 0U;
    }

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        if ((g_gravity_mask & (1UL << i)) == 0U)
            continue;

        float gravity = hold[i] * (float)kPositionSign[i] *
                              g_gravity_gain * GravityPayload_Scale(i) *
                              (float)GravityPayload_Direction(i) * s_ramp;
        if (g_payload_switching)
            gravity = s_payload_switch_from[i] * (1.0f - s_payload_switch_progress) +
                      gravity * s_payload_switch_progress;
        float damping = 0.0f;
        float friction = 0.0f;
        float position = 0.0f;

        if (effective_mode == 1U)
        {
            damping = -GravityPayload_Damping(i) * velocity[i] * s_ramp;
            friction = friction_torque(i, velocity[i]) * s_ramp;
        }
        else if (effective_mode == 2U)
        {
            const float error = s_lock_target[i] - encoder[i];
            g_gravity_error[i] = error;
            position = g_gravity_hold_kp[i] * error * s_ramp;
            damping = -g_gravity_hold_kd[i] * velocity[i] * s_ramp;
        }
        else if (effective_mode == 4U)
        {

            if (s_hold_active != 0U)
            {
                const float error = s_hold_target[i] - encoder[i];
                g_gravity_error[i] = error;
                g_gravity_hold_term[i] = g_gravity_hold_kp[i] * error * s_ramp;
                g_gravity_damping_term[i] =
                    -g_gravity_hold_kd[i] * velocity[i] * s_ramp;
            }
            else
            {
                g_gravity_damping_term[i] =
                    -GravityPayload_Damping(i) * velocity[i] * s_ramp;
            }
        }
        else if (effective_mode == 3U)
        {

            friction = friction_torque(i, velocity[i]) * s_ramp;
        }

        float requested;
        if (effective_mode == 4U)
            requested = gravity;
        else
            requested = gravity + damping + friction + position;

        if (!isfinite(requested))
        {
            g_gravity_fault = 1U;
            g_gravity_abort = 1U;
            abort_outputs(encoder, velocity, torque_step, v_max, dt, t_ff, kd_out);
            return;
        }

        float usable = GravityPayload_Limit(i) - torque_step[i];
        if (usable < 0.0f)
            usable = 0.0f;
        if (requested > usable)
            requested = usable;
        else if (requested < -usable)
            requested = -usable;

        g_gravity_gravity_term[i] = gravity;
        if (effective_mode != 4U)
        {
            g_gravity_damping_term[i] = damping;
            g_gravity_friction_term[i] = friction;
            g_gravity_hold_term[i] = position;
        }
        g_gravity_out[i] = requested;
        t_ff[i] = requested;
        kd_out[i] = 0.0f;
    }
}
