#include "gravity_urdf.h"

#include <math.h>

/* -------------------------------------------------------------------------
 * 可写入参数
 *
 * 默认值来自同学 v3 实机拟合版本：
 *   gravity/arm_v7_model/urdf/arm_v7_gravity_fit_v3.urdf
 *   config/arm_v7_calibration.json (revision 3)
 *   config/gravity_tuning.json
 *   v3 free 实测逐轴 --scale
 *
 * 所有变量都是 RAM 变量，复位/断电恢复默认。
 * ---------------------------------------------------------------------- */
volatile uint8_t  g_gravity_mode = 3;       /* 当前调试默认 FREE；量产/首次上电可设 0 */
volatile uint8_t  g_gravity_active = 1;     /* 1=软件力矩模式（含 ramp-down） */
volatile uint32_t g_gravity_mask = 0x3FU;   /* 默认六轴全选；台架单轴测试时改对应 bit */
volatile uint8_t  g_gravity_reset = 0U;
volatile uint8_t  g_gravity_abort = 0U;
volatile uint8_t  g_gravity_fault = 0U;

volatile float g_gravity_gain = 1.0f;
/* v3 实测逐轴 scale：J2/J3 为 1.1/1.3；J1/J4/J5/J6 为 1.0 */
volatile float g_gravity_scale[GRAVITY_DOF] = {1.0, 1.1, 1.3, 1.0, 1.0, 1.0};
volatile int8_t g_gravity_dir[GRAVITY_DOF] = {1, 1, 1, 1,-1, 1};
volatile float g_gravity_limit[GRAVITY_DOF] = {0.2f, 25.0f, 18.0f, 8.0f, 1.0f, 0.02f};

/* v3 gravity_tuning.json：damping_kd 全 0 */
volatile float g_gravity_damping[GRAVITY_DOF] = {0, 0, 0, 0, 0, 0};
/* v3 tuning：j3/j4（本工程 J4/J5）0.6 / 0.2 N.m */
volatile float g_gravity_friction_c[GRAVITY_DOF] = {0, 0, 0, 0.6f, 0.2f, 0};
volatile float g_gravity_friction_v[GRAVITY_DOF] = {0, 0, 0, 0,0.0,0};
volatile float g_gravity_friction_deadband[GRAVITY_DOF] = {0.05f, 0.05f, 0.6f, 0.05f, 0.1f, 0.05f};

/* v3 gravity_tuning.json：hold 参数（当前不启用 lock/hold 也不影响 free） */
volatile float g_gravity_hold_kp[GRAVITY_DOF] = {0.5f, 100.0f, 80.0f, 5.0f, 10.0f, 0.0f};
volatile float g_gravity_hold_kd[GRAVITY_DOF] = {0.05f, 3.0f, 6.0f, 0.05f, 0.2f, 0.0f};
volatile float g_gravity_hold_err[GRAVITY_DOF] = {0.35f, 0.35f, 0.6f, 0.35f, 0.6f, 0.35f};
volatile float g_gravity_hold_release_err[GRAVITY_DOF] = {0.10f, 0.10f, 0.10f, 0.10f, 0.10f, 0.10f};
volatile float g_gravity_hold_vel = 0.08f;
volatile uint8_t g_gravity_hold_active = 0U;
volatile float g_gravity_hold_target[GRAVITY_DOF];

volatile float g_gravity_ramp_s = 1.0f;
volatile float g_gravity_max_speed = 3.0f;
volatile float g_gravity_brake_abort_speed = 5.0f;
volatile float g_gravity_brake_timeout = 1.0f;
volatile float g_gravity_brake_stop_speed = 0.5f;
volatile float g_gravity_brake_settle = 0.1f;
volatile float g_gravity_max_temp = 60.0f;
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

/* -------------------------------------------------------------------------
 * URDF 常量（来源：gravity/arm_v7_model/urdf/arm_v7.urdf，已清理重复 joint6）
 * ---------------------------------------------------------------------- */
typedef struct { float x, y, z; } Vec3;
typedef struct { float m[4][4]; } Mat4;

/* 与 v3 上位机模型 (urdf_gravity.py GRAVITY = -9.79665) 保持一致，
 * 否则固件力矩整体比 v3 拟合结果大约 0.102%。 */
static const float kGravityAccel = 9.79665f;
static const float kMitKdMax = 5.0f;
static const float kMitKdStep = 5.0f / 4095.0f;

/* 来源：arm_v7_gravity_fit_v3.urdf（v3 实机拟合版本） */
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

/* v3 calibration rev3：用户已把标准参考姿态设为电机硬件零位，软件 offset 全 0 */
static const float kEncoderZero[GRAVITY_DOF] = {
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
};

static const int8_t kPositionSign[GRAVITY_DOF] = {-1, -1, -1, -1, 1, 1};

/* -------------------------------------------------------------------------
 * 4x4 / Vec3
 * ---------------------------------------------------------------------- */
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

/* -------------------------------------------------------------------------
 * 纯模型：输入 URDF q，输出 hold_torque
 * ---------------------------------------------------------------------- */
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
            Vec3 force = vec3_scale(gravity, kMass[j]);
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

/* -------------------------------------------------------------------------
 * 预览接口：只算 scaled gravity，不含模式/斜坡/保护
 * ---------------------------------------------------------------------- */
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
                    g_gravity_gain * g_gravity_scale[i] * (float)g_gravity_dir[i];
        if (!isfinite(out))
        {
            g_gravity_fault = 1U;
            out = 0.0f;
        }
        if (out > g_gravity_limit[i])
            out = g_gravity_limit[i];
        else if (out < -g_gravity_limit[i])
            out = -g_gravity_limit[i];
        g_gravity_out[i] = out;
        torque[i] = out;
    }
}

/* -------------------------------------------------------------------------
 * 完整控制律
 * ---------------------------------------------------------------------- */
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
        if (!isfinite(g_gravity_scale[i]) || g_gravity_scale[i] < 0.0f)
            return 0U;
        if (!isfinite(g_gravity_limit[i]) || g_gravity_limit[i] < 0.0f)
            return 0U;
        if (g_gravity_dir[i] != 1 && g_gravity_dir[i] != -1)
            return 0U;
        if (!isfinite(g_gravity_damping[i]) || g_gravity_damping[i] < 0.0f)
            return 0U;
        if (!isfinite(g_gravity_friction_c[i]) || g_gravity_friction_c[i] < 0.0f)
            return 0U;
        if (!isfinite(g_gravity_friction_v[i]) || g_gravity_friction_v[i] < 0.0f)
            return 0U;
        if (!isfinite(g_gravity_friction_deadband[i]) ||
            g_gravity_friction_deadband[i] <= 0.0f)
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
    const float deadband = g_gravity_friction_deadband[i];
    const float excess = fmaxf(0.0f, fabsf(v) - deadband);
    if (excess <= 0.0f)
        return 0.0f;
    const float blend = fminf(1.0f, excess / deadband);
    const float magnitude = g_gravity_friction_c[i] * blend +
                            g_gravity_friction_v[i] * excess;
    return copysignf(magnitude, v);
}

static float brake_gain(uint8_t i, const float torque_step[GRAVITY_DOF],
                        const float v_max[GRAVITY_DOF])
{
    const float cap = g_gravity_limit[i];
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
    /* 非软件力矩模式（OFF/POSITION+FF）直接零前馈，位置环自己负责。 */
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
            /* 超出刹车包络，不再用 D 项硬顶；外部支撑/断电。 */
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
            /* 已经停稳：结束本轮刹车，不再把超时误报成 fault 8。 */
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

    /* 1/2 -> 0 时进入 ramp-down，期间仍按原软件模式输出。 */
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
        /* 只更新预览模型，不产生任何前馈/软件力矩。 */
        g_gravity_ramp = 0.0f;
        return;
    }

    if (s_shutdown == 0U && mode != s_last_mode)
    {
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

    /* HOLD：移动时释放，停下后捕获新姿态并抱住。 */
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

    /* 温度检查：六轴全部 */
    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        if (g_gravity_temp[i] > g_gravity_max_temp)
        {
            g_gravity_fault = 5U;
            g_gravity_abort = 1U;
        }
    }

    /* 速度检查：六轴全部；选中轴才进入刹车 */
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

    /* lock 模式：保持目标误差/参数检查（含 ramp-down 阶段） */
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

    for (uint8_t i = 0U; i < GRAVITY_DOF; i++)
    {
        if ((g_gravity_mask & (1UL << i)) == 0U)
            continue;

        const float gravity = hold[i] * (float)kPositionSign[i] *
                              g_gravity_gain * g_gravity_scale[i] *
                              (float)g_gravity_dir[i] * s_ramp;
        float damping = 0.0f;
        float friction = 0.0f;
        float position = 0.0f;

        if (effective_mode == 1U)
        {
            damping = -g_gravity_damping[i] * velocity[i] * s_ramp;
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
            /*
             * HOLD 的 native Kp/Kd 由 send_outputs() 直接写进 MIT，
             * t_ff 只放重力。这里只记录用于观察的等效力矩。
             */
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
                    -g_gravity_damping[i] * velocity[i] * s_ramp;
            }
        }
        else if (effective_mode == 3U)
        {
            /* POSITION+FF: 保留摩擦补偿；软件阻尼/保持仍为 0 */
            friction = friction_torque(i, velocity[i]) * s_ramp;
        }

        float requested;
        if (effective_mode == 4U)
            requested = gravity; /* native Kp/Kd 另发 */
        else
            requested = gravity + damping + friction + position;

        if (!isfinite(requested))
        {
            g_gravity_fault = 1U;
            g_gravity_abort = 1U;
            abort_outputs(encoder, velocity, torque_step, v_max, dt, t_ff, kd_out);
            return;
        }

        float usable = g_gravity_limit[i] - torque_step[i];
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
