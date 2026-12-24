#include "gravity_payload_urdf.h"
#include <math.h>

/* 上电采用头文件定义的默认负载；上位机可选择empty或2kg，重启恢复默认值。 */
volatile uint8_t g_payload_profile = GRAVITY_PAYLOAD_DEFAULT_PROFILE;

/* 额外重量kg，按原夹爪重心计算；原机械臂质量保留在gravity_urdf.c中。 */
volatile float g_payload_mass_kg = 2.0f;

/* 以下六个数依次对应J0、J1、J2、J3、J4、J5，不包含夹爪J6。
 * 仅负载模式使用；空载仍使用gravity_urdf.c中的原参数。
 * 源码修改后重新编译烧录；串口调试修改仅保存在RAM，重启恢复。 */

/* 重力倍率：越大补偿越强；如单调J1，改第二个数。作用于臂体+负载的总模型重力。 */
volatile float g_payload_scale[GRAVITY_DOF] = {1.0f, 1.0f, 0.8f, 1.0f, 1.0f, 0.0f};
/* 力矩上限N.m：FREE限制重力+软件阻尼+摩擦的合计；mode3只限前馈，不限原生位置环总力矩。 */
volatile float g_payload_limit[GRAVITY_DOF] = {0.2f, 28.0f, 18.0f, 8.0f, 3.0f, 0.2f};
/* 补偿方向，只能为1或-1。 */
volatile int8_t g_payload_dir[GRAVITY_DOF] = {1, 1, 1, 1, -1, 1};
/* FREE时的反向软件阻尼，N.m/(rad/s)，0=关闭；mode3位置跟随不使用。 */
volatile float g_payload_damping[GRAVITY_DOF] = {0, 0, 0, 1.0, 0, 1.0f};
/* 沿运动方向的摩擦助力N.m；越大助力越强。 */
volatile float g_payload_friction_c[GRAVITY_DOF] = {0, 0.1f, 0.1f, 0.6f, 0.2f, 0};
/* 随速度增加的摩擦助力，N.m/(rad/s)；0=关闭这一项。 */
volatile float g_payload_friction_v[GRAVITY_DOF] = {0, 0, 0, 0, 0, 0};
/* 摩擦助力启动速度rad/s，低于此值不助力。 */
volatile float g_payload_deadband[GRAVITY_DOF] = {0.05f, 0.05f, 0.6f, 0.05f, 0.1f, 0.05f};

volatile uint8_t g_payload_debug_axis = 0xFFU;

float GravityPayload_ExtraMass(void)
{
    return g_payload_profile == 1U ? g_payload_mass_kg : 0.0f;
}

float GravityPayload_Scale(uint8_t i) { return g_payload_profile ? g_payload_scale[i] : g_gravity_scale[i]; }
float GravityPayload_Limit(uint8_t i) { return g_payload_profile ? g_payload_limit[i] : g_gravity_limit[i]; }
int8_t GravityPayload_Direction(uint8_t i) { return g_payload_profile ? g_payload_dir[i] : g_gravity_dir[i]; }
float GravityPayload_Damping(uint8_t i) { return g_payload_profile ? g_payload_damping[i] : g_gravity_damping[i]; }
float GravityPayload_FrictionC(uint8_t i) { return g_payload_profile ? g_payload_friction_c[i] : g_gravity_friction_c[i]; }
float GravityPayload_FrictionV(uint8_t i) { return g_payload_profile ? g_payload_friction_v[i] : g_gravity_friction_v[i]; }
float GravityPayload_Deadband(uint8_t i) { return g_payload_profile ? g_payload_deadband[i] : g_gravity_friction_deadband[i]; }

static uint8_t values_valid(const float v[6], int8_t direction)
{
    if (direction != 1 && direction != -1) return 0U;
    for (uint8_t i = 0; i < 6; ++i)
        if (!isfinite(v[i]) || v[i] < 0.0f) return 0U;
    return v[5] > 0.0f ? 1U : 0U;
}

uint8_t GravityPayload_Set(uint8_t i, const float v[6], int8_t direction)
{
    if (i >= GRAVITY_DOF || !values_valid(v, direction)) return 0U;
    g_payload_scale[i] = v[0]; g_payload_limit[i] = v[1];
    g_payload_damping[i] = v[2]; g_payload_friction_c[i] = v[3];
    g_payload_friction_v[i] = v[4]; g_payload_deadband[i] = v[5];
    g_payload_dir[i] = direction;
    return 1U;
}

void GravityPayload_Get(uint8_t i, float v[6], int8_t *direction)
{
    v[0] = GravityPayload_Scale(i); v[1] = GravityPayload_Limit(i);
    v[2] = GravityPayload_Damping(i); v[3] = GravityPayload_FrictionC(i);
    v[4] = GravityPayload_FrictionV(i); v[5] = GravityPayload_Deadband(i);
    *direction = GravityPayload_Direction(i);
}

uint8_t GravityPayload_Valid(void)
{
    if (g_payload_profile > 1U) return 0U;
    if (!g_payload_profile) return 1U;
    if (!isfinite(g_payload_mass_kg) || g_payload_mass_kg < 0.0f) return 0U;
    for (uint8_t i = 0; i < GRAVITY_DOF; ++i)
    {
        float v[6]; int8_t direction;
        GravityPayload_Get(i, v, &direction);
        if (!values_valid(v, direction)) return 0U;
    }
    return 1U;
}
