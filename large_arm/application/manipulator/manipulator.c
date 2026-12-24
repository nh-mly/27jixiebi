#include "manipulator.h"
#include "manipulator_config.h"
#include "manipulator_params.h"
#include "gripper_control.h"
#include "dmmotor.h"
#include "joint_filter.h"
#include "custom_controller.h"
#include "arm_telemetry.h"
#include "uart7_cmd_rx.h"
#include "arm_tool.h"
#include "gravity_urdf.h"
#include "gravity_payload_urdf.h"
#include "daemon.h"
#include "cmsis_os.h"
#include "main.h"
#include "usart.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>
#include <string.h>

static DMMotorInstance *s_motors[MANIP_MOTOR_NUM];
static JointFilter_t s_filters[MANIP_ARM_JOINT_NUM];
static float s_target[MANIP_ARM_JOINT_NUM];
static GripperControl_t s_gripper;
static uint8_t s_filters_ready;
static uint8_t s_command_active;
static uint8_t s_auto_zero_active;
static uint8_t s_auto_zero_done;
static uint32_t s_last_cmd_seq;
static TickType_t s_last_cmd_tick;
static int s_detect_cnt;
static uint8_t s_offline_cnt[MANIP_MOTOR_NUM];
static uint8_t s_u7_active;
static uint8_t s_auto_follow_active;
static uint32_t s_u7_axis_mask;
static uint32_t s_last_u7_cmd_count;
static uint32_t s_payload_debug_rx_ms;
static uint8_t s_payload_switch_hold;
static uint32_t s_payload_resume_mask;
static uint32_t s_payload_switch_rx_ms;

/* 安全层故障锁存：只有显式写 g_safety_reset 才清除 */
volatile uint32_t g_safety_fault = 0U;
volatile uint8_t g_safety_latched = 0U;
volatile uint8_t g_safety_reset = 0U;
static uint8_t s_safety_armed = 0U;
static uint16_t s_safety_grace = 0U;

static float clampf(float value, float minimum, float maximum)
{
    if (value > maximum)
        return maximum;
    if (value < minimum)
        return minimum;
    return value;
}

static uint8_t valid_float(float value)
{
    return ((value == value) && (value >= -1000000.0f) && (value <= 1000000.0f)) ? 1U : 0U;
}

static uint8_t valid_motor_position(const DMMotorInstance *motor)
{
    if (motor == NULL || motor->rx_count == 0U)
        return 0U;

    const float p = motor->measure.position;
    return (valid_float(p) && (p >= motor->range.p_min) && (p <= motor->range.p_max)) ? 1U : 0U;
}

static void init_filters(void)
{
    for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
    {
        const ManipJointParam_t *p = &kManipJointParams[i];
        if (p->active == 0U || s_motors[i] == NULL)
            continue;

        JointFilter_Init(&s_filters[i], s_motors[i]->measure.position,
                         p->omega, p->max_vel,
                         p->q_min, p->q_max);
        s_target[i] = s_motors[i]->measure.position;
    }
}

static void reset_filters_to_feedback(void)
{
    for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
    {
        const ManipJointParam_t *p = &kManipJointParams[i];
        if (p->active == 0U || s_motors[i] == NULL)
            continue;

        JointFilter_ResetToPosition(&s_filters[i], s_motors[i]->measure.position);
        s_target[i] = s_motors[i]->measure.position;
    }
}

static void safety_latch(uint32_t fault)
{
    g_safety_fault |= fault;
    g_safety_latched = 1U;
}

static void payload_debug_stop(void)
{
    const uint8_t i = g_payload_debug_axis;
    if (i < MANIP_ARM_JOINT_NUM && s_motors[i] != NULL)
    {
        JointFilter_ResetToPosition(&s_filters[i], s_motors[i]->measure.position);
        s_target[i] = s_motors[i]->measure.position;
    }
    g_payload_debug_axis = 0xFFU;
}

static void process_payload_command(uint8_t online)
{
    const uint32_t now_ms = HAL_GetTick();
    if (s_payload_switch_hold &&
        ((uint32_t)(now_ms - s_payload_switch_rx_ms) > MANIP_CMD_TIMEOUT_MS ||
         !online || g_safety_latched || g_gravity_abort))
    {
        s_payload_switch_hold = 0U;
        s_payload_resume_mask = 0U;
    }
    if (g_payload_debug_axis < MANIP_ARM_JOINT_NUM &&
        ((uint32_t)(now_ms - s_payload_debug_rx_ms) > MANIP_CMD_TIMEOUT_MS ||
         !online || g_safety_latched || g_gravity_abort))
        payload_debug_stop();

    uint8_t seq, b[6]; float v[6];
    if (!Uart7PayloadTake(&seq, v, b)) return;
    const uint8_t op = b[0], axis = b[2];
    uint8_t status = 0U;
    if (b[5] != 0xB2U || b[4] != 0U || b[1] > 1U || axis >= MANIP_ARM_JOINT_NUM || op > 6U)
        status = 1U;
    else if (op == 6U)
    {
        /* SWITCH is idempotent: the same request polls progress and refreshes hold. */
        if (!online || !s_filters_ready || g_safety_latched || g_gravity_abort || s_safety_grace ||
            g_payload_debug_axis < MANIP_ARM_JOINT_NUM ||
            (g_gravity_mode != 1U && g_gravity_mode != 3U))
            status = 2U;
        else if (b[1] != g_payload_profile && g_payload_switching)
            status = 2U;
        else
        {
            if (b[1] != g_payload_profile)
            {
                /* 只保留仍有效的原跟随轴；首次启动/超时/故障不能借切换放行。 */
                if (!s_payload_switch_hold)
                    s_payload_resume_mask = (s_command_active && !s_auto_zero_active &&
                        g_gravity_mode == 3U &&
                        (xTaskGetTickCount() - s_last_cmd_tick) <= pdMS_TO_TICKS(MANIP_CMD_TIMEOUT_MS)) ?
                        (s_u7_active ? s_u7_axis_mask : 0x3FU) : 0U;
                reset_filters_to_feedback();
                s_command_active = 0U;
                s_auto_zero_active = 0U;
                s_payload_switch_hold = 1U;
                GravityControl_BeginPayloadSwitch(b[1]);
            }
            s_payload_switch_rx_ms = now_ms;
            status = g_payload_switching ? 4U : 0U;
        }
    }
    else if (op == 1U)
    {
        if (g_payload_switching || s_payload_switch_hold ||
            (b[1] != g_payload_profile && (s_command_active || g_payload_debug_axis < MANIP_ARM_JOINT_NUM)))
            status = 2U;
        else
            g_payload_profile = b[1];
    }
    else if (b[1] != g_payload_profile)
        status = 3U;
    else if (op == 2U)
    {
        if (g_payload_switching || s_payload_switch_hold) status = 2U;
        else if (g_payload_profile != 1U || !GravityPayload_Set(axis, v, (int8_t)b[3])) status = 1U;
    }
    else if (op == 3U)
    {
        if (!online || !s_filters_ready || g_safety_latched || g_gravity_abort || s_safety_grace ||
            g_gravity_mode != 3U || s_command_active || g_payload_profile != 1U ||
            g_payload_switching || s_payload_switch_hold)
            status = 2U;
        else
        {
            if (g_payload_debug_axis != axis) payload_debug_stop();
            g_payload_debug_axis = axis;
        }
    }
    else if (op == 4U)
        payload_debug_stop();

    if (!status) s_payload_debug_rx_ms = now_ms;
    const uint8_t reply_axis = axis < MANIP_ARM_JOINT_NUM ? axis : 0U;
    int8_t direction;
    GravityPayload_Get(reply_axis, v, &direction);
    uint8_t reply[6] = {status, g_payload_profile, reply_axis, (uint8_t)direction,
                       g_payload_debug_axis, 0xB2U};
    if (op == 5U && !status)
    {
        v[0] = s_motors[reply_axis] ? s_motors[reply_axis]->measure.position : 0.0f;
        v[1] = s_motors[reply_axis] ? s_motors[reply_axis]->measure.velocity : 0.0f;
        v[2] = g_gravity_gravity_term[reply_axis];
        v[3] = g_gravity_friction_term[reply_axis];
        v[4] = g_gravity_out[reply_axis];
        v[5] = GravityPayload_Limit(reply_axis);
        reply[3] = g_gravity_mode;
        reply[5] = 0xB3U;
    }
    Uart7PayloadReply(seq, v, reply);
}

/*
 * 安全层检查。只看与“能不能继续出力”直接相关的量：
 *  - 电机状态 > 1：过压/欠压/过流/过温/通信丢失，锁存；
 *  - 超速/过温：mode 0/3 下锁存（mode 1/2/4 已有重力控制刹车）；
 *  - mode 3 的重力控制 abort：锁存，避免位置环继续顶。
 */
static void safety_check(uint8_t online)
{
    if (g_safety_reset != 0U)
    {
        GripperControl_Stop(&s_gripper);
        g_safety_reset = 0U;
        g_safety_fault = 0U;
        g_safety_latched = 0U;
        s_safety_grace = 20U; /* 约 200 ms，等驱动器状态刷新 */
        s_command_active = 0U;
        s_payload_switch_hold = 0U;
        s_payload_resume_mask = 0U;
        if (s_auto_follow_active != 0U)
        {
            g_gravity_mode = MANIP_GRAVITY_MODE;
            s_auto_follow_active = 0U;
        }
        reset_filters_to_feedback();

        /* 显式复位时清一次驱动器错误；周期性自动清错已禁止。 */
        for (uint8_t i = 0U; i < MANIP_MOTOR_NUM; i++)
        {
            if ((s_motors[i] != NULL) && (s_motors[i]->measure.state > 1U))
                DMMotorClearError(s_motors[i]);
        }

        g_gravity_abort = 0U;
        g_gravity_fault = 0U;
        g_gravity_reset = 1U;
        return;
    }

    if (g_safety_latched != 0U)
        return;

    if (s_safety_grace > 0U)
    {
        s_safety_grace--;
        return;
    }

    /* 电机自身错误状态：所有模式都锁存。 */
    for (uint8_t i = 0U; i < MANIP_MOTOR_NUM; i++)
    {
        if (s_motors[i] == NULL)
            continue;
        if (s_motors[i]->measure.state > 1U)
            safety_latch(SAFETY_FAULT_MOTOR(i));
    }

    if (g_safety_latched != 0U)
        return;

    if (g_gravity_mode > 4U)
        safety_latch(SAFETY_FAULT_GRAVITY);

    if (g_safety_latched != 0U)
        return;

    if (online != 0U)
        s_safety_armed = 1U;

    /* 离线时不做速度/温度判断，避免用陈旧反馈误触发；离线输出本来已是 0 力矩。 */
    if ((s_safety_armed == 0U) || (online == 0U))
        return;

    /* mode 1/2/4 的超速/过温由重力控制自己刹车，不在这里抢。 */
    if ((g_gravity_mode == 0U) || (g_gravity_mode == 3U))
    {
        for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
        {
            const ManipJointParam_t *p = &kManipJointParams[i];
            if ((p->active == 0U) || (s_motors[i] == NULL))
                continue;

            if (fabsf(s_motors[i]->measure.velocity) > g_gravity_max_speed)
                safety_latch(SAFETY_FAULT_OVERSPEED);
            if (fmaxf(s_motors[i]->measure.T_Mos,
                      s_motors[i]->measure.T_Rotor) > g_gravity_max_temp)
                safety_latch(SAFETY_FAULT_OVERTEMP);
        }
    }

    /* mode 3：重力控制 abort（参数/反馈/限速/过温）不能只清 t_ff 后继续位置环。 */
    if ((g_gravity_mode == 3U) && (g_gravity_abort != 0U))
        safety_latch(SAFETY_FAULT_GRAVITY);
}

static uint8_t feedback_online(void)
{
    for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
    {
        const ManipJointParam_t *p = &kManipJointParams[i];
        if (p->active == 0U)
            continue;

        DMMotorInstance *motor = s_motors[i];
        if (motor == NULL || !DMMotorIsOnline(motor) || !DMMotorIsEnabled(motor))
            return 0U;

        if (!valid_motor_position(motor))
            return 0U;
    }
    return 1U;
}

/* 首次启动检查软限位；有效负载切换只续接原会话中已经跟随的轴。 */
static uint8_t follow_start_allowed(uint32_t mask)
{
    if (s_command_active && g_gravity_mode == 3U)
        return 1U;
    for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; ++i)
    {
        if (!(mask & (1UL << i)) || !kManipJointParams[i].active)
            continue;
        if (!valid_motor_position(s_motors[i]))
            return 0U;
        if (s_payload_switch_hold && g_gravity_mode == 3U &&
            (s_payload_resume_mask & (1UL << i)))
            continue;
        if (s_motors[i]->measure.position < kManipJointParams[i].q_min ||
            s_motors[i]->measure.position > kManipJointParams[i].q_max)
            return 0U;
    }
    return 1U;
}

/* 把指令载荷转换到关节约定/软限位；任一活动轴非法则整组拒绝 */
static uint8_t convert_command(const CC_Cmd_s *cmd, float out[MANIP_ARM_JOINT_NUM])
{
    if (!follow_start_allowed(0x3FU))
        return 0U;
    for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
    {
        out[i] = 0.0f;

        const ManipJointParam_t *p = &kManipJointParams[i];
        if (p->active == 0U || s_motors[i] == NULL)
            continue;

        const float target = cmd->joint[i] * (float)p->sign;
        if (!valid_float(target))
            return 0U;
        if ((target < s_motors[i]->range.p_min) || (target > s_motors[i]->range.p_max))
            return 0U;

        out[i] = clampf(target, p->q_min, p->q_max);
    }
    return 1U;
}

/* 把上位机目标转换到关节约定/软限位；任一活动轴非法则整组拒绝 */
static uint8_t load_command(float out[MANIP_ARM_JOINT_NUM])
{
    CC_Cmd_s cmd;
    if (!CC_GetLatest(&cmd))
        return 0U;

    return convert_command(&cmd, out);
}

/* 路线B测试：UART7 收到的 0x0302 指令。button[4] 为允许跟随的 CAN 轴掩码，
 * button[5] 必须为 0xA5；选中轴目标按各轴软件限位截断，
 * 未选中轴保持当前实测位置。夹爪按键由 GripperControl 独立处理。 */
static void u7_end_follow(void)
{
    for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
    {
        s_filters[i].min_pos = kManipJointParams[i].q_min;
        s_filters[i].max_pos = kManipJointParams[i].q_max;
    }
    s_u7_active = 0U;
    s_u7_axis_mask = 0U;
}

static uint8_t load_u7_command(uint32_t axis_mask, float out[MANIP_ARM_JOINT_NUM])
{
    if (axis_mask == 0U || (axis_mask & ~MANIP_U7_ALLOWED_AXIS_MASK) != 0U)
        return 0U;
    if (!follow_start_allowed(axis_mask))
        return 0U;

    for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
    {
        const ManipJointParam_t *p = &kManipJointParams[i];
        if (p->active == 0U || s_motors[i] == NULL)
        {
            out[i] = 0.0f;
            continue;
        }
        if ((axis_mask & (1UL << i)) != 0U)
        {
            const float target = g_u7_cmd_last_joint[i] * (float)p->sign;
            if (!valid_float(target))
                return 0U;
            if ((target < s_motors[i]->range.p_min) || (target > s_motors[i]->range.p_max))
                return 0U;

            s_filters[i].min_pos = p->q_min;
            s_filters[i].max_pos = p->q_max;
            out[i] = clampf(target, p->q_min, p->q_max);
        }
        else
        {
            s_filters[i].min_pos = p->q_min;
            s_filters[i].max_pos = p->q_max;
            const float hold = s_motors[i]->measure.position;
            if (!valid_float(hold))
                return 0U;
            out[i] = hold;
        }
    }
    return 1U;
}

/*
 * 每 300 ms 扫一次 7 个电机：
 *  - state==0 连续 3 次才重发使能；
 *  - state>1（过压/欠压/过流/过温/通信丢失）只锁存，不自动清错；
 *  - 安全层锁存或复位宽限期内不做任何自动恢复。
 */
static void motor_recovery(void)
{
    if ((g_safety_latched != 0U) || (s_safety_grace > 0U))
        return;

    s_detect_cnt++;
    if (s_detect_cnt <= (int)MANIP_ENABLE_DETECT_PERIOD)
        return;
    s_detect_cnt = 0;

    for (uint8_t i = 0U; i < MANIP_MOTOR_NUM; i++)
    {
        DMMotorInstance *motor = s_motors[i];
        if (motor == NULL)
            continue;

        const uint8_t state = motor->measure.state;
        if (state == 1U)
        {
            s_offline_cnt[i] = 0U;
        }
        else if (state == 0U)
        {
            if (s_offline_cnt[i] < 5U)
                s_offline_cnt[i]++;

            if (s_offline_cnt[i] >= MANIP_DISABLE_CONSECUTIVE)
            {
                DMMotorEnable(motor);
                s_offline_cnt[i] = 0U;
            }
        }
        else
        {
            /* 不自动 DMMotorClearError：锁存后等 g_safety_reset。 */
            safety_latch(SAFETY_FAULT_MOTOR(i));
        }
    }
}

/* 只在已验证的新鲜关节目标存在时开启位置环；保留故障处置的优先级。 */
static void update_follow_mode(uint8_t online)
{
#if MANIP_FREE_START_TELEOP
    if (g_safety_latched || g_gravity_abort || s_safety_grace)
        return;

    /* 尊重调试器手动选择的其他模式，不自动从LOCK/HOLD/OFF切换。 */
    if (s_auto_follow_active && g_gravity_mode != 3U)
        s_auto_follow_active = 0U;

    if (online && s_filters_ready && (s_command_active || s_payload_switch_hold) && !s_auto_zero_active)
    {
        if (g_gravity_mode == 1U)
        {
            g_gravity_mode = 3U;
            s_auto_follow_active = 1U;
        }
    }
    else if (s_auto_follow_active)
    {
        g_gravity_mode = 1U;
        s_auto_follow_active = 0U;
    }
#else
    (void)online;
#endif
}

static void send_outputs(void)
{
    float t_ff[MANIP_ARM_JOINT_NUM] = {0.0f};
    float kd_out[MANIP_ARM_JOINT_NUM] = {0.0f};

    if (s_filters_ready != 0U)
    {
        /*
         * URDF 模型需要六轴完整姿态。只有 6 个关节全部 active 且已注册
         * 时才计算；单关节台架测试请把 g_gravity_mode 保持为 0。
         */
        uint8_t gravity_ready = 1U;
        for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
        {
            if (kManipJointParams[i].active == 0U || s_motors[i] == NULL)
            {
                gravity_ready = 0U;
                break;
            }
        }

        if (gravity_ready != 0U)
        {
            float encoder[MANIP_ARM_JOINT_NUM];
            float velocity[MANIP_ARM_JOINT_NUM];
            float temp_mos[MANIP_ARM_JOINT_NUM];
            float temp_rotor[MANIP_ARM_JOINT_NUM];
            float torque_step[MANIP_ARM_JOINT_NUM];
            float v_max[MANIP_ARM_JOINT_NUM];

            for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
            {
                encoder[i] = s_motors[i]->measure.position;
                velocity[i] = s_motors[i]->measure.velocity;
                temp_mos[i] = s_motors[i]->measure.T_Mos;
                temp_rotor[i] = s_motors[i]->measure.T_Rotor;
                torque_step[i] = 2.0f * fabsf(s_motors[i]->range.t_max) / 4095.0f;
                v_max[i] = fabsf(s_motors[i]->range.v_max);
            }

            GravityControl_Update(encoder, velocity, temp_mos, temp_rotor,
                                  torque_step, v_max, MANIP_FILTER_DT_S,
                                  t_ff, kd_out);
        }
        else if (g_gravity_mode != 0U)
        {
            g_gravity_abort = 1U;
            g_gravity_fault = 6U;
        }

        /*
         * 安全层锁存后六轴 0 力矩，避免任何模式继续出力。
         * mode 3 下重力控制 abort（超速/过温/参数/反馈）时，
         * 不能只清 t_ff 后继续用 Kp/Kd 顶；这里统一停位置环。
         */
        if ((g_safety_latched != 0U) ||
            ((g_gravity_mode == 3U) && (g_gravity_abort != 0U)))
        {
            if ((g_gravity_mode == 3U) && (g_gravity_abort != 0U))
                safety_latch(SAFETY_FAULT_GRAVITY);

            for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
            {
                const ManipJointParam_t *p = &kManipJointParams[i];
                if (p->active == 0U || s_motors[i] == NULL)
                    continue;
                DMMotorSetMIT(s_motors[i], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            }
        }
        else if (g_gravity_mode == 4U)
        {
            /*
             * HOLD：移动时 native Kp=0、Kd=free damping；停下后
             * native Kp/Kd = hold_kp/hold_kd、pos=捕获的新姿态。
             * t_ff 始终是重力；abort 时改用刹车 Kd。
             */
            for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
            {
                const ManipJointParam_t *p = &kManipJointParams[i];
                if (p->active == 0U || s_motors[i] == NULL)
                    continue;

                if ((g_gravity_mask & (1UL << i)) == 0U)
                {
                    DMMotorSetMIT(s_motors[i], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
                }
                else if (g_gravity_abort != 0U)
                {
                    DMMotorSetMIT(s_motors[i], 0.0f, 0.0f,
                                  0.0f, kd_out[i], 0.0f);
                }
                else if (g_gravity_hold_active != 0U)
                {
                    DMMotorSetMIT(s_motors[i], g_gravity_hold_target[i], 0.0f,
                                  g_gravity_hold_kp[i], g_gravity_hold_kd[i],
                                  t_ff[i]);
                }
                else
                {
                    DMMotorSetMIT(s_motors[i], 0.0f, 0.0f,
                                  0.0f, g_gravity_damping[i], t_ff[i]);
                }
            }
        }
        else if (g_gravity_active != 0U)
        {
            /*
             * FREE / LOCK（包括 ramp-down 阶段）：不跑位置环，
             * MIT 的 p_des=v_des=Kp=0，只发软件力矩 t_ff；
             * 刹车时 kd_out 非 0。未被 mask 选中的轴发 0 力矩。
             */
            for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
            {
                const ManipJointParam_t *p = &kManipJointParams[i];
                if (p->active == 0U || s_motors[i] == NULL)
                    continue;

                if ((g_gravity_mask & (1UL << i)) != 0U)
                    DMMotorSetMIT(s_motors[i], 0.0f, 0.0f,
                                  0.0f, kd_out[i], t_ff[i]);
                else
                    DMMotorSetMIT(s_motors[i], 0.0f, 0.0f,
                                  0.0f, 0.0f, 0.0f);
            }
        }
        else
        {
            /* OFF / POSITION+FF：正常位置环，t_ff 在 mode 3 时是重力前馈。 */
            for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
            {
                const ManipJointParam_t *p = &kManipJointParams[i];
                if (p->active == 0U || s_motors[i] == NULL)
                    continue;

                if (g_payload_debug_axis == i)
                {
                    const float damping = -GravityPayload_Damping(i) * s_motors[i]->measure.velocity;
                    const float usable = fmaxf(0.0f, GravityPayload_Limit(i) -
                        2.0f * fabsf(s_motors[i]->range.t_max) / 4095.0f);
                    const float output = clampf(t_ff[i] + damping, -usable, usable);
                    g_gravity_damping_term[i] = damping;
                    g_gravity_out[i] = output;
                    DMMotorSetMIT(s_motors[i], 0.0f, 0.0f, 0.0f, 0.0f, output);
                }
                else
                    DMMotorSetMIT(s_motors[i], s_filters[i].target_pos, 0.0f,
                                  p->kp, p->kd, t_ff[i]);
            }
        }
    }
    else
    {
        /*
         * 达妙电机的反馈是问询式的：驱动器只在收到匹配 CAN ID 的帧时才回一帧状态。
         * 离线时如果完全不发帧，会形成“没反馈 -> 不发 MIT -> 更没反馈”的死锁
         * （上电逐个使能的 30 ms 间隔、调试暂停超过 100 ms 都会触发）。
         * 这里用 0 力矩 MIT 主动索取反馈，不会让电机出力。
         *
         * 注意：因为调试器暂停也会短暂进入这里，不能立刻 latch abort；
         * 否则每次暂停都会触发刹车并最终 fault=8。离线期间已经发 0 力矩，
         * 恢复反馈后重力控制可以继续。
         */
        for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
        {
            const ManipJointParam_t *p = &kManipJointParams[i];
            if (p->active == 0U || s_motors[i] == NULL)
                continue;

            DMMotorSetMIT(s_motors[i], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }
    }

    /* CAN6 使用 MIT 位置环；原 USART1 力矩回退已归档。 */
    if (s_motors[MANIP_GRIPPER_INDEX] != NULL)
    {
        DMMotorInstance *gripper = s_motors[MANIP_GRIPPER_INDEX];
        const uint8_t healthy = (s_filters_ready != 0U && g_safety_latched == 0U &&
            s_safety_grace == 0U && g_gravity_abort == 0U &&
            DMMotorIsOnline(gripper) && DMMotorIsEnabled(gripper));
        float position = 0.0f, kp = 0.0f, kd = 0.0f;
        GripperControl_Output(&s_gripper, HAL_GetTick(), healthy, gripper->measure.position,
                              gripper->measure.torque, MANIP_FILTER_DT_S, &position, &kp, &kd);
        DMMotorSetMIT(gripper, position, 0.0f, kp, kd, 0.0f);
    }
}

void ManipulatorInit(void)
{
    for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
    {
        DMMotor_Init_Config_s config = {
            .model = kManipJointParams[i].model,
            .can_id = kManipJointParams[i].can_id,
            .can_handle = &hfdcan1,
        };
        s_motors[i] = DMMotorInit(&config);
    }

    DMMotor_Init_Config_s gripper_config = {
        .model = DM_MOTOR_4310,
        .can_id = MANIP_GRIPPER_INDEX,
        .can_handle = &hfdcan1,
    };
    s_motors[MANIP_GRIPPER_INDEX] = DMMotorInit(&gripper_config);

    CC_Init(&huart1);
    /* 上电FREE+默认2kg；只有有效关节目标才能由update_follow_mode开启位置环。 */
    g_gravity_mode = MANIP_GRAVITY_MODE;
    g_gravity_active = 0U;
    g_payload_profile = GRAVITY_PAYLOAD_DEFAULT_PROFILE;
    s_auto_follow_active = 0U;
    g_payload_debug_axis = 0xFFU;
    Uart7CmdRxInit();
    ArmTelemetryInit();
    arm_tool_init();

    LOGINFO("[manip] init done");
}

static void send_telemetry(void)
{
    float angles[MANIP_ARM_JOINT_NUM];
    uint8_t valid_mask = 0U;

    for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
    {
        angles[i] = (s_motors[i] != NULL) ? s_motors[i]->measure.position : 0.0f;
        if (s_filters_ready != 0U && s_motors[i] != NULL &&
            s_motors[i]->rx_count != 0U && valid_motor_position(s_motors[i]) &&
            valid_float(angles[i]))
            valid_mask |= (uint8_t)(1U << i);
    }
    ArmTelemetryPoll(HAL_GetTick(), angles, valid_mask, g_safety_latched ? 1U : 0U);
}

void ManipulatorTask(void const *argument)
{
    (void)argument;

    /* 等待总线和驱动器上电稳定，再逐个使能 */
    osDelay(MANIP_POWER_ON_DELAY_MS);
    for (uint8_t i = 0U; i < MANIP_MOTOR_NUM; i++)
    {
        if (s_motors[i] != NULL)
            DMMotorEnable(s_motors[i]);
        osDelay(MANIP_ENABLE_DELAY_MS);
    }

    TickType_t last_wake = xTaskGetTickCount();

    for (;;)
    {
        const TickType_t now = xTaskGetTickCount();
        const uint32_t seq = CC_GetSeq();

        motor_recovery();

        const uint8_t online = feedback_online();
        safety_check(online);
        Uart7CmdRxService();
        process_payload_command(online);
        if (g_payload_switching || s_payload_switch_hold)
            s_last_cmd_seq = seq; /* 丢弃切换期间缓存的USART1旧目标。 */

        if (online == 0U)
        {
            s_filters_ready = 0U;
            s_command_active = 0U;
            s_auto_zero_active = 0U;
            u7_end_follow();
            s_last_u7_cmd_count = g_u7_cmd_valid_count;
        }
        else
        {
            if (s_filters_ready == 0U)
            {
                /* 首次在线：从反馈位置起步，可选自动回零（移动到 0 位） */
                init_filters();
                s_filters_ready = 1U;

                /* 自动回零只在本次上电第一次全部在线时执行一次，断联重连不再拉回 0 */
                if ((MANIP_AUTO_ZERO) && (s_auto_zero_done == 0U))
                {
                    for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
                    {
                        if (kManipJointParams[i].active != 0U)
                            s_target[i] = 0.0f;
                    }
                    s_command_active = 1U;
                    s_auto_zero_active = 1U;
                    s_auto_zero_done = 1U;
                }
                else
                {
                    s_auto_zero_active = 0U;
                }

                /* 忽略上线前缓存的旧指令 */
                s_last_cmd_seq = seq;
                s_last_cmd_tick = now;
                u7_end_follow();
                s_last_u7_cmd_count = g_u7_cmd_valid_count;
            }
            else if (seq != s_last_cmd_seq && !g_payload_switching && !s_payload_switch_hold)
            {
                float command[MANIP_ARM_JOINT_NUM];
                s_auto_zero_active = 0U; // 新指令接管，不再追自动回零目标

                if (load_command(command) != 0U)
                {
                    payload_debug_stop();
                    u7_end_follow();
                    if (s_command_active == 0U)
                        reset_filters_to_feedback();

                    memcpy(s_target, command, sizeof(s_target));
                    s_command_active = 1U;
                    s_last_cmd_tick = now;
                }
                else
                {
                    s_command_active = 0U;
                    u7_end_follow();
                    reset_filters_to_feedback();
                }
                s_last_cmd_seq = seq;
            }

#if MANIP_U7_CMD_APPLY
            if (g_u7_cmd_valid_count != s_last_u7_cmd_count)
            {
                s_last_u7_cmd_count = g_u7_cmd_valid_count;
                if (g_u7_cmd_last_button[MANIP_U7_MAGIC_BUTTON_INDEX] == MANIP_U7_MAGIC_BUTTON_VALUE)
                {
                    float command[MANIP_ARM_JOINT_NUM];
                    const uint32_t axis_mask = (uint32_t)g_u7_cmd_last_button[MANIP_U7_MASK_BUTTON_INDEX];
                    uint8_t buttons[CC_BUTTON_NUM];
                    for (uint8_t i = 0U; i < CC_BUTTON_NUM; ++i)
                        buttons[i] = g_u7_cmd_last_button[i];
                    (void)GripperControl_Accept(&s_gripper, buttons, HAL_GetTick());
                    /* mask=0 is a gripper-only frame. Do not touch joint targets,
                     * joint filters or the joint-command timeout. */
                    if (axis_mask != 0U && !g_payload_switching &&
                        (!s_payload_switch_hold ||
                         (buttons[2] == 0xB2U && buttons[3] == g_payload_profile)))
                    {
                        s_auto_zero_active = 0U;
                        if (((buttons[2] == 0xB2U && buttons[3] == g_payload_profile) ||
                             (buttons[2] != 0xB2U && g_payload_profile == 0U)) &&
                            load_u7_command(axis_mask, command) != 0U)
                        {
                            payload_debug_stop();
                            if (!s_payload_switch_hold &&
                                (s_command_active == 0U || s_u7_active == 0U))
                                reset_filters_to_feedback();
                            s_payload_switch_hold = 0U;
                            s_payload_resume_mask = 0U;
                            memcpy(s_target, command, sizeof(s_target));
                            s_u7_active = 1U;
                            s_u7_axis_mask = axis_mask;
                            s_command_active = 1U;
                            s_last_cmd_tick = now;
                        }
                        else
                        {
                            s_payload_switch_hold = 0U;
                            s_payload_resume_mask = 0U;
                            s_command_active = 0U;
                            u7_end_follow();
                            reset_filters_to_feedback();
                        }
                    }
                }
            }
#endif

            /* 自动回零期间不套用指令超时，直到参考位置真正到达 0 */
            if (s_auto_zero_active != 0U)
            {
                uint8_t reached = 1U;
                for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
                {
                    const ManipJointParam_t *p = &kManipJointParams[i];
                    if (p->active == 0U)
                        continue;

                    /* 若 0 位被软限位挡住，则以被截断后的目标为准 */
                    const float desired = clampf(0.0f, p->q_min, p->q_max);
                    if (fabsf(s_filters[i].target_pos - desired) > MANIP_AUTO_ZERO_TOL)
                    {
                        reached = 0U;
                        break;
                    }
                }

                if (reached != 0U)
                    s_auto_zero_active = 0U;
                else
                    s_last_cmd_tick = now;
            }

            /* 指令超时：停止追目标、丢弃旧参考；自动跟随由下方切回FREE。 */
            if ((s_command_active != 0U) && (s_auto_zero_active == 0U) &&
                ((now - s_last_cmd_tick) > pdMS_TO_TICKS(MANIP_CMD_TIMEOUT_MS)))
            {
                s_command_active = 0U;
                u7_end_follow();
                reset_filters_to_feedback();
            }

            if (s_command_active != 0U)
            {
                for (uint8_t i = 0U; i < MANIP_ARM_JOINT_NUM; i++)
                {
                    const ManipJointParam_t *p = &kManipJointParams[i];
                    if (p->active == 0U || s_motors[i] == NULL)
                        continue;
                    /* 路线B测试：未被本次掩码选中的轴不更新滤波器，保持当前实测姿态 */
                    if (s_u7_active != 0U && (s_u7_axis_mask & (1UL << i)) == 0U)
                        continue;

                    JointFilter_Update(&s_filters[i], s_target[i], MANIP_FILTER_DT_S);
                }
            }
        }

        update_follow_mode(online);
        send_outputs();
        send_telemetry();

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MANIP_CTRL_PERIOD_MS));
    }
}
