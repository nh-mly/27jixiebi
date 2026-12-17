#include "dmmotor.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "stdlib.h"
#include "string.h"

#if (DM_RANGE_VERIFIED == 0)
#warning "DMMotor PMAX/VMAX/TMAX are unverified; read RID 21/22/23 from each motor before power-up"
#endif

/*
 * 量程表。
 * 若修改这里的任何数值，请同步确认驱动器 RID 21/22/23。
 */
const DMMotorRange_t kDMMotorRanges[DM_MOTOR_MODEL_CNT] = {
    /* 4310 实测 VMAX=30（同学 A1-A6 硬件核对表），不是旧默认 45 */
    [DM_MOTOR_4310]   = {-12.5f, 12.5f, -30.0f, 30.0f, -10.0f, 10.0f},
    [DM_MOTOR_4340P]  = {-12.5f, 12.5f, -10.0f, 10.0f, -28.0f, 28.0f},
    [DM_MOTOR_8009]   = {-12.5f, 12.5f, -45.0f, 45.0f, -54.0f, 54.0f},
    [DM_MOTOR_10010]  = {-12.5f, 12.5f, -20.0f, 20.0f, -200.0f, 200.0f},
};

static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT] = {NULL};
static uint8_t idx;

const DMMotorRange_t *DMMotorGetRange(DMMotorModel_e model)
{
    if (model >= DM_MOTOR_MODEL_CNT)
        return NULL;
    return &kDMMotorRanges[model];
}

static float constrain_f32(float value, float minimum, float maximum)
{
    if (value > maximum)
        return maximum;
    if (value < minimum)
        return minimum;
    return value;
}

static uint8_t valid_f32(float value)
{
    /* NaN 参与位域换算会得到不可预测的整数，直接丢弃 */
    return ((value == value) && (value >= -1000000.0f) && (value <= 1000000.0f)) ? 1U : 0U;
}

static uint32_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    const float span = x_max - x_min;
    const uint32_t max_int = (1u << bits) - 1u;
    x = constrain_f32(x, x_min, x_max);
    return (uint32_t)((x - x_min) * (float)max_int / span);
}

static float uint_to_float(uint32_t x_int, float x_min, float x_max, uint8_t bits)
{
    const float span = x_max - x_min;
    const uint32_t max_int = (1u << bits) - 1u;
    return (float)x_int * span / (float)max_int + x_min;
}

static void DMMotorLostCallback(void *owner)
{
    DMMotorInstance *motor = (DMMotorInstance *)owner;
    if (motor != NULL)
        motor->lost = 1;
}

static void DMMotorDecode(CANInstance *motor_can)
{
    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id;
    if (motor == NULL || motor_can->rx_len < 8)
        return;

    const uint8_t *rx = motor_can->rx_buff;
    const uint8_t id = rx[0] & 0x0Fu;

    motor->measure.id = id;
    motor->measure.state = (uint8_t)(rx[0] >> 4);
    if (id != motor->can_id)
        motor->id_mismatch_count++;

    motor->measure.last_position = motor->measure.position;
    motor->measure.position = uint_to_float(
        ((uint32_t)rx[1] << 8) | rx[2],
        motor->range.p_min, motor->range.p_max, 16);
    motor->measure.velocity = uint_to_float(
        ((uint32_t)rx[3] << 4) | ((uint32_t)rx[4] >> 4),
        motor->range.v_min, motor->range.v_max, 12);
    motor->measure.torque = uint_to_float(
        (((uint32_t)(rx[4] & 0x0Fu)) << 8) | rx[5],
        motor->range.t_min, motor->range.t_max, 12);
    motor->measure.T_Mos = (float)rx[6];
    motor->measure.T_Rotor = (float)rx[7];

    motor->lost = 0;
    motor->last_rx_tick = (uint32_t)DWT_GetTimeline_ms();
    motor->rx_count++;
    if (motor->motor_daemon != NULL)
        DaemonReload(motor->motor_daemon);
}

static void DMMotorSetMode(DMMotorInstance *motor, uint8_t cmd)
{
    if (motor == NULL || motor->motor_can_instance == NULL)
        return;

    /* 使能/失能/清错/置零命令：前 7 字节 0xFF，最后 1 字节为命令 */
    memset(motor->motor_can_instance->tx_buff, 0xFF, 8);
    motor->motor_can_instance->tx_buff[7] = cmd;
    CANTransmit(motor->motor_can_instance, 1);
}

DMMotorInstance *DMMotorInit(DMMotor_Init_Config_s *config)
{
    if (config == NULL || config->can_handle == NULL)
        return NULL;

    const DMMotorRange_t *range = DMMotorGetRange(config->model);
    if (range == NULL)
        return NULL;

    if (idx >= DM_MOTOR_CNT)
    {
        LOGERROR("[dm] motor instance exceeded max count");
        return NULL;
    }

    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    if (motor == NULL)
        return NULL;
    memset(motor, 0, sizeof(DMMotorInstance));

    motor->model = config->model;
    motor->range = *range;
    motor->can_id = config->can_id;

    CAN_Init_Config_s can_config = {
        .can_handle = config->can_handle,
        .tx_id = config->can_id,
        .rx_id = (uint32_t)config->can_id + DM_MASTER_ID_OFFSET,
        .can_module_callback = DMMotorDecode,
        .id = motor,
    };
    motor->motor_can_instance = CANRegister(&can_config);

    Daemon_Init_Config_s daemon_config = {
        .reload_count = 10, // 100 Hz 的 DaemonTask，10 次 = 100 ms
        .init_count = 0,
        .callback = DMMotorLostCallback,
        .owner_id = motor,
    };
    motor->motor_daemon = DaemonRegister(&daemon_config);

    dm_motor_instance[idx++] = motor;
    return motor;
}

void DMMotorSetMIT(DMMotorInstance *motor, float position, float velocity,
                   float kp, float kd, float torque)
{
    if (motor == NULL || motor->motor_can_instance == NULL)
        return;

    if (!valid_f32(position) || !valid_f32(velocity) || !valid_f32(kp) ||
        !valid_f32(kd) || !valid_f32(torque))
    {
        LOGWARNING("[dm] invalid MIT command dropped");
        return;
    }

    position = constrain_f32(position, motor->range.p_min, motor->range.p_max);
    velocity = constrain_f32(velocity, motor->range.v_min, motor->range.v_max);
    torque = constrain_f32(torque, motor->range.t_min, motor->range.t_max);
    kp = constrain_f32(kp, 0.0f, 500.0f);
    kd = constrain_f32(kd, 0.0f, 5.0f);

    const uint32_t p_tmp = float_to_uint(position, motor->range.p_min, motor->range.p_max, 16);
    const uint32_t v_tmp = float_to_uint(velocity, motor->range.v_min, motor->range.v_max, 12);
    const uint32_t kp_tmp = float_to_uint(kp, 0.0f, 500.0f, 12);
    const uint32_t kd_tmp = float_to_uint(kd, 0.0f, 5.0f, 12);
    const uint32_t t_tmp = float_to_uint(torque, motor->range.t_min, motor->range.t_max, 12);

    uint8_t *tx = motor->motor_can_instance->tx_buff;
    tx[0] = (uint8_t)(p_tmp >> 8);
    tx[1] = (uint8_t)(p_tmp);
    tx[2] = (uint8_t)(v_tmp >> 4);
    tx[3] = (uint8_t)(((v_tmp & 0x0Fu) << 4) | (kp_tmp >> 8));
    tx[4] = (uint8_t)(kp_tmp);
    tx[5] = (uint8_t)(kd_tmp >> 4);
    tx[6] = (uint8_t)(((kd_tmp & 0x0Fu) << 4) | (t_tmp >> 8));
    tx[7] = (uint8_t)(t_tmp);

    CANTransmit(motor->motor_can_instance, 1);
}

void DMMotorSetRef(DMMotorInstance *motor, float torque_ref)
{
    if (motor != NULL)
        motor->torque_ref = torque_ref;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->enabled = 1;
    DMMotorSetMode(motor, 0xFC);
}

void DMMotorDisable(DMMotorInstance *motor)
{
    if (motor == NULL)
        return;
    motor->enabled = 0;
    DMMotorSetMode(motor, 0xFD);
}

void DMMotorClearError(DMMotorInstance *motor)
{
    DMMotorSetMode(motor, 0xFB);
}

void DMMotorSetZero(DMMotorInstance *motor)
{
    /* 仅手动调用：会把当前位置写成编码器零点，上电流程禁止自动发送 */
    DMMotorSetMode(motor, 0xFE);
}

uint8_t DMMotorIsOnline(DMMotorInstance *motor)
{
    if (motor == NULL || motor->motor_daemon == NULL)
        return 0;
    return DaemonIsOnline(motor->motor_daemon);
}

uint8_t DMMotorIsEnabled(DMMotorInstance *motor)
{
    if (motor == NULL)
        return 0;
    return (motor->measure.state == 1U) ? 1U : 0U;
}
