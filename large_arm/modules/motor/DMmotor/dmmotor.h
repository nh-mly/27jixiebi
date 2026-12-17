#ifndef DMMOTOR_H
#define DMMOTOR_H

#include <stdint.h>
#include "bsp_can.h"
#include "daemon.h"
#include "dm_motor_def.h"

/* 7 个关节 + 1 个余量 */
#define DM_MOTOR_CNT 8
/* 达妙反馈帧发往 Master ID；新机构配置为 命令CAN_ID + 0x10 */
#define DM_MASTER_ID_OFFSET 0x10

/* 达妙反馈解析结果 */
typedef struct
{
    uint8_t id;
    uint8_t state;
    float velocity;
    float last_position;
    float position;
    float torque;
    float T_Mos;
    float T_Rotor;
    int32_t total_round;
} DM_Motor_Measure_s;

/* 电机实例 */
typedef struct
{
    DMMotorModel_e model;
    DMMotorRange_t range;
    uint8_t can_id;              // 发送 MIT 命令的目标 CAN ID
    DM_Motor_Measure_s measure;
    float torque_ref;            // DMMotorSetRef 的兼容缓存
    uint8_t enabled;
    uint8_t lost;                // Daemon 超时后置 1
    CANInstance *motor_can_instance;
    DaemonInstance *motor_daemon;
    uint32_t last_rx_tick;
    uint32_t rx_count;
    uint32_t id_mismatch_count;  // 反馈载荷里的 ID 与 can_id 不一致的次数
} DMMotorInstance;

/* 初始化配置：一个电机一个 CANInstance */
typedef struct
{
    DMMotorModel_e model;
    uint8_t can_id;
    FDCAN_HandleTypeDef *can_handle;
} DMMotor_Init_Config_s;

/*
 * 注册一个达妙电机。
 * - tx_id = can_id
 * - rx_id = can_id + 0x10 (Master ID)
 * - 只注册 CAN 与 Daemon，不自动使能、不自动置零
 */
DMMotorInstance *DMMotorInit(DMMotor_Init_Config_s *config);

/* MIT 位置/速度/力矩混合控制，内部做 NaN 检查与协议饱和 */
void DMMotorSetMIT(DMMotorInstance *motor, float position, float velocity,
                   float kp, float kd, float torque);

/* 兼容接口：只缓存力矩参考，不主动发送 */
void DMMotorSetRef(DMMotorInstance *motor, float torque_ref);

void DMMotorEnable(DMMotorInstance *motor);      // 0xFC
void DMMotorDisable(DMMotorInstance *motor);     // 0xFD
void DMMotorClearError(DMMotorInstance *motor);  // 0xFB
void DMMotorSetZero(DMMotorInstance *motor);     // 0xFE，仅手动调用

uint8_t DMMotorIsOnline(DMMotorInstance *motor);  // Daemon 未超时
uint8_t DMMotorIsEnabled(DMMotorInstance *motor); // state == 1

#endif // DMMOTOR_H
