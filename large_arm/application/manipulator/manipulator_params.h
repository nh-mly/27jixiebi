#ifndef MANIPULATOR_PARAMS_H
#define MANIPULATOR_PARAMS_H

#include "dm_motor_def.h"
#include <stdint.h>

#define MANIP_ARM_JOINT_NUM 6U
#define MANIP_MOTOR_NUM     7U
#define MANIP_GRIPPER_INDEX 6U

/*
 * 参数表版本：
 *   0 = 占位值（旧机械臂几何 + 保守增益），首次上电前必须核对
 *   1 = 已按新机械臂 DH/限位/质量/增益标定
 */
#define MANIP_PARAM_REV 1

#if (MANIP_PARAM_REV == 0) && !defined(MANIP_PARAM_WARNED)
#define MANIP_PARAM_WARNED
#warning "manipulator_params.h uses conservative placeholder values; verify limits/DH/KP/KD before power-up"
#endif

typedef struct
{
    DMMotorModel_e model;
    uint8_t can_id;
    int8_t sign;        // 关节方向：控制器正方向与电机正方向一致时为 +1
    uint8_t active;     // 1=参与在线检查/限位/发包
    float q_min;        // 软件下限 (rad)
    float q_max;        // 软件上限 (rad)
    float kp;
    float kd;
    float omega;        // 二阶参考滤波频率
    float max_vel;      // 参考速度上限 (rad/s)
    float max_acc;      // 参考加速度上限 (rad/s^2)
    float track_err;    // 跟随误差保护阈值 (rad)
    /* 旧的二余弦重力前馈已由 modules/gravity/gravity_urdf.c 取代；
     * 以下 ff_* 仅保留结构兼容，不再参与 MIT 发送。 */
    float ff_a;
    float ff_phi;
    float ff_b;
    float ff_psi;
} ManipJointParam_t;

/*
 * 软限位为实测编码器坐标（DM Tool / measure.position）。
 * 连续关节：CAN ID 0（DM8009）和 CAN ID 3（DM4340P），用电机 PMAX ±12.5 rad 作为有限软件边界。
 * CAN ID 1/2/4/5 为有限行程关节；CAN ID 5 软限位为 -1.6645 ~ 3.8412 rad。
 * 夹爪 CAN ID 6（DM4310）由 gripper_control 独立按 0.0 ~ 2.0 rad 位置控制。
 * 重力前馈由 modules/gravity/gravity_urdf.c 负责，ff_* 已停用。
 */
static const ManipJointParam_t kManipJointParams[MANIP_ARM_JOINT_NUM] = {
    // CAN ID 0: DM8009（连续关节）
    {
        .model = DM_MOTOR_8009, .can_id = 0, .sign = 1, .active = 1,
        /* 连续关节：软件按电机 PMAX ±12.5 rad 截断；线缆有限时改小 */
        .q_min = -12.5f, .q_max = 12.5f, .kp = 88.0f, .kd = 3.8f,
        .omega = 6.0f, .max_vel = 0.3f, .max_acc = 1.4f, .track_err = 0.10f,
        .ff_a = 0.0f, .ff_phi = 0.0f, .ff_b = 0.0f, .ff_psi = 0.0f,
    },
    // CAN ID 1: DM10010
    {
        .model = DM_MOTOR_10010, .can_id = 1, .sign = 1, .active = 1,
        .q_min = -1.5989f, .q_max = 0.86f, .kp = 88.0f, .kd = 3.8f,
        .omega = 6.0f, .max_vel = 0.3f, .max_acc = 0.8f, .track_err = 0.05f,
        .ff_a = 0.0f, .ff_phi = 0.0f, .ff_b = 0.0f, .ff_psi = 0.0f,
    },
    // CAN ID 2: DM10010
    {
        .model = DM_MOTOR_10010, .can_id = 2, .sign = 1, .active = 1,
        .q_min = -1.1637f, .q_max = 0.0f, .kp = 88.0f, .kd = 3.8f,
        .omega = 6.0f, .max_vel = 0.3f, .max_acc = 0.8f, .track_err = 0.10f,
        .ff_a = 0.0f, .ff_phi = 0.0f, .ff_b = 0.0f, .ff_psi = 0.0f,
    },
    // CAN ID 3: DM4340P（连续关节）
    {
        .model = DM_MOTOR_4340P, .can_id = 3, .sign = 1, .active = 1,
        /* 连续关节：软件按电机 PMAX ±12.5 rad 截断；线缆有限时改小 */
        .q_min = -12.5f, .q_max = 12.5f, .kp = 30.0f, .kd = 1.0f,
        .omega = 6.0f, .max_vel = 0.3f, .max_acc = 0.8f, .track_err = 0.08f,
        .ff_a = 0.0f, .ff_phi = 0.0f, .ff_b = 0.0f, .ff_psi = 0.0f,
    },
    // CAN ID 4: DM4340P
    {
        .model = DM_MOTOR_4340P, .can_id = 4, .sign = 1, .active = 1,
        .q_min = -1.6794f, .q_max = 1.7634f, .kp = 120.0f, .kd = 3.8f,
        .omega = 6.0f, .max_vel = 0.3f, .max_acc = 0.8f, .track_err = 0.08f,
        .ff_a = 0.0f, .ff_phi = 0.0f, .ff_b = 0.0f, .ff_psi = 0.0f,
    },
    // CAN ID 5: DM4310
    {
        .model = DM_MOTOR_4310, .can_id = 5, .sign = 1, .active = 1,
        .q_min = -1.6645f, .q_max = 3.8412f, .kp = 100.0f, .kd = 4.0f,
        .omega = 6.0f, .max_vel = 0.3f, .max_acc = 0.8f, .track_err = 0.08f,
        .ff_a = 0.0f, .ff_phi = 0.0f, .ff_b = 0.0f, .ff_psi = 0.0f,
    },
};

#endif // MANIPULATOR_PARAMS_H
