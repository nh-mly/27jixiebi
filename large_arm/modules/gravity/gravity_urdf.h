#ifndef GRAVITY_URDF_H
#define GRAVITY_URDF_H

#include <stdint.h>

/*
 * URDF 六轴重力补偿 + 完整上位机控制律移植。
 *
 * 逻辑来源：arm-new-gravity/xiaobi-ubuntu-fresh - 01
 *   - can/urdf_gravity.py                 URDF 正运动学 + 重力矩
 *   - can/gravity_comp.py                 free / lock / 阻尼 / 摩擦 / 斜坡 / 保护
 *   - config/arm_v7_calibration.json      encoder_zero / position_sign
 *   - config/gravity_tuning.json          逐轴 gain / direction / limit / damping / friction / hold
 *   - config/gravity_trial.json           速度 / 温度 / 刹车阈值
 *
 * 关节顺序为 J0..J5（下标 0..5）。J6 夹爪开合不参与，
 * URDF 的 link6 已包含夹爪质量。
 */

#define GRAVITY_DOF 6U

/* ---- 控制模式 ----
 * 0 = OFF：正常 MIT 位置控制，不加重力
 * 1 = FREE：Kp=Kd=0，t_ff = 重力 + 软件阻尼 + 摩擦，按 mask 输出
 * 2 = LOCK：Kp=Kd=0，t_ff = 重力 + hold PD + 阻尼，摩擦关闭
 * 3 = POSITION+FF：正常位置控制 + 重力与摩擦前馈（不加软件阻尼）
 * 4 = HOLD：移动时 kp=0、native Kd=free damping；停下后捕获新姿态，
 *            native Kp=hold_kp、Kd=hold_kd，抱住新位置（随动随停）
 */
extern volatile uint8_t  g_gravity_mode;      /* 0..4，启动值由MANIP_GRAVITY_MODE设置 */
extern volatile uint8_t  g_gravity_active;    /* 1=当前应发软件力矩（含 ramp-down） */
extern volatile uint32_t g_gravity_mask;      /* bit0=J0 ... bit5=J5，默认0x3F */
extern volatile uint8_t  g_gravity_reset;     /* 写 1 清 abort/fault/ramp */
extern volatile uint8_t  g_gravity_abort;     /* 1=已中止，输出刹车/零力矩 */
extern volatile uint8_t  g_gravity_fault;     /* 1 参数/数值,2 编码器,3 hold误差,
                                                 4 超速,5 温度,6 反馈,7 loop,8 刹车 */
/* ---- 重力项 ---- */
extern volatile float g_gravity_gain;                    /* 全局倍率，默认1.0 */
extern volatile float g_gravity_scale[GRAVITY_DOF];      /* 逐轴重力倍率 */
extern volatile int8_t g_gravity_dir[GRAVITY_DOF];       /* 逐轴重力方向 */
extern volatile float g_gravity_limit[GRAVITY_DOF];      /* 空载逐轴软件/前馈限幅N.m，不含原生位置环 */
/* ---- 软件阻尼 / 摩擦（free 模式） ---- */
extern volatile float g_gravity_damping[GRAVITY_DOF];
extern volatile float g_gravity_friction_c[GRAVITY_DOF];
extern volatile float g_gravity_friction_v[GRAVITY_DOF];
extern volatile float g_gravity_friction_deadband[GRAVITY_DOF];
/* ---- lock 模式 ---- */
extern volatile float g_gravity_hold_kp[GRAVITY_DOF];
extern volatile float g_gravity_hold_kd[GRAVITY_DOF];
extern volatile float g_gravity_hold_err[GRAVITY_DOF];          /* LOCK 误差上限 */
extern volatile float g_gravity_hold_release_err[GRAVITY_DOF];  /* HOLD 释放误差阈值 */
extern volatile float g_gravity_hold_vel;                       /* HOLD 释放速度阈值 rad/s */
extern volatile uint8_t g_gravity_hold_active;           /* 只读：HOLD 当前是否抱住 */
extern volatile float g_gravity_hold_target[GRAVITY_DOF];/* 只读：HOLD 当前目标 */
/* ---- 启停 / 保护阈值 ---- */
extern volatile float g_gravity_ramp_s;                  /* 默认 1.0 */
extern volatile float g_gravity_max_speed;               /* rad/s, 默认 3.0 */
extern volatile float g_gravity_brake_abort_speed;       /* rad/s, 默认 5.0 */
extern volatile float g_gravity_brake_timeout;           /* s, 默认 1.0 */
extern volatile float g_gravity_brake_stop_speed;        /* rad/s, 默认 0.5 */
extern volatile float g_gravity_brake_settle;            /* s, 默认 0.1 */
extern volatile float g_gravity_max_temp;                /* degC, 默认 60 */
extern volatile float g_gravity_brake_kd;                /* 请求 Kd, 默认 5 */

/* ---- 调试快照 ---- */
extern volatile float g_gravity_encoder[GRAVITY_DOF];
extern volatile float g_gravity_q[GRAVITY_DOF];
extern volatile float g_gravity_velocity[GRAVITY_DOF];
extern volatile float g_gravity_temp[GRAVITY_DOF];
extern volatile float g_gravity_model[GRAVITY_DOF];      /* URDF hold_torque */
extern volatile float g_gravity_gravity_term[GRAVITY_DOF];
extern volatile float g_gravity_damping_term[GRAVITY_DOF];
extern volatile float g_gravity_friction_term[GRAVITY_DOF];
extern volatile float g_gravity_hold_term[GRAVITY_DOF];
extern volatile float g_gravity_error[GRAVITY_DOF];
extern volatile float g_gravity_kd_out[GRAVITY_DOF];
extern volatile float g_gravity_out[GRAVITY_DOF];
extern volatile float g_gravity_ramp;

/*
 * 100 Hz 调用。
 * encoder/velocity : 电机反馈位置/速度（motor[i].measure）
 * temp_mos/temp_rotor : 电机温度
 * torque_step : 该型号 MIT 力矩编码步长 = 2*TMAX/4095
 * v_max : 该型号 VMAX（正数）
 * dt : 控制周期，秒
 * t_ff / kd_out : 给 MIT 的前馈力矩和原生 Kd（刹车时非 0）
 */
void GravityControl_Update(const float encoder[GRAVITY_DOF],
                           const float velocity[GRAVITY_DOF],
                           const float temp_mos[GRAVITY_DOF],
                           const float temp_rotor[GRAVITY_DOF],
                           const float torque_step[GRAVITY_DOF],
                           const float v_max[GRAVITY_DOF],
                           float dt,
                           float t_ff[GRAVITY_DOF],
                           float kd_out[GRAVITY_DOF]);

/* 仅用于离线/预览：不含阻尼/摩擦/斜坡/保护。 */
void GravityUrdf_Calculate(const float encoder[GRAVITY_DOF],
                           float torque[GRAVITY_DOF]);

#endif /* GRAVITY_URDF_H */
