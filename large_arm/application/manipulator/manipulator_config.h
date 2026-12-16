#ifndef MANIPULATOR_CONFIG_H
#define MANIPULATOR_CONFIG_H

/* 控制频率与周期 */
#define MANIP_CTRL_HZ              100U
#define MANIP_CTRL_PERIOD_MS       (1000U / MANIP_CTRL_HZ)
#define MANIP_FILTER_DT_S          (1.0f / (float)MANIP_CTRL_HZ)

/* 上电与使能时序 */
#define MANIP_POWER_ON_DELAY_MS    1500U
#define MANIP_ENABLE_DELAY_MS      30U

/* 指令超时：超过 150 ms 没有新帧则停止追新目标，保持当前位置 */
#define MANIP_CMD_TIMEOUT_MS       150U

/* 掉使能检测：每 300 ms 扫一次，连续 3 次 state==0 才重发使能 */
#define MANIP_ENABLE_DETECT_PERIOD 30U
#define MANIP_DISABLE_CONSECUTIVE  3U

/* 上电自动回零：移动到 0 位，不发送 0xFE（不重设编码器零点） */
#define MANIP_AUTO_ZERO            0
#define MANIP_AUTO_ZERO_TOL        0.01f

/* 跟随误差保护：参考位置与反馈位置差超限时停止追新目标 */
#define MANIP_TRACKING_PROT        1

/* 夹爪：纯力矩开合 */
#define MANIP_GRIPPER_TORQUE       3.0f
#define MANIP_GRIPPER_KD           0.05f

#endif // MANIPULATOR_CONFIG_H