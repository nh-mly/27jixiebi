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

/* 夹爪 MIT 位置环；按实机负方向打开，O=0rad，C=2rad。 */
#define MANIP_GRIPPER_MIN_RAD      0.0f
#define MANIP_GRIPPER_MAX_RAD      2.0f
#define MANIP_GRIPPER_OPEN_RAD     MANIP_GRIPPER_MIN_RAD
#define MANIP_GRIPPER_CLOSE_RAD    MANIP_GRIPPER_MAX_RAD
#define MANIP_GRIPPER_KP           5.0f
#define MANIP_GRIPPER_KD           0.2f
#define MANIP_GRIPPER_SPEED_RAD_S  0.3f

/* UART7 位置夹爪：沿用 0x0302，button[1]=0xA7，button[0]=0保持/1开/2合/3释放。
 * 六轴 mask 可以为 0（仅夹爪）；超时沿用 MANIP_CMD_TIMEOUT_MS。 */
#define MANIP_U7_GRIPPER_ACTION_INDEX 0U
#define MANIP_U7_GRIPPER_MAGIC_INDEX  1U
#define MANIP_U7_GRIPPER_MAGIC_VALUE  0xA7U

/* 路线B：UART7 0x0302 遥操作测试（纯位置，按掩码选轴跟随）。
 * 仅当 0x0302 的 button[5] == 0xA5 时应用；button[4] 为本次允许跟随的 CAN 轴掩码
 * （bit0=CAN0 ... bit5=CAN5）。CAN0..CAN5 均已标定允许；夹爪 CAN6 不在此掩码范围内。
 * --cmdtest 的全 0 测试帧仍会被忽略。 */
#define MANIP_U7_CMD_APPLY             1
#define MANIP_U7_ALLOWED_AXIS_MASK     0x3FU   /* CAN0..CAN5 全部允许 */
#define MANIP_U7_MASK_BUTTON_INDEX     4U
#define MANIP_U7_MAGIC_BUTTON_INDEX    5U
#define MANIP_U7_MAGIC_BUTTON_VALUE    0xA5U
#define MANIP_U7_FOLLOW_MAX_OFFSET_RAD 0.80f

/* 启动低速对齐使用button[3]=0x5A；限位和原跟随窗口仍生效。 */
#define MANIP_U7_ALIGN_BUTTON_INDEX    3U
#define MANIP_U7_ALIGN_BUTTON_VALUE    0x5AU
#define MANIP_U7_ALIGN_SPEED_RAD_S     0.01f
#define MANIP_U7_ALIGN_TOL_RAD         0.01f

/* 重力控制模式：0=纯 MIT 位置；3=POSITION+FF（位置控制 + 重力前馈） */
#define MANIP_GRAVITY_MODE             3U

#endif // MANIPULATOR_CONFIG_H
