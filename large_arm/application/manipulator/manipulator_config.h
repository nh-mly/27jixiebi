#ifndef MANIPULATOR_CONFIG_H
#define MANIPULATOR_CONFIG_H

/* 控制频率与周期 */
#define MANIP_CTRL_HZ              100U
#define MANIP_CTRL_PERIOD_MS       (1000U / MANIP_CTRL_HZ)
#define MANIP_FILTER_DT_S          (1.0f / (float)MANIP_CTRL_HZ)

/* 上电与使能时序 */
#define MANIP_POWER_ON_DELAY_MS    1500U
#define MANIP_ENABLE_DELAY_MS      30U

/* 指令超时：超过 150 ms 没有新帧停止追目标；自动跟随结束后回到 FREE。 */
#define MANIP_CMD_TIMEOUT_MS       150U

/* 掉使能检测：每 300 ms 扫一次，连续 3 次 state==0 才重发使能 */
#define MANIP_ENABLE_DETECT_PERIOD 30U
#define MANIP_DISABLE_CONSECUTIVE  3U

/* 上电自动回零：移动到 0 位，不发送 0xFE（不重设编码器零点） */
#define MANIP_AUTO_ZERO            0
#define MANIP_AUTO_ZERO_TOL        0.01f

/* 夹爪仍用MIT位置环：O向负方向打开，C向正方向闭合；反馈力矩达到阈值后捕获当前位置保持。
 * 不再用0/11rad作为开合端点。下面±12.5rad仅为DM4310当前协议位置量程。 */
#define MANIP_GRIPPER_MIN_RAD      (-12.5f)
#define MANIP_GRIPPER_MAX_RAD      12.5f
#ifndef MANIP_GRIPPER_OPEN_STOP_NM
#define MANIP_GRIPPER_OPEN_STOP_NM  0.4f
#endif
#ifndef MANIP_GRIPPER_CLOSE_STOP_NM
#define MANIP_GRIPPER_CLOSE_STOP_NM 0.4f
#endif
#define MANIP_GRIPPER_KP           5.0f
#define MANIP_GRIPPER_KD           0.2f
#define MANIP_GRIPPER_SPEED_RAD_S  5.0f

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

/* 上电模式：1=FREE自由补偿；3=位置控制+重力前馈（上电保持当前位置）。 */
#define MANIP_GRAVITY_MODE             1U

/* FREE启动后，收到通过校验的关节目标才进入mode3；超时/离线/非法目标返回FREE。
 * 故障锁存或重力abort时不自动切换、不清故障。仅夹爪帧不会启动关节位置环。 */
#define MANIP_FREE_START_TELEOP        1U

#endif // MANIPULATOR_CONFIG_H
