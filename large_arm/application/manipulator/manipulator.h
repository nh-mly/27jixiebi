#ifndef MANIPULATOR_H
#define MANIPULATOR_H

#include <stdint.h>

/*
 * 下位机安全层故障锁存。
 * 写 1 到 g_safety_reset 才会清除；故障原因仍在时会再次锁存。
 * bit0~bit6：对应电机 state > 1（过压/欠压/过流/过温/通信丢失等）
 * bit8：超速（阈值沿用 g_gravity_max_speed，当前 3 rad/s）
 * bit9：过温（阈值沿用 g_gravity_max_temp，当前 60 ℃）
 * bit10：mode 3 重力控制 abort（参数/反馈/限速等）
 * bit11：板端示教运行中限位/跟随/时序/数据异常
 */
extern volatile uint32_t g_safety_fault;
extern volatile uint8_t g_safety_latched;
extern volatile uint8_t g_safety_reset;

#define SAFETY_FAULT_MOTOR(i)  (1UL << (i))
#define SAFETY_FAULT_OVERSPEED (1UL << 8)
#define SAFETY_FAULT_OVERTEMP  (1UL << 9)
#define SAFETY_FAULT_GRAVITY   (1UL << 10)
#define SAFETY_FAULT_TEACH     (1UL << 11) /* 板端示教运行中限位/跟随/时序/数据异常 */

/* 在 RTOS 启动前调用：注册 7 个电机、串口协议、运动学工具箱 */
void ManipulatorInit(void);

/* 100 Hz 控制任务入口，用作 osThreadDef 的线程函数 */
void ManipulatorTask(void const *argument);

#endif // MANIPULATOR_H
