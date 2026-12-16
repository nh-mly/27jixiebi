/* 该文件只用于任务初始化，只能被 robot.c 包含 */
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "robot.h"
#include "daemon.h"
#include "manipulator.h"
#include "bsp_log.h"

osThreadId manipulatorTaskHandle;
osThreadId daemonTaskHandle;

void StartMANIPULATORTASK(void const *argument);
void StartDAEMONTASK(void const *argument);

/**
 * @brief 创建机械臂控制任务与看门狗任务
 */
void OSTaskInit(void)
{
    osThreadDef(manipulatortask, StartMANIPULATORTASK, osPriorityAboveNormal, 0, 1024);
    manipulatorTaskHandle = osThreadCreate(osThread(manipulatortask), NULL);

    osThreadDef(daemontask, StartDAEMONTASK, osPriorityNormal, 0, 128);
    daemonTaskHandle = osThreadCreate(osThread(daemontask), NULL);
}

__attribute__((noreturn)) void StartMANIPULATORTASK(void const *argument)
{
    LOGINFO("[freeRTOS] Manipulator Task Start");
    ManipulatorTask(argument);

    /* ManipulatorTask 正常情况下不会返回，这里只是兜底 */
    for (;;)
        osDelay(1000);
}

__attribute__((noreturn)) void StartDAEMONTASK(void const *argument)
{
    (void)argument;
    LOGINFO("[freeRTOS] Daemon Task Start");

    for (;;)
    {
        DaemonTask();
        osDelay(10);
    }
}
