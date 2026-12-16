#include "bsp_init.h"
#include "robot.h"
#include "robot_task.h"
#include "manipulator.h"

void RobotInit(void)
{
    /* 初始化期间关闭中断；ManipulatorInit 只做注册，不使用阻塞延时 */
    __disable_irq();

    BSPInit();
    ManipulatorInit();
    OSTaskInit();

    __enable_irq();
}

void RobotTask(void)
{
    /* 机械臂控制由独立的 ManipulatorTask 以 100 Hz 运行，此函数保留为空 */
}
