#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

/*
 * 本工程是单机械臂板配置，不再使用框架里的底盘/云台/发射/双板宏。
 * 机械臂的关节、电机、限位、KP/KD、滤波参数集中在：
 *     application/manipulator/manipulator_params.h
 *     application/manipulator/manipulator_config.h
 */

#define MANIPULATOR_BOARD

#endif // ROBOT_DEF_H
