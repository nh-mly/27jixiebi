#ifndef DM_MOTOR_DEF_H
#define DM_MOTOR_DEF_H

#include <stdint.h>

/*
 * 达妙 MIT 协议的归一化量程。
 * 这些值必须与驱动器内部 RID 21/22/23 (PMAX/VMAX/TMAX) 一致，
 * 否则位置/速度/力矩的浮点-整数换算会整体偏移。
 *
 * 当前默认值来自 LeRobot / openarm_can 的公开表：
 *   DM4310  : 12.5 / 45 / 10
 *   DM4340P : 12.5 / 10 / 28   (VMAX 8 还是 10、TMAX 27 还是 28 待核实)
 *   DM8009  : 12.5 / 45 / 54
 *   DM10010 : 12.5 / 20 / 200  (200 是 MIT 归一化上限，实际峰值约 150 N·m)
 *
 * 首次上电前请用达妙上位机读取每台电机的 RID 21/22/23 并回填本表。
 */
#define DM_RANGE_VERIFIED 0

typedef enum
{
    DM_MOTOR_4310 = 0,
    DM_MOTOR_4340P,
    DM_MOTOR_8009,
    DM_MOTOR_10010,
    DM_MOTOR_MODEL_CNT
} DMMotorModel_e;

typedef struct
{
    float p_min;
    float p_max;
    float v_min;
    float v_max;
    float t_min;
    float t_max;
} DMMotorRange_t;

extern const DMMotorRange_t kDMMotorRanges[DM_MOTOR_MODEL_CNT];

/* 返回 NULL 表示型号非法 */
const DMMotorRange_t *DMMotorGetRange(DMMotorModel_e model);

#endif // DM_MOTOR_DEF_H
