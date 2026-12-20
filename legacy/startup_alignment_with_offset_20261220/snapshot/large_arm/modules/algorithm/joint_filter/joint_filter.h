#ifndef JOINT_FILTER_H
#define JOINT_FILTER_H

#include <stdint.h>

/*
 * 单关节二阶临界阻尼参考轨迹：
 *   a = omega^2 * (q_cmd - q_ref) - 2 * omega * qd_ref
 * 输出的是给电机的平滑参考位置，不是反馈值。
 */
typedef struct
{
    float target_pos; // 当前平滑位置参考
    float target_vel; // 轨迹内部速度状态
    float omega;      // 跟随频率
    float max_vel;    // 参考速度上限
    float max_acc;    // 参考加速度上限
    float min_pos;    // 软件下限
    float max_pos;    // 软件上限
} JointFilter_t;

/* 初始化：从给定位置开始保持 */
void JointFilter_Init(JointFilter_t *filter, float position, float omega,
                      float max_vel, float max_acc, float min_pos, float max_pos);

/* 断联重接、非法目标或保护触发时，把起点重新落在当前反馈位置 */
void JointFilter_ResetToPosition(JointFilter_t *filter, float position);

/* 单步更新，dt 必须与实际控制周期一致（100 Hz 时为 0.01 s） */
void JointFilter_Update(JointFilter_t *filter, float q_cmd, float dt);

/* Fixed low-speed reference, keeping soft position limits and max_vel. */
void JointFilter_UpdateFixedSpeed(JointFilter_t *filter, float q_cmd, float speed, float dt);

/* 参考位置与反馈位置误差超过 max_error 时返回 0 */
uint8_t JointFilter_TrackingSafe(const JointFilter_t *filter, float feedback, float max_error);

#endif // JOINT_FILTER_H
