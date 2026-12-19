#include "joint_filter.h"
#include <math.h>
#include <stddef.h>

/* 注意参数顺序：limit_num(value, max, min) */
static float limit_num(float num, float max, float min)
{
    if (num >= max)
        return max;
    if (num <= min)
        return min;
    return num;
}

void JointFilter_Init(JointFilter_t *filter, float position, float omega,
                      float max_vel, float max_acc, float min_pos, float max_pos)
{
    if (filter == NULL)
        return;

    filter->target_pos = position;
    filter->target_vel = 0.0f;
    filter->omega = omega;
    filter->max_vel = max_vel;
    filter->max_acc = max_acc;
    filter->min_pos = min_pos;
    filter->max_pos = max_pos;
}

void JointFilter_ResetToPosition(JointFilter_t *filter, float position)
{
    if (filter == NULL)
        return;

    filter->target_pos = position;
    filter->target_vel = 0.0f;
}

void JointFilter_Update(JointFilter_t *filter, float q_cmd, float dt)
{
    if (filter == NULL || dt <= 0.0f)
        return;

    /* 第一道保护：进入轨迹生成器的目标必须在软限位内 */
    q_cmd = limit_num(q_cmd, filter->max_pos, filter->min_pos);

    float error = q_cmd - filter->target_pos;
    if (error == 0.0f)
    {
        filter->target_vel = 0.0f;
        return;
    }

    float acc = filter->omega * filter->omega * error
              - 2.0f * filter->omega * filter->target_vel;

    acc = limit_num(acc, filter->max_acc, -filter->max_acc);
    filter->target_vel += acc * dt;
    filter->target_vel = limit_num(filter->target_vel, filter->max_vel, -filter->max_vel);

    float next_pos = filter->target_pos + filter->target_vel * dt;

    /* 饱和模型可能越过目标点，到达目标时直接停住，避免越界和回摆 */
    if (((error > 0.0f) && (next_pos >= q_cmd)) ||
        ((error < 0.0f) && (next_pos <= q_cmd)))
    {
        filter->target_pos = q_cmd;
        filter->target_vel = 0.0f;
    }
    else
    {
        filter->target_pos = next_pos;
    }
}

void JointFilter_UpdateFixedSpeed(JointFilter_t *filter, float q_cmd, float speed, float dt)
{
    if (filter == NULL || dt <= 0.0f || speed <= 0.0f)
        return;

    q_cmd = limit_num(q_cmd, filter->max_pos, filter->min_pos);
    const float error = q_cmd - filter->target_pos;
    const float velocity = fminf(speed, filter->max_vel);
    const float step = velocity * dt;
    if (fabsf(error) <= step)
    {
        filter->target_pos = q_cmd;
        filter->target_vel = 0.0f;
    }
    else
    {
        filter->target_vel = (error > 0.0f) ? velocity : -velocity;
        filter->target_pos += filter->target_vel * dt;
    }
}

uint8_t JointFilter_TrackingSafe(const JointFilter_t *filter, float feedback, float max_error)
{
    if (filter == NULL)
        return 0;
    return (fabsf(filter->target_pos - feedback) > max_error) ? 0U : 1U;
}
