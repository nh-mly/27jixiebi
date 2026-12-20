#include "joint_filter.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void move_to(JointFilter_t *filter, float command, float expected)
{
    for (int i = 0; i < 4000; ++i)
    {
        const float previous = filter->target_pos;
        JointFilter_Update(filter, command, 0.01f);
        assert(isfinite(filter->target_pos));
        assert(fabsf(filter->target_vel) <= 0.300001f);
        assert(fabsf(filter->target_pos - previous) <= 0.003001f);
        assert(filter->target_pos >= filter->min_pos - 0.000001f);
        assert(filter->target_pos <= filter->max_pos + 0.000001f);
    }
    assert(fabsf(filter->target_pos - expected) < 0.0001f);
}

int main(void)
{
    JointFilter_t filter;
    /* A large target step is speed-limited, without the former acceleration cap. */
    JointFilter_Init(&filter, 0.0f, 6.0f, 0.3f, -1.5f, 1.5f);
    JointFilter_Update(&filter, 1.2f, 0.01f);
    assert(fabsf(filter.target_vel - 0.3f) < 0.000001f);
    /* Travel beyond the former +/-0.80 session window, then reverse. */
    move_to(&filter, 1.2f, 1.2f);
    move_to(&filter, -1.2f, -1.2f);

    /* CAN1's physical-coordinate software limits still clamp both directions. */
    JointFilter_Init(&filter, -0.8f, 6.0f, 0.3f, -1.5989f, 0.86f);
    move_to(&filter, 10.0f, 0.86f);
    move_to(&filter, -10.0f, -1.5989f);
    JointFilter_ResetToPosition(&filter, -0.5f);
    assert(filter.target_pos == -0.5f && filter.target_vel == 0.0f);
    JointFilter_Update(&filter, 0.5f, 0.0f);
    assert(filter.target_pos == -0.5f && filter.target_vel == 0.0f);
    puts("PASS joint filter speed/position limits and extended travel");
    return 0;
}
