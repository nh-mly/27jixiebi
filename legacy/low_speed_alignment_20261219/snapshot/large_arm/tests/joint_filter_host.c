#include "joint_filter.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void reach(float start, float goal, float expected)
{
    JointFilter_t filter;
    JointFilter_Init(&filter, start, 6.0f, 0.3f, 0.8f, -1.0f, 1.0f);
    for (unsigned i = 0; i < 20000U; ++i)
    {
        const float previous = filter.target_pos;
        JointFilter_UpdateFixedSpeed(&filter, goal, 0.01f, 0.01f);
        assert(fabsf(filter.target_pos - previous) <= 0.0001005f);
        assert(fabsf(filter.target_vel) <= 0.01f);
        if (expected > start)
            assert(filter.target_pos >= previous && filter.target_pos <= expected);
        else
            assert(filter.target_pos <= previous && filter.target_pos >= expected);
        if (filter.target_pos == expected)
        {
            assert(filter.target_vel == 0.0f);
            JointFilter_UpdateFixedSpeed(&filter, goal, 0.01f, 0.01f);
            assert(filter.target_pos == expected && filter.target_vel == 0.0f);
            return;
        }
    }
    assert(!"fixed-speed target was not reached");
}

int main(void)
{
    reach(-0.5f, 0.5f, 0.5f);
    reach(0.5f, -0.5f, -0.5f);
    reach(0.0f, 3.0f, 1.0f);
    reach(0.0f, -3.0f, -1.0f);
    reach(0.0f, 0.000025f, 0.000025f);
    /* Feedback can initially lie outside the configured range; return slowly. */
    reach(-1.01f, 0.0f, 0.0f);
    JointFilter_t filter;
    JointFilter_Init(&filter, 0.0f, 6.0f, 0.005f, 0.8f, -1.0f, 1.0f);
    JointFilter_UpdateFixedSpeed(&filter, 1.0f, 0.01f, 0.01f);
    assert(fabsf(filter.target_pos - 0.00005f) < 0.0000001f);
    assert(filter.target_vel == 0.005f);
    /* Reverse a moving target without carrying the previous velocity. */
    JointFilter_UpdateFixedSpeed(&filter, -1.0f, 0.01f, 0.01f);
    assert(fabsf(filter.target_pos) < 0.0000001f);
    assert(filter.target_vel == -0.005f);
    assert(JointFilter_TrackingSafe(&filter, 0.2f, 0.1f) == 0U);
    JointFilter_ResetToPosition(&filter, 0.3f);
    assert(filter.target_pos == 0.3f && filter.target_vel == 0.0f);
    puts("PASS fixed-speed reference, bounds, direction, reset and tracking protection");
    return 0;
}
