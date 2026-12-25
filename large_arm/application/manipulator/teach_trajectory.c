#include "teach_trajectory.h"
#include <stddef.h>

/* 默认空轨迹：不预置任何运动。用tools/export_teach.py从PC录制JSON导出替换。
 * 坐标是CAN0..CAN5原始编码器rad；不是URDF角度，不包含夹爪。
 * 起始时间必须为0，后续严格递增；本版仅支持完整六轴、指定负载。
 */
const TeachTrajectory kTeachTrajectory = {
    .points = NULL,
    .count = 0U,
    .payload = 0U,
    .axis_mask = TEACH_ALL_AXES,
};
