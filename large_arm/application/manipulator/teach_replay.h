#ifndef TEACH_REPLAY_H
#define TEACH_REPLAY_H

#include <stdint.h>
#include "joint_filter.h"

#define TEACH_DOF 6U
#define TEACH_ALL_AXES 0x3FU

typedef struct {
    uint32_t time_ms;                 /* 首帧为0，严格递增 */
    float encoder_rad[TEACH_DOF];     /* CAN0..CAN5原始编码器坐标 */
} TeachPoint;

typedef struct {
    const TeachPoint *points;
    uint32_t count;
    uint8_t payload;                  /* 0空载/1额外2kg，启动时必须匹配 */
    uint8_t axis_mask;                /* 本版只支持完整六轴 */
} TeachTrajectory;

typedef struct {
    float min_rad, max_rad, omega, max_vel, tracking_error_rad;
} TeachAxisConfig;

typedef struct {
    float speed, entry_speed;         /* 轨迹倍速 / 进入起点速度rad/s */
    uint32_t end_hold_ms, max_gap_ms;
} TeachOptions;

typedef enum {
    TEACH_IDLE=0, TEACH_ENTRY=1, TEACH_PLAY=2, TEACH_SETTLE=3,
    TEACH_HOLD=4, TEACH_DONE=5, TEACH_STOPPED=6, TEACH_ERROR=7
} TeachState;

typedef enum {
    TEACH_OK=0, TEACH_ERR_EMPTY=1, TEACH_ERR_DATA=2, TEACH_ERR_LIMIT=3,
    TEACH_ERR_SPEED=4, TEACH_ERR_PAYLOAD=5, TEACH_ERR_HEALTH=6,
    TEACH_ERR_TRACKING=7, TEACH_ERR_TIMING=8, TEACH_ERR_TIMEOUT=9,
    TEACH_ERR_BUSY=10
} TeachError;

typedef struct {
    TeachState state;
    TeachError error;
    const TeachTrajectory *trajectory;
    TeachAxisConfig axes[TEACH_DOF];
    TeachOptions options;
    JointFilter_t reference[TEACH_DOF];
    float target[TEACH_DOF];
    float play_ms;
    uint32_t point_index, last_ms, phase_ms, phase_timeout_ms;
} TeachReplay;

void TeachReplay_Init(TeachReplay *replay);
uint8_t TeachReplay_Active(const TeachReplay *replay);
TeachError TeachReplay_Validate(const TeachTrajectory *trajectory,
                               const TeachAxisConfig axes[TEACH_DOF],
                               const TeachOptions *options, uint8_t payload);
TeachError TeachReplay_Start(TeachReplay *replay, const TeachTrajectory *trajectory,
                            const TeachAxisConfig axes[TEACH_DOF], const TeachOptions *options,
                            const float actual[TEACH_DOF], uint8_t payload, uint32_t now_ms);
void TeachReplay_Stop(TeachReplay *replay, TeachError error);
/* healthy必须包含在线、使能、温度/速度/故障和负载有效性；输出为已滤波参考。 */
void TeachReplay_Update(TeachReplay *replay, const float actual[TEACH_DOF],
                        uint8_t healthy, uint8_t payload, uint32_t now_ms);

/* 调试器/后续上位机入口：写一次请求，控制任务会消费并清零。 */
#define TEACH_REQUEST_START 1U
#define TEACH_REQUEST_STOP  2U
extern volatile uint8_t g_teach_request;
extern volatile uint8_t g_teach_state, g_teach_error;
extern volatile float g_teach_speed, g_teach_entry_speed;
extern volatile uint32_t g_teach_end_hold_ms, g_teach_point_index;
extern volatile float g_teach_time_s, g_teach_target_rad[TEACH_DOF];

#endif
