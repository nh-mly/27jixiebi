#ifndef GRAVITY_PAYLOAD_URDF_H
#define GRAVITY_PAYLOAD_URDF_H

#include "gravity_urdf.h"

/* 上电默认负载：0=空载，1=额外g_payload_mass_kg（当前2kg）。 */
#define GRAVITY_PAYLOAD_DEFAULT_PROFILE 0U

extern volatile uint8_t g_payload_profile;
/* 运行中负载切换：平滑过渡的是重力前馈，保持夹爪状态。 */
extern volatile uint8_t g_payload_switching;
extern volatile float g_payload_switch_s;
void GravityControl_BeginPayloadSwitch(uint8_t profile);
extern volatile float g_payload_mass_kg;
extern volatile float g_payload_scale[GRAVITY_DOF];
extern volatile float g_payload_limit[GRAVITY_DOF];
extern volatile int8_t g_payload_dir[GRAVITY_DOF];
extern volatile float g_payload_damping[GRAVITY_DOF];
extern volatile float g_payload_friction_c[GRAVITY_DOF];
extern volatile float g_payload_friction_v[GRAVITY_DOF];
extern volatile float g_payload_deadband[GRAVITY_DOF];
extern volatile uint8_t g_payload_debug_axis;

float GravityPayload_ExtraMass(void);
uint8_t GravityPayload_Valid(void);
uint8_t GravityPayload_Set(uint8_t axis, const float values[6], int8_t direction);
void GravityPayload_Get(uint8_t axis, float values[6], int8_t *direction);
float GravityPayload_Scale(uint8_t axis);
float GravityPayload_Limit(uint8_t axis);
int8_t GravityPayload_Direction(uint8_t axis);
float GravityPayload_Damping(uint8_t axis);
float GravityPayload_FrictionC(uint8_t axis);
float GravityPayload_FrictionV(uint8_t axis);
float GravityPayload_Deadband(uint8_t axis);

#endif
