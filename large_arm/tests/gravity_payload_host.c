#include "gravity_urdf.h"
#include "gravity_payload_urdf.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    float encoder[GRAVITY_DOF] = {0};
    float velocity[GRAVITY_DOF] = {0};
    float temperature[GRAVITY_DOF];
    float step[GRAVITY_DOF];
    float vmax[GRAVITY_DOF];
    float torque[GRAVITY_DOF], kd[GRAVITY_DOF];
    assert(g_payload_profile == GRAVITY_PAYLOAD_DEFAULT_PROFILE && g_payload_mass_kg == 2.0f);
    assert(GravityPayload_ExtraMass() == (GRAVITY_PAYLOAD_DEFAULT_PROFILE ? 2.0f : 0.0f));
    float defaults[6]; int8_t direction;
    g_payload_profile = 1U;
    GravityPayload_Get(1, defaults, &direction);
    float changed[6] = {0.9f, 20.0f, 0.2f, 0.05f, 0.0f, 0.06f};
    const float empty_scale = g_gravity_scale[1];
    const float other_scale = g_payload_scale[2];
    assert(GravityPayload_Set(1, changed, -1));
    assert(g_payload_scale[1] == 0.9f && g_payload_dir[1] == -1);
    assert(g_gravity_scale[1] == empty_scale);
    assert(g_payload_scale[2] == other_scale);
    assert(!GravityPayload_Set(6, changed, 1));
    changed[5] = 0;
    assert(!GravityPayload_Set(1, changed, 1));
    assert(GravityPayload_Set(1, defaults, direction));
    for (unsigned i = 0; i < GRAVITY_DOF; ++i)
    {
        temperature[i] = 20.0f;
        step[i] = 0.001f;
        vmax[i] = 30.0f;
        g_gravity_scale[i] = 1.0f;
        g_gravity_dir[i] = 1;
        g_gravity_limit[i] = 1000.0f;
        g_payload_scale[i] = 1.0f;
        g_payload_dir[i] = 1;
        g_payload_limit[i] = 1000.0f;
    }
    g_payload_mass_kg = -1.0f;
    g_gravity_mode = 3U;
    GravityControl_Update(encoder, velocity, temperature, temperature, step, vmax,
                          0.01f, torque, kd);
    assert(g_gravity_abort != 0U && g_gravity_fault == 1U);
    g_payload_mass_kg = NAN;
    g_gravity_reset = 1U;
    GravityControl_Update(encoder, velocity, temperature, temperature, step, vmax,
                          0.01f, torque, kd);
    assert(g_gravity_abort != 0U && g_gravity_fault == 1U);

    /* Real controller: 0.5s transition blends old/new gravity without dropping support to zero. */
    g_payload_mass_kg = 2.0f;
    g_payload_profile = 0U;
    g_gravity_ramp_s = 0.0f;
    g_gravity_reset = 1U;
    GravityControl_Update(encoder, velocity, temperature, temperature, step, vmax,
                          0.01f, torque, kd);
    float previous[6];
    for (unsigned i=0;i<6;++i) previous[i]=g_gravity_gravity_term[i];
    GravityControl_BeginPayloadSwitch(1U);
    GravityControl_Update(encoder, velocity, temperature, temperature, step, vmax,
                          0.25f, torque, kd);
    assert(g_payload_switching && !g_gravity_abort);
    const int sign[6]={-1,-1,-1,-1,1,1};
    for (unsigned i=0;i<6;++i)
        assert(fabsf(g_gravity_gravity_term[i]-(previous[i]+g_gravity_model[i]*sign[i])*.5f)<.00003f);
    GravityControl_Update(encoder, velocity, temperature, temperature, step, vmax,
                          0.25f, torque, kd);
    assert(!g_payload_switching);
    for (unsigned i=0;i<6;++i) previous[i]=g_gravity_gravity_term[i];
    GravityControl_BeginPayloadSwitch(0U);
    GravityControl_Update(encoder, velocity, temperature, temperature, step, vmax,
                          0.25f, torque, kd);
    assert(g_payload_switching);
    for (unsigned i=0;i<6;++i)
        assert(fabsf(g_gravity_gravity_term[i]-(previous[i]+g_gravity_model[i]*sign[i])*.5f)<.00003f);
    GravityControl_Update(encoder, velocity, temperature, temperature, step, vmax,
                          0.25f, torque, kd);
    assert(!g_payload_switching);

    float payload;
    while (scanf("%f %f %f %f %f %f %f", &payload, &encoder[0], &encoder[1],
                 &encoder[2], &encoder[3], &encoder[4], &encoder[5]) == 7)
    {
        g_payload_profile = payload > 0 ? 1U : 0U;
        g_payload_mass_kg = payload;
        g_gravity_reset = 1U;
        GravityControl_Update(encoder, velocity, temperature, temperature, step, vmax,
                              0.01f, torque, kd);
        assert(g_gravity_abort == 0U);
        for (unsigned i = 0; i < GRAVITY_DOF; ++i)
            printf(i == 5 ? "%.9g\n" : "%.9g ", (double)g_gravity_model[i]);
    }
    return 0;
}
