#include "teach_replay.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

volatile uint8_t g_teach_request;
volatile uint8_t g_teach_state, g_teach_error;
volatile float g_teach_speed = 0.4f;
volatile float g_teach_entry_speed = 0.2f;
volatile uint32_t g_teach_end_hold_ms = 1000U, g_teach_point_index;
volatile float g_teach_time_s, g_teach_target_rad[TEACH_DOF];

void TeachReplay_Init(TeachReplay *r) { memset(r, 0, sizeof(*r)); }

uint8_t TeachReplay_Active(const TeachReplay *r)
{
    return r->state >= TEACH_ENTRY && r->state <= TEACH_HOLD;
}

static TeachError pose_valid(const float q[TEACH_DOF], const TeachAxisConfig a[TEACH_DOF])
{
    for (uint8_t i=0; i<TEACH_DOF; ++i)
    {
        if (!isfinite(q[i])) return TEACH_ERR_DATA;
        if (q[i]<a[i].min_rad || q[i]>a[i].max_rad) return TEACH_ERR_LIMIT;
    }
    return TEACH_OK;
}

TeachError TeachReplay_Validate(const TeachTrajectory *t, const TeachAxisConfig a[TEACH_DOF],
                               const TeachOptions *o, uint8_t payload)
{
    if (t==NULL || t->points==NULL || t->count<2U) return TEACH_ERR_EMPTY;
    if (a==NULL || o==NULL || t->count>100000U || t->axis_mask!=TEACH_ALL_AXES ||
        t->payload>1U || t->points[0].time_ms!=0U ||
        !isfinite(o->speed) || o->speed<=0.0f || o->speed>1.0f ||
        !isfinite(o->entry_speed) || o->entry_speed<=0.0f || o->entry_speed>1.0f ||
        o->max_gap_ms==0U || o->max_gap_ms>150U || o->end_hold_ms>60000U)
        return TEACH_ERR_DATA;
    if (t->payload!=payload) return TEACH_ERR_PAYLOAD;
    /* Bound one replay to an hour, including extremely small speed factors. */
    if (t->points[t->count-1U].time_ms/o->speed>3600000.0f) return TEACH_ERR_DATA;
    for (uint8_t i=0; i<TEACH_DOF; ++i)
        if (!isfinite(a[i].min_rad) || !isfinite(a[i].max_rad) ||
            a[i].min_rad>=a[i].max_rad || !isfinite(a[i].omega) || a[i].omega<=0.0f ||
            a[i].omega>50.0f || !isfinite(a[i].max_vel) || a[i].max_vel<=0.0f ||
            !isfinite(a[i].tracking_error_rad) || a[i].tracking_error_rad<=0.0f)
            return TEACH_ERR_DATA;
    for (uint32_t n=0; n<t->count; ++n)
    {
        TeachError e=pose_valid(t->points[n].encoder_rad,a);
        if (e!=TEACH_OK) return e;
        if (n==0U) continue;
        if (t->points[n].time_ms<=t->points[n-1U].time_ms) return TEACH_ERR_DATA;
        float seconds=(t->points[n].time_ms-t->points[n-1U].time_ms)*0.001f;
        for (uint8_t i=0; i<TEACH_DOF; ++i)
            if (fabsf(t->points[n].encoder_rad[i]-t->points[n-1U].encoder_rad[i])*
                o->speed/seconds>a[i].max_vel+0.00001f) return TEACH_ERR_SPEED;
    }
    return TEACH_OK;
}

TeachError TeachReplay_Start(TeachReplay *r, const TeachTrajectory *t,
                            const TeachAxisConfig a[TEACH_DOF], const TeachOptions *o,
                            const float actual[TEACH_DOF], uint8_t payload, uint32_t now_ms)
{
    if (TeachReplay_Active(r)) return TEACH_ERR_BUSY;
    TeachError e=TeachReplay_Validate(t,a,o,payload);
    if (e==TEACH_OK) e=actual==NULL ? TEACH_ERR_DATA : pose_valid(actual,a);
    if (e!=TEACH_OK) { r->state=TEACH_ERROR; r->error=e; return e; }
    r->trajectory=t; r->options=*o;
    memcpy(r->axes,a,sizeof(r->axes));
    r->play_ms=0.0f; r->point_index=0U; r->last_ms=r->phase_ms=now_ms;
    float seconds=0.0f;
    for (uint8_t i=0; i<TEACH_DOF; ++i)
    {
        JointFilter_Init(&r->reference[i],actual[i],a[i].omega,
                         fminf(o->entry_speed,a[i].max_vel),a[i].min_rad,a[i].max_rad);
        r->target[i]=actual[i];
        seconds=fmaxf(seconds,fabsf(t->points[0].encoder_rad[i]-actual[i])/
                               r->reference[i].max_vel);
    }
    if (!isfinite(seconds) || seconds>3600.0f)
    { r->state=TEACH_ERROR; r->error=TEACH_ERR_DATA; return r->error; }
    r->phase_timeout_ms=(uint32_t)(seconds*1000.0f)+10000U;
    r->state=TEACH_ENTRY; r->error=TEACH_OK;
    return TEACH_OK;
}

void TeachReplay_Stop(TeachReplay *r, TeachError error)
{
    r->state=error==TEACH_OK ? TEACH_STOPPED : TEACH_ERROR;
    r->error=error;
}

static uint8_t reached(const TeachReplay *r, const float q[TEACH_DOF], const float actual[TEACH_DOF])
{
    for (uint8_t i=0; i<TEACH_DOF; ++i)
        if (fabsf(q[i]-r->target[i])>0.002f || fabsf(q[i]-actual[i])>0.05f)
            return 0U;
    return 1U;
}

void TeachReplay_Update(TeachReplay *r, const float actual[TEACH_DOF],
                        uint8_t healthy, uint8_t payload, uint32_t now_ms)
{
    if (!TeachReplay_Active(r)) return;
    if (!healthy) { TeachReplay_Stop(r,TEACH_ERR_HEALTH); return; }
    if (payload!=r->trajectory->payload) { TeachReplay_Stop(r,TEACH_ERR_PAYLOAD); return; }
    TeachError e=pose_valid(actual,r->axes);
    if (e!=TEACH_OK) { TeachReplay_Stop(r,e); return; }
    for (uint8_t i=0; i<TEACH_DOF; ++i)
        if (fabsf(r->target[i]-actual[i])>r->axes[i].tracking_error_rad)
        { TeachReplay_Stop(r,TEACH_ERR_TRACKING); return; }
    uint32_t dt=now_ms-r->last_ms;
    if (dt>r->options.max_gap_ms) { TeachReplay_Stop(r,TEACH_ERR_TIMING); return; }
    if (dt==0U) return;
    r->last_ms=now_ms;
    const TeachTrajectory *t=r->trajectory;
    float desired[TEACH_DOF];
    if (r->state==TEACH_ENTRY)
        memcpy(desired,t->points[0].encoder_rad,sizeof(desired));
    else if (r->state==TEACH_PLAY)
    {
        r->play_ms=fminf(r->play_ms+dt*r->options.speed,(float)t->points[t->count-1U].time_ms);
        while (r->point_index+1U<t->count-1U && t->points[r->point_index+1U].time_ms<=r->play_ms)
            ++r->point_index;
        const TeachPoint *a=&t->points[r->point_index], *b=a+1;
        float f=(r->play_ms-a->time_ms)/(b->time_ms-a->time_ms);
        for (uint8_t i=0; i<TEACH_DOF; ++i)
            desired[i]=a->encoder_rad[i]+f*(b->encoder_rad[i]-a->encoder_rad[i]);
        if (r->play_ms>=t->points[t->count-1U].time_ms)
        { r->state=TEACH_SETTLE; r->phase_ms=now_ms; r->phase_timeout_ms=10000U; }
    }
    else memcpy(desired,t->points[t->count-1U].encoder_rad,sizeof(desired));

    /* Same 10ms integration granularity as the board joint-filter task. */
    while (dt>0U)
    {
        uint32_t step=dt>10U ? 10U : dt;
        for (uint8_t i=0; i<TEACH_DOF; ++i)
        {
            JointFilter_Update(&r->reference[i],desired[i],step*0.001f);
            r->target[i]=r->reference[i].target_pos;
        }
        dt-=step;
    }
    for (uint8_t i=0; i<TEACH_DOF; ++i)
        if (fabsf(r->target[i]-actual[i])>r->axes[i].tracking_error_rad)
        { TeachReplay_Stop(r,TEACH_ERR_TRACKING); return; }

    if (r->state==TEACH_ENTRY || r->state==TEACH_SETTLE)
    {
        if (reached(r,desired,actual))
        {
            if (r->state==TEACH_ENTRY)
            {
                r->state=TEACH_PLAY;
                for (uint8_t i=0; i<TEACH_DOF; ++i) r->reference[i].max_vel=r->axes[i].max_vel;
            }
            else { r->state=TEACH_HOLD; r->phase_ms=now_ms; }
        }
        else if ((uint32_t)(now_ms-r->phase_ms)>r->phase_timeout_ms)
            TeachReplay_Stop(r,TEACH_ERR_TIMEOUT);
    }
    else if (r->state==TEACH_HOLD && (uint32_t)(now_ms-r->phase_ms)>=r->options.end_hold_ms)
        r->state=TEACH_DONE;
}
