#include "teach_replay.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static TeachPoint points[] = {
    {0U,   {0,0,0,0,0,0}},
    {500U, {.1f,.1f,.1f,.1f,.1f,.1f}},
    {1000U,{.2f,.2f,.2f,.2f,.2f,.2f}}
};
static TeachTrajectory trajectory = {points,3U,0U,63U};
static TeachAxisConfig axes[6];
static TeachOptions options = {.4f,.2f,100U,120U};

static void defaults(void)
{
    for (unsigned i=0;i<6;++i) axes[i]=(TeachAxisConfig){-1,1,6,.8f,.35f};
}

int main(void)
{
    defaults();
    TeachReplay r;
    TeachReplay_Init(&r);
    float q[6]={0};
    assert(!TeachReplay_Active(&r));
    TeachTrajectory empty={0};
    assert(TeachReplay_Start(&r,&empty,axes,&options,q,0,0)==TEACH_ERR_EMPTY);
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,1,0)==TEACH_ERR_PAYLOAD);
    points[1].time_ms=0;
    assert(TeachReplay_Validate(&trajectory,axes,&options,0)==TEACH_ERR_DATA);
    points[1].time_ms=500;
    points[1].encoder_rad[0]=NAN;
    assert(TeachReplay_Validate(&trajectory,axes,&options,0)==TEACH_ERR_DATA);
    points[1].encoder_rad[0]=2;
    assert(TeachReplay_Validate(&trajectory,axes,&options,0)==TEACH_ERR_LIMIT);
    points[1].encoder_rad[0]=.1f;
    axes[0].max_vel=.01f;
    assert(TeachReplay_Validate(&trajectory,axes,&options,0)==TEACH_ERR_SPEED);
    defaults();options.speed=NAN;
    assert(TeachReplay_Validate(&trajectory,axes,&options,0)==TEACH_ERR_DATA);
    options.speed=.4f;
    q[0]=-1.1f;
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,0,0)==TEACH_ERR_LIMIT);
    q[0]=-.2f;
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,0,0)==TEACH_OK);
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,0,0)==TEACH_ERR_BUSY);
    uint8_t saw_play=0,saw_hold=0;
    for (uint32_t now=10;now<20000 && TeachReplay_Active(&r);now+=10)
    {
        float previous=r.target[0];
        TeachReplay_Update(&r,q,1,0,now);
        assert(r.error==TEACH_OK);
        assert(fabsf(r.target[0]-previous)<=.00801f);
        if (r.state==TEACH_ENTRY) assert(fabsf(r.target[0]-previous)<=.00201f);
        saw_play|=r.state==TEACH_PLAY; saw_hold|=r.state==TEACH_HOLD;
        memcpy(q,r.target,sizeof(q));
    }
    assert(r.state==TEACH_DONE && saw_play && saw_hold);
    assert(fabsf(q[0]-.2f)<.002f);
    TeachReplay_Update(&r,q,1,0,30000);assert(r.state==TEACH_DONE); /* no restart */

    memset(q,0,sizeof(q));
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,0,0)==TEACH_OK);
    TeachReplay_Update(&r,q,1,0,121);assert(r.error==TEACH_ERR_TIMING);
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,0,0)==TEACH_OK);
    TeachReplay_Update(&r,q,0,0,10);assert(r.error==TEACH_ERR_HEALTH);
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,0,0)==TEACH_OK);
    TeachReplay_Update(&r,q,1,1,10);assert(r.error==TEACH_ERR_PAYLOAD);
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,0,0)==TEACH_OK);
    q[0]=.4f;TeachReplay_Update(&r,q,1,0,10);assert(r.error==TEACH_ERR_TRACKING);
    memset(q,0,sizeof(q));
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,0,0)==TEACH_OK);
    q[0]=-1.1f;TeachReplay_Update(&r,q,1,0,10);assert(r.error==TEACH_ERR_LIMIT);
    q[0]=0;
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,0,0xFFFFFFF0U)==TEACH_OK);
    TeachReplay_Update(&r,q,1,0,4U);assert(r.error==TEACH_OK); /* HAL tick wrap */
    TeachReplay_Stop(&r,TEACH_OK);assert(r.state==TEACH_STOPPED);

    /* Large tracking tolerance lets us test bounded settle timeout. */
    for(unsigned i=0;i<6;++i)axes[i].tracking_error_rad=1;
    assert(TeachReplay_Start(&r,&trajectory,axes,&options,q,0,0)==TEACH_OK);
    for(uint32_t now=10;now<20000 && TeachReplay_Active(&r);now+=10)
        TeachReplay_Update(&r,q,1,0,now);
    assert(r.error==TEACH_ERR_TIMEOUT);
    puts("PASS teaching engine validation, entry, timed interpolation, settle/hold, stop, faults, timeout and tick wrap");
    return 0;
}
