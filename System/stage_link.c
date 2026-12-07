#include "stage_link.h"
#include "stage_math.h"
#include "stage_params.h"
#include "motor_dshot.h"

unsigned stage_format(const struct stage_request *,unsigned,const int32_t *,unsigned,char *);
static int scaled(float x,float factor)
{
    float v=x*factor;
    if (!(v>-2000000000.0f && v<2000000000.0f)) return 0;
    return (int)(v+(v<0?-.5f:.5f));
}
static int age(uint32_t now,uint32_t tick,bool valid)
{
    uint32_t elapsed=now-tick;
    return valid && elapsed<65535u ? (int)elapsed : 65535;
}
void stage_link_init(struct stage_link *l)
{
    *l=(struct stage_link){.setup={.channel={1,2,5,4,0,3}},.reason=STAGE_INACTIVE};
    l->estimator.air=&l->air;
}
void stage_disarm(struct stage_link *l,int reason)
{
    stage_end(&l->control,reason<=STAGE_LOW_THROTTLE_REQUIRED?(enum stage_result)reason:STAGE_INACTIVE);
    l->reason=reason;
    l->estimator.fusion.inject=0; /* fault injection belongs to the run */
    l->event_log|=l->control.events;
}
static float channel_unit(uint16_t us)
{
    if (us<1000u) us=1000u;
    if (us>2000u) us=2000u;
    return ((int)us-1500)*.002f;
}
void stage_radio(struct stage_link *l,const uint16_t channels[8],bool valid)
{
    float a[6]={0};
    for (unsigned i=0;i<6;i++) {
        const unsigned ch=l->setup.channel[i];
        if (ch) {
            unsigned us=channels[ch-1];
            if (us<800 || us>2200) valid=false;
            a[i]=channel_unit((uint16_t)us);
            if (l->setup.reverse & (1u<<i)) a[i]=-a[i];
        }
    }
    /* Thrust knob: its whole travel, -100..+100 = 0..KNOB_THRUST_MAX. */
    l->input.right=a[0]; l->input.forward=a[1]; l->input.throttle=(a[2]+1)*.5f;
    l->input.yaw=a[3]; l->input.lift=a[5]; l->input.rc_ok=valid;
    /* Height knob on its own channel (parameter 56). */
    const unsigned knob=(unsigned)stage_param(PARAM_HEIGHT_KNOB_CH);
    float h=0.f;
    if(knob>=1u && knob<=8u) {
        const unsigned us=channels[knob-1u];
        if(us<800 || us>2200) l->input.rc_ok=false;
        h=(channel_unit((uint16_t)us)+1.f)*.5f;
        if(stage_param(PARAM_HEIGHT_KNOB_REVERSE)) h=1.f-h;
    }
    l->input.height_knob=h;
    /* Mode switch (parameter 58): the usual three-position bands. */
    const unsigned sw=(unsigned)stage_param(PARAM_MODE_SWITCH_CH);
    l->has_switch=sw>=1u && sw<=8u;
    if(l->has_switch) {
        unsigned us=channels[sw-1u];
        if(us<800 || us>2200) l->input.rc_ok=false;
        else {
            if(stage_param(PARAM_MODE_SWITCH_REVERSE)) us=3000u-us;
            l->level=us<1300u ? 0u : us>1700u ? 2u : 1u;
        }
    } else l->level=2u;
    l->arm_high=valid && l->setup.channel[4] && a[4]>.5f;
    l->takeover_high=valid && l->setup.takeover && channels[l->setup.takeover-1]>1750u;
}
void stage_radio_frame(struct stage_link *l,const uint16_t channels[8],bool valid,
                       bool receiver_failsafe,uint32_t frame_ms,uint32_t now)
{
    /* Receiver loss is declared after RC_LOSS_MS without a valid frame; the
     * last valid command is held across brief 2.4 GHz link dropouts while the
     * receiver's own failsafe flag and SWD cut act immediately. */
    l->radio_held=!valid && !receiver_failsafe && l->input.rc_ok &&
                  l->seen_rc && now-l->rc_ms<=(uint32_t)stage_param(PARAM_RC_LOSS_MS);
    if(l->radio_held) return;
    stage_radio(l,channels,valid);
    if(l->input.rc_ok) { l->seen_rc=true; l->rc_ms=frame_ms; }
}
static struct stage_input selected_input(const struct stage_link *l, bool preview, int mode)
{
    struct stage_input s=l->input;
    if(l->standalone && !stage_param(PARAM_LIFTOFF_HEIGHT_KNOB)) s.height_knob=0.f;
    if(preview && !s.rc_ok) {
        /* Neutral shadow sticks are local to the zero-output controller.
         * GET reports native receiver validity, and TRACE flags substitution. */
        s.rc_ok=true; s.right=s.forward=s.yaw=s.lift=0; s.height_knob=0;
        s.throttle=mode==STAGE_MANUAL?0:.5f;
    }
    return s;
}
/* v3.5 Step 8 Lift off: map SWA level (0 down, 1 middle, 2 up) via parameters
 * 248..250 (0=MOVE, 1=YAW, 2=HOLD, 3=HEIGHT, 4=LAND, 5=MANUAL stepped). */
enum stage_mode stage_liftoff_swa_mode(uint8_t level)
{
    const int32_t code = level >= 2u ? stage_param(PARAM_LIFTOFF_SWA_UP) :
                         level == 1u ? stage_param(PARAM_LIFTOFF_SWA_MID) :
                                       stage_param(PARAM_LIFTOFF_SWA_DOWN);
    switch(code) {
    case 0: return STAGE_MOVE;
    case 1: return STAGE_YAW;
    case 2: return STAGE_HOLD;
    case 3: return STAGE_HEIGHT;
    case 4: return STAGE_LAND;
    case 5: return STAGE_MANUAL;
    default: return STAGE_HEIGHT;
    }
}
/* SWA lowers the authority handed to the craft in steps 5-7; it means nothing
 * in the hop (step 4). Up = the selected step; each notch down one level less:
 *   step 5 HEIGHT: up height hold, middle descent to the ground, down stepped thrust
 *   step 6 YAW:    up hold + yaw, middle hold (heading locked), down height hold
 *   step 7 MOVE:   up translation, middle hold + yaw, down height hold
 * (the legacy takeover switch counts as down). Sensor faults lower it further
 * by themselves (stage_control) and never above what SWA allows. */
static unsigned swa_level(const struct stage_link *l) { return l->takeover_high ? 0u : l->level; }
enum stage_mode stage_wanted(const struct stage_link *l)
{
    const unsigned level=swa_level(l);
    if(l->standalone) return stage_liftoff_swa_mode((uint8_t)level);
    switch(l->target) {
    case STAGE_HEIGHT: return level ? STAGE_HEIGHT : STAGE_MANUAL;
    case STAGE_HOLD: return level ? STAGE_HOLD : STAGE_HEIGHT;
    case STAGE_YAW: return level==2u ? STAGE_YAW : level ? STAGE_HOLD : STAGE_HEIGHT;
    case STAGE_MOVE: case STAGE_BRAKE: return level==2u ? STAGE_MOVE : level ? STAGE_YAW : STAGE_HEIGHT;
    default: return l->target; /* the hop and the landing ignore SWA */
    }
}
static enum stage_result arbitrate(struct stage_link *l,const struct stage_input *in)
{
    struct stage_controller *c=&l->control;
    c->target=l->target; /* the step decides the degrade rules (stage_control) */
    if(!c->active || c->rc_loss) return STAGE_OK;
    if(!l->standalone && (l->target==STAGE_MANUAL || l->target==STAGE_LAND)) return STAGE_OK;
    const unsigned level=swa_level(l);
    enum stage_mode want=stage_wanted(l);
    /* Flow divergence holds height until SWA switches to a non-flow level. */
    if(c->flow_diverged && (l->standalone ? (want<=STAGE_HEIGHT || want==STAGE_LAND) : !level)) {
        c->flow_diverged=false; c->diverge_cause=0;
    }
    const bool want_land=l->standalone && want==STAGE_LAND;
    /* Resting below the top position stays parked in steps 5-7; in Lift off
     * any configured flight position (not LAND/MANUAL) may take off. */
    const bool parked=c->on_ground && (l->standalone ? (want_land || want==STAGE_MANUAL) : level!=2u);
    const bool was_descending=c->descend;
    c->descend=parked || want_land || (!l->standalone && l->target==STAGE_HEIGHT && level==1u);
    if(was_descending && !c->descend && !c->on_ground && in->height_ok) {
        /* SWA back up from descent in the air: hold where it is now, not
         * the ground the descent was heading for; the knob acts once turned. */
        c->height_ref=in->height; c->height_hold=true;
        c->knob_caught=false; c->knob_prev=stage_knob_height(c,in->height_knob);
    }
    if(want_land) {
        /* Auto-land in Lift off: hold XY in place if already in a valid flow
         * mode and not diverged, else descend in pure height hold. */
        want=(!c->on_ground && c->mode>=STAGE_MOVE && c->mode!=STAGE_LAND && in->xy_ok && !c->flow_diverged)
             ? STAGE_HOLD : STAGE_HEIGHT;
    }
    if(l->standalone && want!=STAGE_MANUAL) { l->target=want; c->target=want; }
    if(parked && want==STAGE_MANUAL) want=STAGE_HEIGHT;
    if(want==STAGE_MANUAL)
        return c->mode==STAGE_MANUAL && c->pilot_manual ? STAGE_OK : stage_switch(c,STAGE_MANUAL,in);
    if(c->mode==STAGE_MANUAL && c->pilot_manual) {
        /* Back up from the pilot's stepped thrust. Without height it stays
         * stepped as a sensor fallback and returns once the range is good. */
        enum stage_result r=stage_switch(c,want,in);
        if(r==STAGE_BAD_FLOW && want>STAGE_HEIGHT && (r=stage_switch(c,STAGE_HEIGHT,in))==STAGE_OK && !c->flow_diverged) c->resume_mode=want;
        if(r==STAGE_BAD_HEIGHT) { c->pilot_manual=false; c->resume_mode=want; r=STAGE_OK; }
        return r;
    }
    if(c->resume_mode) {
        /* In a sensor fallback: it returns to what SWA allows now.
         * Never keep resume_mode armed while flow_diverged is latched. */
        if(c->flow_diverged && want>STAGE_HEIGHT) { c->resume_mode=(enum stage_mode)0; return STAGE_OK; }
        if(want>c->mode) { c->resume_mode=want; return STAGE_OK; }
        c->resume_mode=(enum stage_mode)0;
        return want==c->mode ? STAGE_OK : stage_switch(c,want,in);
    }
    if(c->mode==want) return STAGE_OK;
    enum stage_result r=stage_switch(c,want,in);
    if(r==STAGE_BAD_FLOW && want>STAGE_HEIGHT) {
        /* No flow yet (on the ground, low): fly the height stage and go on
         * by itself once flow has been good for RESUME_MS. When flow_diverged
         * is latched, stay in height hold without setting resume_mode so the
         * pilot is not shown a contradicting "waiting to resume" flag. */
        r=c->mode==STAGE_HEIGHT ? STAGE_OK : stage_switch(c,STAGE_HEIGHT,in);
        if(r==STAGE_OK && !c->flow_diverged) c->resume_mode=want;
    }
    return r;
}
void stage_arbitrate(struct stage_link *l,const struct stage_input *in) { (void)arbitrate(l,in); }
static unsigned state(const struct stage_link *l,int32_t *v)
{
    v[0]=l->control.active?(int)l->control.mode:0;
    v[1]=!l->control.active?0:l->control.preview?1:2;
    v[2]=l->reason;
    return 3;
}
static unsigned get(const struct stage_link *l,uint32_t now,int32_t *v)
{
    const struct stage_input *s=&l->input;
    const struct stage_output *o=&l->control.output;
    state(l,v);
    v[3]=age(now,s->imu_ms,l->seen_imu);
    for (unsigned i=0;i<3;i++) v[4+i]=scaled(s->angle[i],5729.5779513f);
    v[7]=scaled(s->height,1000); v[8]=scaled(s->vx,1000); v[9]=scaled(s->vy,1000);
    v[10]=scaled(s->climb,1000); v[11]=scaled(o->vx,1000); v[12]=scaled(o->vy,1000);
    v[13]=scaled(o->climb,1000); v[14]=scaled(o->target_rate[2],5729.5779513f);
    v[15]=(s->imu_ok?1:0)|(s->height_ok?2:0)|(s->xy_ok?4:0)|(s->rc_ok?8:0)|
        (l->mag_fresh?16:0)|(s->baro_aided?32:0)|64; /* supports WIND settings */
    return 16;
}
static unsigned trace(const struct stage_link *l,uint32_t now,int32_t *v)
{
    const struct stage_output *o=&l->control.output;
    v[0]=scaled(o->roll,5729.5779513f); v[1]=scaled(o->pitch,5729.5779513f);
    v[2]=scaled(o->yaw,5729.5779513f); v[3]=scaled(o->height,1000);
    v[4]=scaled(l->input.x,1000); v[5]=scaled(l->input.y,1000); v[6]=scaled(o->collective,1000);
    for(unsigned i=0;i<4;i++) v[7+i]=o->motors[i];
    v[11]=(o->braking?1:0)|(o->holding?2:0)|(o->heading_hold?4:0)|(o->saturated?8:0)|
        (l->control.active && l->control.preview && !l->input.rc_ok?16:0)|(l->radio_held?32:0)|
        (l->control.on_ground?64:0)|(l->control.takeoff?128:0)|(l->control.knob_caught?256:0)|
        (l->control.resume_mode?512:0)|(l->control.pilot_manual?1024:0)|
        (l->control.descend?2048:0);
    v[12]=age(now,l->estimator.range_ms,l->estimator.have_range);
    v[13]=age(now,l->estimator.flow_ms,l->estimator.have_flow);
    v[14]=age(now,l->rc_ms,l->seen_rc);
    /* v3.1: the lift stick and the height the knob selects (height stages). */
    v[15]=scaled(l->input.lift,1000);
    v[16]=scaled(stage_knob_height(&l->control,l->input.height_knob),1000);
    /* Mode switch level (0 down, 1 middle, 2 up, 3 no switch), the station's
     * stage, and the thrust the knob sets (permille). */
    v[17]=l->has_switch?l->level:3;
    v[18]=l->control.active?(int)l->target:0;
    v[19]=scaled(stage_knob_thrust(l->input.throttle),1000);
    return 20;
}
/* MAP args: roll, pitch, knob, yaw, power switch, reverse[, lift stick].
 * Lift is arg 6 (0 none, absent keeps none); its reverse flag is bit 5. */
static bool map_valid(const struct stage_request *r,unsigned takeover)
{
    unsigned used=takeover?1u<<takeover:0;
    for (unsigned i=0;i<7;i++) {
        if (i==5) continue;
        const int32_t ch=i<r->n?r->arg[i]:0;
        if (!ch && i>=4) continue;
        if (ch<1 || ch>8 || (used & (1u<<ch))) return false;
        used|=1u<<ch;
    }
    return r->arg[5]>=0 && r->arg[5]<=63;
}
/* One entry of the parameter table: id, value, default, min, max, kind.
 * False for an unknown id. */
static bool param_read(const struct stage_link *l,unsigned id,int32_t *v)
{
    const struct stage_setup *s=&l->setup;
    v[0]=(int32_t)id;
    const int index=stage_param_from_wire(id);
    if(index>=0) {
        const struct stage_param_info *p=&stage_param_info[index];
        v[1]=stage_param((enum stage_param_id)index); v[2]=p->def; v[3]=p->min; v[4]=p->max; v[5]=0;
        return true;
    }
    if(id>=STAGE_PAR_TUNE && id<STAGE_PAR_TUNE+28u) {
        const unsigned mode=STAGE_MANUAL+(id-STAGE_PAR_TUNE)/4u, index=(id-STAGE_PAR_TUNE)%4u;
        int32_t info[3],values[4];
        if(!stage_tune_info(mode,index,info)) return false;
        (void)stage_tune_read(&s->tuning,mode,values);
        v[1]=values[index]; v[2]=info[0]; v[3]=info[1]; v[4]=info[2]; v[5]=1;
        return true;
    }
    if(id==STAGE_PAR_WIND) { v[1]=s->tuning.wind_gain; v[2]=0; v[3]=0; v[4]=STAGE_WIND_GAIN_MAX; v[5]=2; return true; }
    if(id==STAGE_PAR_HOVER) { v[1]=s->hover; v[2]=0; v[3]=0; v[4]=800; v[5]=3; return true; }
    if(id==STAGE_PAR_GROUND) { v[1]=s->ground; v[2]=0; v[3]=0; v[4]=500; v[5]=3; return true; }
    return false;
}
/* 0 written, 1 unknown id or value refused. */
static int param_write(struct stage_link *l,unsigned id,int32_t value)
{
    struct stage_setup *s=&l->setup;
    const int index=stage_param_from_wire(id);
    /* The Bluetooth rate follows the HC-05 (the board records what it found):
     * a station write could only break the link. */
    if(index==PARAM_LINK_BAUD) return 1;
    if((index==PARAM_HEIGHT_KNOB_CH || index==PARAM_MODE_SWITCH_CH) && value) {
        /* The height knob and the mode switch need channels of their own. */
        for(unsigned i=0;i<6;i++) if(value==s->channel[i]) return 1;
        if(value==s->takeover) return 1;
    }
    if(index>=0) return stage_param_set((unsigned)index,value)?0:1;
    if(id>=STAGE_PAR_TUNE && id<STAGE_PAR_TUNE+28u) {
        const unsigned mode=STAGE_MANUAL+(id-STAGE_PAR_TUNE)/4u, index=(id-STAGE_PAR_TUNE)%4u;
        int32_t info[3],values[4];
        if(!stage_tune_info(mode,index,info)) return 1;
        const unsigned count=stage_tune_read(&s->tuning,mode,values);
        values[index]=value;
        return stage_tune_write(&s->tuning,mode,values,count)?0:1;
    }
    if(id==STAGE_PAR_WIND) {
        if(value<0 || value>STAGE_WIND_GAIN_MAX) return 1;
        s->tuning.wind_gain=(uint16_t)value; return 0;
    }
    if(id==STAGE_PAR_HOVER) {
        if(value!=0 && (value<50 || value>800)) return 1;
        s->hover=(uint16_t)value; return 0;
    }
    if(id==STAGE_PAR_GROUND) {
        if(value!=0 && (value<STAGE_RANGE_MIN_MM || value>500)) return 1;
        s->ground=(uint16_t)value; return 0;
    }
    return 1;
}
/* Outer-loop parameters allowed to update in flight (TUNE groups, wind gain,
 * hover thrust, climb-integral limit, thrust ceiling, correction tilt and
 * climb-target ramps). Channels, safety limits and calibrations stay locked
 * while motors are active; saved to Flash once idle. */
static bool flight_tunable(unsigned id)
{
    const int index=stage_param_from_wire(id);
    return (id>=STAGE_PAR_TUNE && id<STAGE_PAR_TUNE+28u) || id==STAGE_PAR_WIND || id==STAGE_PAR_HOVER ||
        index==PARAM_CLIMB_I_LIMIT || index==PARAM_HEIGHT_THRUST_MAX || index==PARAM_CORRECTION_TILT ||
        index==PARAM_CLIMB_ACCEL_UP || index==PARAM_CLIMB_ACCEL_DOWN || index==PARAM_HOVER_LEARN_TC;
}
/* The running controller keeps its own copy of the setup: hand it the change. */
static void apply_in_flight(struct stage_link *l,unsigned id)
{
    struct stage_controller *c=&l->control;
    if(id>=STAGE_PAR_TUNE && id<STAGE_PAR_TUNE+28u) c->cfg.tuning=l->setup.tuning;
    else if(id==STAGE_PAR_WIND) c->cfg.tuning.wind_gain=l->setup.tuning.wind_gain;
    else if(id==STAGE_PAR_HOVER) stage_adopt_hover(c,l->setup.hover*.001f);
    /* Flight parameters (g_stage_param) act on the next tick by themselves. */
}
static int configure(struct stage_link *l,const struct stage_request *r,const struct stage_context *ctx,int32_t *v,unsigned *n)
{
    struct stage_setup *s=&l->setup;
    const int32_t *a=r->arg;
    if (r->op==ST_MAP) {
        if (r->n) {
            if ((r->n!=6 && r->n!=7) || !map_valid(r,s->takeover)) return 1;
            {   /* No stick role on the height knob's or the mode switch's channel. */
                const int32_t knob=stage_param(PARAM_HEIGHT_KNOB_CH), sw=stage_param(PARAM_MODE_SWITCH_CH);
                for(unsigned i=0;i<r->n;i++) if(i!=5u && a[i] && (a[i]==knob || a[i]==sw)) return 1;
            }
            for(unsigned i=0;i<5;i++) s->channel[i]=(uint8_t)a[i];
            s->reverse=(uint8_t)a[5];
            s->channel[5]=r->n==7?(uint8_t)a[6]:0;
            l->arm_high=false; l->input.rc_ok=false;
        }
        for(unsigned i=0;i<5;i++) v[i]=s->channel[i];
        v[5]=s->reverse; v[6]=s->channel[5]; *n=7;
    } else if (r->op==ST_CFG) {
        if (r->n) {
            if(r->n!=2 || (a[0]!=0 && (a[0]<50 || a[0]>800)) ||
                (a[1]!=0 && (a[1]<STAGE_RANGE_MIN_MM || a[1]>500))) return 1;
            s->hover=(uint16_t)a[0]; s->ground=(uint16_t)a[1];
        }
        v[0]=s->hover; v[1]=s->ground; *n=2;
    } else if (r->op==ST_FLOW) {
        if (r->n) {
            if (r->n!=4 || a[0]<0 || a[0]>1000000 || a[1]<0 || a[1]>7 ||
                a[2]<0 || a[2]>1 || a[3]<0 || a[3]>3 || (a[2] && (!a[0] || !a[3]))) return 1;
            s->flow_micro=(uint32_t)a[0]; s->flow_axis=(uint8_t)a[1];
            s->flow_verified=a[2]!=0; s->flow_protocol=(uint8_t)a[3];
            l->estimator=(struct stage_estimator){.air=&l->air}; l->input.xy_ok=false; l->input.height_ok=false;
        }
        v[0]=(int32_t)s->flow_micro; v[1]=s->flow_axis; v[2]=s->flow_verified; v[3]=s->flow_protocol; *n=4;
    } else if(r->op==ST_TAKE) {
        if (r->n) {
            if(r->n!=1 || a[0]<0 || a[0]>8) return 1;
            for(unsigned i=0;i<6;i++) if(a[0] && a[0]==s->channel[i]) return 1;
            if(a[0] && (a[0]==stage_param(PARAM_HEIGHT_KNOB_CH) || a[0]==stage_param(PARAM_MODE_SWITCH_CH))) return 1;
            s->takeover=(uint8_t)a[0];
        }
        v[0]=s->takeover; *n=1;
    } else if(r->op==ST_WIND) {
        if(r->n) {
            if(r->n!=1 || a[0]<0 || a[0]>STAGE_WIND_GAIN_MAX) return 1;
            s->tuning.wind_gain=(uint16_t)a[0];
        }
        v[0]=s->tuning.wind_gain; *n=1;
    } else if(r->op==ST_OFFSET) {
        if(r->n) {
            if(r->n!=3) return 1;
            for(unsigned i=0;i<3;i++) if(a[i]<-1000 || a[i]>1000) return 1;
            for(unsigned i=0;i<3;i++) s->offset_mm[i]=(int16_t)a[i];
            l->estimator=(struct stage_estimator){.air=&l->air}; l->input.xy_ok=false; l->input.height_ok=false;
        }
        for(unsigned i=0;i<3;i++) v[i]=s->offset_mm[i];
        *n=3;
    } else {
        if(r->n) {
            if (r->n==1 && a[0]==2) {
                for (unsigned i=0;i<3;i++) {
                    v[2*i]=stage_gain_limits[i][0]; v[2*i+1]=stage_gain_limits[i][1];
                    v[6+3*i]=scaled(ctx->rate[i].kp,1000);
                    v[7+3*i]=scaled(ctx->rate[i].ki,1000);
                    v[8+3*i]=scaled(ctx->rate[i].kd,1000);
                }
                v[15]=(int32_t)stage_rate_gain_errors(ctx->rate);
                *n=16;
                return 0;
            }
            if(r->n!=1 || a[0]<0 || a[0]>1) return 1;
            if(a[0] && stage_rate_gain_errors(ctx->rate)) {
                s->gains_verified=false;
                return 1;
            }
            s->gains_verified=a[0]!=0;
        }
        v[0]=s->gains_verified; *n=1;
    }
    return 0;
}
/* TRIM: no argument reads; two arguments write roll/pitch in 0.01 degree; a
 * single 1 captures the current attitude as level. Capture needs a fresh IMU,
 * a still frame (all rates below 3 deg/s) and an offset inside +-10 degrees. */
static unsigned trim(struct stage_link *l,const struct stage_request *r,const struct stage_context *ctx,int *failure)
{
    int16_t *t=l->setup.trim_cdeg;
    if(!r->n) return 0;
    if(l->control.active || ctx->busy || ctx->motor_output) return 3;
    if(r->n==2) {
        for(unsigned i=0;i<2;i++) if(r->arg[i]<-STAGE_TRIM_MAX_CDEG || r->arg[i]>STAGE_TRIM_MAX_CDEG) return 1;
        t[0]=(int16_t)r->arg[0]; t[1]=(int16_t)r->arg[1];
        return 0;
    }
    if(r->n!=1 || r->arg[0]!=1) return 1;
    const struct stage_input *in=&l->input;
    *failure=STAGE_BAD_IMU;
    if(!in->imu_ok || !l->seen_imu) return 2;
    for(unsigned i=0;i<3;i++) if(in->rate[i]<-.05236f || in->rate[i]>.05236f) return 2;
    int32_t raw[2];
    for(unsigned i=0;i<2;i++) {
        raw[i]=scaled(in->angle[i],5729.5779513f)+t[i];
        if(raw[i]<-STAGE_TRIM_MAX_CDEG || raw[i]>STAGE_TRIM_MAX_CDEG) { *failure=STAGE_BAD_CONFIG; return 2; }
    }
    t[0]=(int16_t)raw[0]; t[1]=(int16_t)raw[1];
    return 0;
}
/* Estimation and step-test commands (FUSE, STEPT, FINJ). Returns the
 * status; *n values in v, or v[0] the failure code with status 2. */
static unsigned fusion_command(struct stage_link *l,const struct stage_request *r,uint32_t now,
                               int32_t *v,unsigned *n,int *failure)
{
    struct stage_controller *c=&l->control;
    struct stage_estimator *e=&l->estimator;
    const struct stage_fusion *f=&e->fusion;
    if(r->op==ST_FUSE) {
        if(r->n) return 1;
        const struct stage_steptest *t=&c->steptest;
        v[0]=scaled(f->h,1000); v[1]=scaled(f->v,1000); v[2]=scaled(f->accel_bias,1000);
        v[3]=scaled(f->baro_offset,1000); v[4]=scaled(f->range_innov,1000); v[5]=scaled(f->baro_innov,1000);
        v[6]=f->source; v[7]=f->health; v[8]=scaled(f->mag_heading,5729.5779513f); v[9]=f->mag_ok;
        for(unsigned i=0;i<3;i++) v[10+i]=scaled(f->vib[i],100);
        v[13]=f->clip; v[14]=t->kind; v[15]=t->phase; v[16]=t->abort_reason;
        /* Learned hover thrust from the active or previous run. */
        v[17]=scaled(c->hover_initial>0.f ? stage_hover_learned(c) : l->setup.hover*.001f,1000);
        v[18]=c->active?(int)c->mode:0; v[19]=c->degrade; v[20]=f->inject;
        v[21]=l->event_log|c->events;
        v[22]=l->ground_measured; v[23]=l->prearm_warn;
        v[24]=(int32_t)((uint32_t)l->liftoff.state | ((uint32_t)l->liftoff.craft_block<<4) |
                        ((uint32_t)l->liftoff.swd_block<<8));
        l->event_log=0;
        *n=STAGE_FUSE_VALUES;
        return 0;
    }
    if(r->op==ST_FINJ) {
        if(r->n>1) return 1;
        if(r->n) {
            if(r->arg[0]<0 || r->arg[0]>STAGE_INJECT_MASK) return 1;
            if(r->arg[0] && stage_param(PARAM_LIFTOFF_MODE)!=0) return 3;
            if(!c->active) { *failure=STAGE_INACTIVE; return 2; }
            e->fusion.inject=(uint8_t)r->arg[0];
            e->inject_until=now+STAGE_INJECT_MS;
        }
        const int32_t left=(int32_t)(e->inject_until-now);
        v[0]=f->inject; v[1]=f->inject && left>0 ? left : 0; *n=2;
        return 0;
    }
    /* STEPT */
    struct stage_steptest *t=&c->steptest;
    /* Read: kind, phase, abort reason (12 while paused), segment time ms,
     * start quality (STAGE_STQ_*). */
    if(!r->n) { v[0]=t->kind; v[1]=t->phase; v[2]=t->abort_reason; v[3]=scaled(t->t,1000); v[4]=t->quality; *n=5; return 0; }
    if(r->n>2 || r->arg[0]<0 || r->arg[0]>4) return 1;
    if(!r->arg[0]) {
        stage_steptest_abort(c,STAGE_ST_STATION);
        v[0]=t->kind; v[1]=t->phase; v[2]=t->abort_reason; *n=3;
        return 0;
    }
    if(stage_param(PARAM_LIFTOFF_MODE)!=0) return 3;
    const int32_t amplitude=r->n==2 ? r->arg[1] : 0;
    int code=STAGE_ST_OK;
    if(!c->active) code=STAGE_ST_INACTIVE;
    else if(l->target==STAGE_MANUAL || l->target==STAGE_LAND) code=STAGE_ST_LEVEL;
    else if(l->takeover_high || (l->has_switch && l->level!=2u)) code=STAGE_ST_SWITCH;
    else {
        const struct stage_input in=selected_input(l,c->preview,c->mode);
        code=stage_steptest_start(c,(unsigned)r->arg[0],.001f*(float)amplitude,&in);
    }
    if(code!=STAGE_ST_OK) { *failure=code; return 2; }
    v[0]=t->kind; v[1]=t->phase; v[2]=scaled(t->amplitude,1000); *n=3;
    return 0;
}
/* Air calibration of the flow (CAL,4..7, stage_link.h). The result is only
 * reported: the station shows it and keeps it in its archive; writing FLOW is
 * the pilot's separate step. */
static unsigned air_command(struct stage_link *l,unsigned sub,uint32_t now,int32_t *v,unsigned *n,int *failure)
{
    struct stage_flow_air *a=&l->air;
    const struct stage_controller *c=&l->control;
    if(sub==STAGE_CAL_AIR_START) {
        if(!c->active || c->preview || l->target!=STAGE_HEIGHT) { *failure=STAGE_BAD_MODE; return 2; }
        stage_cal_air_start(a,now);
        /* Configurable rocking rate threshold for in-flight flow calibration. */
        a->rate_min=.001f*(float)stage_param(PARAM_FLOW_CAL_AIR_RATE);
    } else if(sub==STAGE_CAL_AIR_FINISH) (void)stage_cal_air_finish(a);
    else if(sub==STAGE_CAL_AIR_CLEAR) *a=(struct stage_flow_air){0};
    else stage_cal_air_drain(a);
    struct stage_cal_air_fit fit;
    const bool have=stage_cal_air_result(a,&fit);
    v[0]=a->state; v[1]=a->reason; v[2]=(int32_t)a->elapsed_ms;
    v[3]=(int32_t)a->active_a; v[4]=(int32_t)a->active_b; v[5]=(int32_t)a->quiet; v[6]=(int32_t)a->skipped;
    const int32_t values[11]={fit.map,fit.scale_micro,fit.fit_permille,fit.delay_ms,fit.right_permille,
                              fit.fitness_a,fit.fitness_b,fit.se_permille,fit.split_permille,fit.split_right_permille,fit.trans_permille};
    for(unsigned i=0;i<11u;i++) v[7+i]=have?values[i]:-1;
    *n=STAGE_CAL_AIR_VALUES;
    return 0;
}
/* Pre-arm checks: accelerometer calibration, gyro bias readiness, and I2C
 * sensor bus error rate over the last second. */
static uint16_t prearm(const struct stage_link *l,const struct stage_context *ctx,uint32_t now)
{
    uint16_t found=0;
    if(ctx->accel_calibrated<0) found|=STAGE_PREARM_ACCEL;
    if(ctx->gyro_bias_ok<0) found|=STAGE_PREARM_GYRO;
    if(ctx->have_i2c) {
        for(unsigned k=0;k<l->i2c_count;k++) {
            const unsigned i=(l->i2c_head+15u-k)%16u;
            const uint32_t age=now-l->i2c_seen[i].ms;
            if(age<1000u) continue;
            if(age<=2000u && ctx->i2c_errors!=l->i2c_seen[i].errors) found|=STAGE_PREARM_I2C;
            break;
        }
    }
    return found;
}
/* Calibration and recorder commands, answered by the motor task (ctx->infra). */
static unsigned infra(struct stage_link *l,const struct stage_request *r,const struct stage_context *ctx,
                      int32_t *v,unsigned *n,int *failure)
{
    if(!ctx->infra) return 1;
    const bool locked=l->control.active || ctx->busy || ctx->motor_output || l->test_motor || l->cal.state==CAL_RUNNING;
    return ctx->infra(r,locked,v,n,failure);
}
uint16_t stage_take_events(struct stage_link *l)
{
    const uint16_t events=l->control.events;
    l->control.events=0;
    return events;
}
static enum stage_result start_run(struct stage_link *l,const struct stage_context *ctx,
                                   enum stage_mode mode,bool preview,bool standalone,uint32_t now);
static bool same(const struct stage_request *a,const struct stage_request *b)
{
    if(a->op!=b->op || a->n!=b->n) return false;
    for(unsigned i=0;i<a->n;i++) if(a->arg[i]!=b->arg[i]) return false;
    return true;
}

unsigned stage_reply(struct stage_link *l,const struct stage_request *r,const struct stage_context *ctx,
                     uint32_t now,char *reply,bool *stop_all)
{
    int32_t v[STAGE_FUSE_VALUES]={0};
    unsigned n=0,status=0;
    int failure=STAGE_BAD_CONFIG;
    *stop_all=false;
    /* STOP remains effective across sequence changes and even without CAP. */
    if(r->op==ST_STOP && !r->n) {
        *stop_all=stage_stop(l);
        if(l->cal.state==1) l->cal=(struct stage_flow_cal){0};
        l->test_motor=0;
        n=state(l,v);
        /* Invalidate the previous ACK. An out-of-order STOP can always cut
         * output but cannot rewind the sequence window for an old START. */
        const unsigned length=stage_format(r,0,v,n,reply);
        if (l->session && (uint16_t)(r->seq-l->last.seq)<32768u) {
            l->last=*r;
            for(unsigned i=0;i<length;i++) l->cached[i]=reply[i];
            l->cached_size=(uint16_t)length;
        }
        return length;
    }
    const bool negotiate=r->op==ST_CAP && !r->n &&
        (!l->session || now-l->keepalive_ms>STAGE_CLIENT_TIMEOUT);
    if(!negotiate && l->session && r->seq==l->last.seq) {
        if(!same(r,&l->last)) return stage_format(r,5,v,0,reply);
        for(unsigned i=0;i<l->cached_size;i++) reply[i]=l->cached[i];
        return l->cached_size;
    }
    if(!negotiate && (!l->session || (uint16_t)(r->seq-l->last.seq)>=32768u))
        return stage_format(r,4,v,0,reply);
    if(ctx->have_i2c) {
        /* The bus error count with its time, at most every 100 ms (start check I2C). */
        const unsigned newest=(l->i2c_head+15u)%16u;
        if(!l->i2c_count || now-l->i2c_seen[newest].ms>=100u) {
            l->i2c_seen[l->i2c_head].ms=now; l->i2c_seen[l->i2c_head].errors=ctx->i2c_errors;
            l->i2c_head=(uint8_t)((l->i2c_head+1u)%16u);
            if(l->i2c_count<16u) ++l->i2c_count;
        }
    }
    if(ctx->busy && r->op!=ST_CAP) {
        /* Bench heartbeat and dense PID record transfer keep the serial line. */
        status=3;
    } else if(r->op==ST_CAP && !r->n) {
        /* Discovery alone never refreshes a powered owner's control lease. */
        if(!l->control.active) l->keepalive_ms=now;
        v[0]=26; v[1]=STAGE_CAPS; n=2;
    }
    else if((r->op==ST_GET || r->op==ST_TRACE || r->op==ST_PING) && !r->n) {
        l->keepalive_ms=now;
        n=r->op==ST_GET?get(l,now,v):r->op==ST_TRACE?trace(l,now,v):state(l,v);
    } else if(r->op==ST_CAL && r->n==1 && r->arg[0]>=STAGE_CAL_AIR_START && r->arg[0]<=STAGE_CAL_AIR_CLEAR) {
        status=air_command(l,(unsigned)r->arg[0],now,v,&n,&failure);
    } else if(r->op==ST_CAL && r->n==1 && r->arg[0]==STAGE_CAL_ROT_DETAIL) {
        /* v3.3: the two-height rotation's joint fit and coverage (stage_flow_cal.h). */
        struct stage_cal_rotation_detail d;
        const bool fit=stage_cal_rotation_detail(&l->cal,&d);
        v[0]=l->cal.state; v[1]=l->cal.reason; v[2]=l->cal.rotation; v[3]=fit;
        v[4]=d.map; v[5]=d.scale_micro; v[6]=d.right_permille; v[7]=d.delay_ms; v[8]=d.fit_permille; v[9]=d.se_permille;
        v[10]=d.lever_mm[0]; v[11]=d.lever_mm[1]; v[12]=d.yaw_cdeg; v[13]=d.separated;
        for(unsigned i=0;i<4u;i++) v[14+i]=d.cell_deg[i];
        for(unsigned i=0;i<5u;i++) v[18+i]=d.skip[i];
        n=STAGE_CAL_ROT_DETAIL_VALUES;
    } else if(r->op==ST_CAL) {
        /* CAL,1,p translation leg; CAL,3,p rotation calibration (tilt in place). */
        if(r->n==2 && (r->arg[0]==1 || r->arg[0]==3) && r->arg[1]>=1 && r->arg[1]<=3) {
            if(l->control.active || l->cal.state==CAL_RUNNING || ctx->motor_output) status=3;
            else {
                if(r->arg[0]==3) {
                    stage_cal_start_rotation(&l->cal,(unsigned)r->arg[1],now);
                    l->cal.rate_min=.001f*(float)stage_param(PARAM_FLOW_CAL_ROT_RATE);
                    l->cal.yaw_max=.001f*(float)stage_param(PARAM_FLOW_CAL_YAW_MAX);
                    l->cal.climb_max=.001f*(float)stage_param(PARAM_FLOW_CAL_CLIMB_MAX);
                    l->cal.win_frames=(uint8_t)stage_param(PARAM_FLOW_CAL_WINDOW);
                    l->cal.low_max_m=.001f*(float)stage_param(PARAM_FLOW_CAL_LOW_MM);
                    l->cal.high_min_m=.001f*(float)stage_param(PARAM_FLOW_CAL_HIGH_MM);
                    l->cal.tilt_max=.001f*(float)stage_param(PARAM_FLOW_CAL_TILT_MAX);
                    l->cal.spin_max=.001f*(float)stage_param(PARAM_FLOW_CAL_SPIN_MAX);
                    l->cal.range_max_m=.001f*(float)stage_param(PARAM_FLOW_MAX_HEIGHT);
                    l->cal.timeout_ms=60000u*(uint32_t)stage_param(PARAM_FLOW_CAL_TIMEOUT_MIN);
                } else stage_cal_start(&l->cal,(unsigned)r->arg[1],now);
                if(!l->input.imu_ok) stage_cal_abort(&l->cal,CAL_IMU);
            }
        } else if(r->n==1 && r->arg[0]==2) {
            if(l->cal.state==1) stage_cal_finish(&l->cal);
            else if(l->cal.state==0) status=2;
        } else if(r->n==1 && r->arg[0]==0) l->cal=(struct stage_flow_cal){0};
        else if(r->n) status=1;
        if(!status) {
            v[0]=l->cal.state; v[1]=l->cal.reason; v[2]=l->cal.protocol;
            v[3]=(int32_t)l->cal.pairs; v[4]=(int32_t)l->cal.elapsed_ms;
            /* Core bounds each integral to ±2e6, so milli-units fit int32. */
            for(unsigned i=0;i<2;i++) {
                const float value=1000.f*l->cal.raw[i];
                v[5+i]=(int32_t)(value+(value<0?-.5f:.5f));
            }
            n=7;
            /* Rotation calibration: map, forward scale x1e6, fit permille,
             * degrees tilted about pitch and roll, exposure delay ms, right scale
             * relative to forward permille, windows skipped (0 until data). While
             * running, a non-zero reason says why windows are being skipped. */
            if(l->cal.rotation) {
                struct stage_cal_rotation_fit fit={0};
                (void)stage_cal_rotation_result(&l->cal,&fit);
                v[7]=fit.map; v[8]=fit.scale_micro; v[9]=fit.fit_permille;
                v[10]=(int32_t)(l->cal.travel_a*57.29578f); v[11]=(int32_t)(l->cal.travel_b*57.29578f);
                v[12]=fit.delay_ms; v[13]=fit.right_permille; v[14]=(int32_t)l->cal.skipped;
                n=15;
            }
        }
    } else if(r->op==ST_YRATE && !r->n) {
        const struct stage_controller *c=&l->control;
        const bool sampled=c->active && c->output.yaw_rate_valid;
        state(l,v);
        v[3]=age(now,c->last_ms,sampled);
        v[2]=sampled && l->input.imu_ok && v[3]<=PID_POWER_IMU_MAX_AGE_MS;
        if(v[2]) {
            v[4]=scaled(c->output.measured_yaw_rate,5729.5779513f);
            v[5]=scaled(c->output.target_rate[2],5729.5779513f);
        }
        v[6]=sampled?(int32_t)c->last_ms:0;
        n=7;
    } else if(r->op==ST_ANCHOR && !r->n) {
        const struct stage_controller *c=&l->control;
        v[0]=c->active?(int)c->mode:0;
        v[1]=c->active && c->mode>=STAGE_MOVE && c->holding && !c->rc_loss &&
             l->input.imu_ok && l->input.height_ok && l->input.xy_ok && !l->input.xy_recovering &&
             age(now,l->input.imu_ms,l->seen_imu)<=PID_POWER_IMU_MAX_AGE_MS &&
             age(now,l->estimator.flow_ms,l->estimator.have_flow)<=STAGE_FLOW_MAX_AGE_MS;
        if(v[1]) {
            v[2]=scaled(c->x_ref,1000);
            v[3]=scaled(c->y_ref,1000);
        }
        n=4;
    } else if(r->op==ST_MOTOR) {
        if(!r->n) { v[0]=l->test_motor; n=1; }
        else if(r->n!=2 || r->arg[0]<1 || r->arg[0]>4 || r->arg[1]<STAGE_MOTOR_MIN_MS || r->arg[1]>STAGE_MOTOR_MAX_MS) status=1;
        else if(l->control.active || l->cal.state==CAL_RUNNING || ctx->busy || (ctx->motor_output && !l->test_motor)) status=3;
        else if(!ctx->power_ok) { status=2; failure=STAGE_POWER_FAULT; }
        else if(ctx->kill_active) { status=2; failure=STAGE_ARM_LOW; }
        else {
            l->test_motor=(uint8_t)r->arg[0]; l->test_until=now+(uint32_t)r->arg[1];
            v[0]=r->arg[0]; v[1]=r->arg[1]; n=2;
        }
    } else if(r->op==ST_PERI && !r->n) {
        if(!ctx->peripheral) status=1;
        else { for(unsigned i=0;i<STAGE_PERI_VALUES;i++) v[i]=ctx->peripheral[i]; n=STAGE_PERI_VALUES; }
    } else if(r->op==ST_FREC || r->op==ST_ACAL || r->op==ST_MCAL) {
        status=infra(l,r,ctx,v,&n,&failure);
    } else if(r->op==ST_STORE && !r->n) {
        v[0]=l->store.source; v[1]=l->store.pending; v[2]=l->store.result;
        v[3]=(int32_t)l->store.sequence; n=4;
    } else if(r->op==ST_TRIM) {
        status=(unsigned)trim(l,r,ctx,&failure);
        if(!status) { v[0]=l->setup.trim_cdeg[0]; v[1]=l->setup.trim_cdeg[1]; n=2; }
    } else if(r->op==ST_PERF && !r->n) {
        const struct stage_perf *p=&l->perf;
        v[0]=(int32_t)p->span_ms;
        v[1]=(int32_t)p->sampling.calls; v[2]=(int32_t)p->sampling.fresh;
        v[3]=(int32_t)p->sampling.cycles; v[4]=(int32_t)p->sampling.peak;
        v[5]=(int32_t)p->control.calls; v[6]=(int32_t)p->control.fresh;
        v[7]=(int32_t)p->control.cycles; v[8]=(int32_t)p->control.peak;
        n=9;
    } else if(r->op==ST_TUNE && r->n>=1) {
        const unsigned mode=(unsigned)r->arg[0];
        if(mode<3 || mode>9) status=1;
        else if(r->n>1 && l->control.active) status=3;
        else if(r->n>1 && !stage_tune_write(&l->setup.tuning,mode,&r->arg[1],r->n-1u)) status=1;
        else { v[0]=(int32_t)mode; n=1u+stage_tune_read(&l->setup.tuning,mode,&v[1]); }
    } else if ((r->op>=ST_MAP && r->op<=ST_GAINS) || r->op==ST_OFFSET || r->op==ST_WIND) {
        if(r->n && (l->control.active || ctx->busy)) status=3;
        else status=(unsigned)configure(l,r,ctx,v,&n);
    } else if(r->op==ST_PAR && (r->n==1 || r->n==2) && r->arg[0]>=0) {
        const unsigned id=(unsigned)r->arg[0];
        const bool live=l->control.active && !l->control.preview;
        if(r->n==2 && ((live && !flight_tunable(id)) || ctx->busy)) status=3;
        else if(r->n==2 && live && id==STAGE_PAR_HOVER && r->arg[1]==0) status=1; /* not cleared mid-flight */
        else if(r->n==2 && param_write(l,id,r->arg[1])) status=1;
        else if(!param_read(l,id,v)) status=1;
        else {
            n=6;
            if(r->n==2 && live) apply_in_flight(l,id);
        }
    } else if(r->op==ST_PARS && r->n==1 && r->arg[0]>=0) {
        const unsigned start=(unsigned)r->arg[0];
        v[0]=(int32_t)start; v[1]=STAGE_PARAM_COUNT; n=2;
        for(unsigned id=start;id<STAGE_PARAM_COUNT && n<2u+STAGE_PARS_BATCH;id++)
            v[n++]=stage_param((enum stage_param_id)id);
    } else if(r->op==ST_START && r->n==2 && r->arg[0]>=3 && r->arg[0]<=9 &&
              (r->arg[1]==0 || r->arg[1]==1)) {
        const bool preview=r->arg[1]!=0;
        if(l->control.active || ctx->busy || l->cal.state==1 || l->test_motor || stage_param(PARAM_LIFTOFF_MODE)!=0) status=3;
        else if(!preview && !l->input.rc_ok) { status=2; failure=STAGE_BAD_RC; }
        /* The platform's own refusals, named (an unconfirmed abnormal reset,
         * a clock fault): before the generic power fault they are part of. */
        else if(!preview && ctx->start_block) { status=2; failure=ctx->start_block; }
        else if(!preview && !ctx->power_ok) { status=2; failure=STAGE_POWER_FAULT; }
        /* Take-off voltage (ArduPilot BATT_ARM_VOLT; Mission Planner's 3S
         * LiPo value 11.0 V = 3.67 V per cell): a pack that is not charged
         * enough is refused at the start, not found out by the landing
         * threshold in the air. Previews are never refused. */
        else if(!preview && stage_param(PARAM_BATTERY_ARM_CELL) &&
                !(l->input.cell_v*1000.f>=(float)stage_param(PARAM_BATTERY_ARM_CELL))) {
            status=2; failure=STAGE_BATTERY_LOW;
            v[1]=l->input.cell_v>0.f ? scaled(l->input.cell_v,1000) : 0; n=2;
        }
        else if(!preview && (ctx->kill_active || !l->arm_high)) { status=2; failure=STAGE_ARM_LOW; }
        else if(!preview && r->arg[0]!=STAGE_MANUAL && !l->setup.channel[5]) { status=2; failure=STAGE_BAD_CONFIG; }
        /* Steps 5-7 need the height references even when SWA later hands
         * them stepped thrust in the air. */
        else if(!preview && r->arg[0]!=STAGE_MANUAL && (l->setup.hover<50u || l->setup.hover>800u ||
                l->setup.ground<STAGE_RANGE_MIN_MM || l->setup.ground>500u)) { status=2; failure=STAGE_BAD_CONFIG; }
        /* Steps 6-7 need a verified optical-flow calibration before lifting off. */
        else if(!preview && r->arg[0]>=STAGE_MOVE && r->arg[0]!=STAGE_LAND &&
                !l->setup.flow_verified && !l->input.xy_ok) { status=2; failure=STAGE_BAD_CONFIG; }
        /* Steps 5-7 take off with SWA at the top, like SWD. */
        else if(!preview && l->has_switch && l->level!=2u && r->arg[0]!=STAGE_MANUAL && r->arg[0]!=STAGE_LAND) { status=2; failure=STAGE_SWITCH_UP; }
        /* Every live step (4-7) is recorded: its planned space must hold no
         * unexported record. Previews and the bench are never refused. */
        else if(!preview && ctx->record_block) {
            status=2; failure=STAGE_RECORD_UNEXPORTED;
            v[1]=ctx->record_block[0]; v[2]=ctx->record_block[1]; n=3;
        }
        else if(!preview && (prearm(l,ctx,now)&(uint16_t)stage_param(PARAM_PREARM_ENFORCE))) {
            const uint16_t found=prearm(l,ctx,now), enforce=(uint16_t)stage_param(PARAM_PREARM_ENFORCE);
            status=2; failure=STAGE_PREARM_REFUSED;
            v[1]=found&enforce; v[2]=found&(uint16_t)~enforce; n=3;
        }
        else {
            failure=start_run(l,ctx,(enum stage_mode)r->arg[0],preview,false,now);
            if(failure!=STAGE_OK) status=2;
            else n=state(l,v);
        }
    } else if(r->op==ST_MODE && r->n==1 && r->arg[0]>=3 && r->arg[0]<=9) {
        const enum stage_mode to=(enum stage_mode)r->arg[0];
        if(!l->control.active) { status=2; failure=STAGE_INACTIVE; }
        /* Steps 5-7 may change in the air (SWA then sets the level); the hop
         * neither leaves nor is entered there: it starts and ends on the ground. */
        else if(l->target==STAGE_MANUAL || to==STAGE_MANUAL) { status=2; failure=STAGE_BAD_MODE; }
        else {
            const enum stage_mode before=l->target;
            l->target=to;
            const struct stage_input in=selected_input(l,l->control.preview,stage_wanted(l));
            failure=arbitrate(l,&in);
            if(failure!=STAGE_OK) { status=2; l->target=before; }
            else { l->reason=STAGE_OK; n=state(l,v); }
        }
    } else if(r->op>=ST_FUSE && r->op<=ST_FINJ) {
        status=fusion_command(l,r,now,v,&n,&failure);
    } else status=1;
    if(status) { v[0]=failure; if((failure!=STAGE_RECORD_UNEXPORTED && failure!=STAGE_BATTERY_LOW && failure!=STAGE_PREARM_REFUSED) || status!=2) n=1; }
    l->session=true; l->last=*r;
    unsigned length=stage_format(r,status,v,n,reply);
    for(unsigned i=0;i<length;i++) l->cached[i]=reply[i];
    l->cached_size=(uint16_t)length;
    return length;
}
bool stage_stop(struct stage_link *l)
{
    const struct stage_controller *c=&l->control;
    /* STOP cuts immediately below STOP_CUT_HEIGHT, without valid height, or
     * when the range sensor is faulted; higher with healthy range it triggers
     * automatic landing on height/flow levels. */
    const bool low=!l->input.height_ok || (l->input.health & STAGE_FH_RANGE_BAD) ||
        l->input.height < c->cfg.ground_height+.001f*(float)stage_param(PARAM_STOP_CUT_HEIGHT);
    if(c->active && !c->preview && !low && (c->knob_thrust || c->pilot_manual) && c->output.collective>.015f)
        return false;
    if(!low && stage_land(&l->control)) { l->reason=l->land_cause=STAGE_LAND_REQUEST; return false; }
    stage_disarm(l,STAGE_INACTIVE);
    return true;
}
/* Shared run starter for both station ST_START and standalone Lift off arming. */
static enum stage_result start_run(struct stage_link *l,const struct stage_context *ctx,
                                   enum stage_mode mode,bool preview,bool standalone,uint32_t now)
{
    int32_t spread=0;
    const int measured=stage_ground_measure(&l->estimator,l->input.imu_ms,&spread);
    const bool use=measured>STAGE_RANGE_MIN_MM && measured<=500 && spread<=10 &&
        (!l->setup.ground || measured<=(int)l->setup.ground+(int)stage_param(PARAM_RESTING_HEIGHT));
    struct stage_config cfg={.hover=l->setup.hover*.001f,.ground_height=(use?measured:l->setup.ground)*.001f,
                             .tuning=l->setup.tuning};
    const enum stage_mode before=l->target;
    const bool prev_standalone=l->standalone;
    l->target=mode;
    l->standalone=standalone;
    const struct stage_input in=selected_input(l,preview,mode);
    for(unsigned i=0;i<3;i++) cfg.rate[i]=ctx->rate[i];
    const enum stage_result failure=stage_begin(&l->control,mode,preview,&cfg,&in);
    if(failure!=STAGE_OK) { l->target=before; l->standalone=prev_standalone; return failure; }
    l->reason=STAGE_OK; l->land_cause=0; l->keepalive_ms=now; l->imu_good_ms=now;
    l->ground_measured=use?measured:0;
    if(!preview) stage_estimate_mag_restart(&l->estimator);
    const int32_t off=use?measured-(int32_t)l->setup.ground:0;
    if(use && l->setup.ground && (off>stage_param(PARAM_TOUCH_HEIGHT) || -off>stage_param(PARAM_TOUCH_HEIGHT)))
        l->control.events|=STAGE_EV_GROUND;
    l->prearm_warn=preview ? 0u : (uint16_t)(prearm(l,ctx,now) & ~(uint16_t)stage_param(PARAM_PREARM_ENFORCE));
    if(l->control.events&STAGE_EV_GROUND) l->prearm_warn|=STAGE_PREARM_GROUND;
    if(l->prearm_warn) l->control.events|=STAGE_EV_PREARM_WARN;
    return STAGE_OK;
}
/* v3.5 Step 8 Lift off standalone supervisor: manages boot SWD-low-first latch,
 * continuous craft pre-arm health (RGB7), human SWD/stick state (RGB8),
 * timed arming confirmation, post-land neutral re-takeoff and fault re-latch. */
uint8_t stage_liftoff_tick(struct stage_link *l,const struct stage_context *ctx,uint32_t now)
{
    struct stage_liftoff *lo=&l->liftoff;
    if(!stage_param(PARAM_LIFTOFF_MODE)) {
        *lo=(struct stage_liftoff){0};
        return 0u;
    }
    uint8_t cue=0u;
    if(ctx->have_i2c) {
        const unsigned newest=(l->i2c_head+15u)%16u;
        if(!l->i2c_count || now-l->i2c_seen[newest].ms>=100u) {
            l->i2c_seen[l->i2c_head].ms=now; l->i2c_seen[l->i2c_head].errors=ctx->i2c_errors;
            l->i2c_head=(uint8_t)((l->i2c_head+1u)%16u);
            if(l->i2c_count<16u) ++l->i2c_count;
        }
    }
    /* Detect end of a standalone run. */
    if(l->standalone && !l->control.active) {
        l->standalone=false;
        if(l->control.reason==STAGE_LANDED && l->land_cause!=STAGE_POWER_FAULT && !l->control.rc_loss &&
           l->input.rc_ok && l->arm_high && !ctx->kill_active) {
            lo->post_land_ready=true; lo->neutral_seen=false; lo->neutral_since_ms=now;
        } else if(l->reason==STAGE_ARM_LOW) {
            lo->post_land_ready=false; lo->swd_safe_seen=true;
        } else {
            lo->post_land_ready=false; lo->swd_safe_seen=false;
            if(l->control.reason==STAGE_CRASHED) lo->crashed=true;
        }
    }
    /* Observe SWD safely lowered (clears boot-high latch and crash latch). */
    if(l->input.rc_ok && !l->arm_high && !ctx->kill_active) {
        lo->swd_safe_seen=true; lo->crashed=false; lo->post_land_ready=false;
        lo->refuse_latched=false; lo->arm_since_ms=now;
    }
    const enum stage_mode want=stage_liftoff_swa_mode((uint8_t)swa_level(l));
    /* Evaluate aircraft readiness (drives top-right RGB7 independently of SWD). */
    uint8_t cblk=STAGE_LO_BLK_NONE;
    const uint16_t pa=prearm(l,ctx,now), enforce=(uint16_t)stage_param(PARAM_PREARM_ENFORCE);
    if(lo->crashed) cblk=STAGE_LO_BLK_CRASH;
    else if(ctx->busy || l->cal.state==1 || l->test_motor) cblk=STAGE_LO_BLK_BUSY;
    else if(ctx->start_block) cblk=STAGE_LO_BLK_RESET;
    else if(!ctx->power_ok) cblk=STAGE_LO_BLK_POWER;
    else if(stage_param(PARAM_BATTERY_ARM_CELL) &&
            !(l->input.cell_v*1000.f>=(float)stage_param(PARAM_BATTERY_ARM_CELL))) cblk=STAGE_LO_BLK_BATTERY;
    else if(!l->input.rc_ok) cblk=STAGE_LO_BLK_RC;
    else if(!l->input.imu_ok || (ctx->gyro_bias_ok<0 && (enforce&STAGE_PREARM_GYRO))) cblk=STAGE_LO_BLK_IMU;
    else if(!l->setup.channel[5] || l->setup.hover<50u || l->setup.hover>800u ||
            l->setup.ground<STAGE_RANGE_MIN_MM || l->setup.ground>500u) cblk=STAGE_LO_BLK_CONFIG;
    else if(want>=STAGE_MOVE && want!=STAGE_LAND && !l->setup.flow_verified && !l->input.xy_ok)
        cblk=STAGE_LO_BLK_FLOW_CAL;
    else if(ctx->record_block) cblk=STAGE_LO_BLK_RECORD;
    else if(!l->input.height_ok) cblk=STAGE_LO_BLK_RANGE;
    else if((pa&enforce)&STAGE_PREARM_ACCEL) cblk=STAGE_LO_BLK_ACCEL_CAL;
    else if((pa&enforce)&STAGE_PREARM_GYRO) cblk=STAGE_LO_BLK_IMU;
    lo->craft_block=cblk;

    if(!l->control.active && cblk==STAGE_LO_BLK_NONE && !lo->ready_announced) {
        lo->ready_announced=true; cue|=STAGE_LO_CUE_READY;
    }
    if(l->control.active) {
        const struct stage_controller *c=&l->control;
        lo->swd_block=STAGE_LO_BLK_NONE;
        const bool landing_now=c->land_request || c->mode==STAGE_LAND ||
            (l->standalone ? want==STAGE_LAND : c->descend);
        if(landing_now) lo->state=STAGE_LO_LANDING;
        else if(c->on_ground) lo->state=STAGE_LO_READY_GROUND;
        else lo->state=STAGE_LO_FLYING;
        return cue;
    }
    /* Not active: evaluate SWD & human sticks (drives top-right RGB8). */
    if(!lo->swd_safe_seen) {
        lo->swd_block=STAGE_LO_BLK_SWD_HIGH;
        lo->state=STAGE_LO_WAIT_SWD_LOW;
        if(l->input.rc_ok && l->arm_high && !lo->refuse_latched) {
            lo->refuse_latched=true; cue|=STAGE_LO_CUE_REFUSED;
        }
        return cue;
    }
    if(!l->arm_high || ctx->kill_active) {
        lo->swd_block=STAGE_LO_BLK_NONE;
        lo->state=cblk==STAGE_LO_BLK_NONE ? STAGE_LO_STANDBY : STAGE_LO_WAIT_PREARM;
        lo->arm_since_ms=now;
        return cue;
    }
    /* SWD is HIGH after having been safely lowered. */
    const bool bad_swa=(want==STAGE_LAND || want==STAGE_MANUAL);
    if(lo->post_land_ready) {
        if(cblk!=STAGE_LO_BLK_NONE) { lo->post_land_ready=false; lo->swd_block=STAGE_LO_BLK_NONE; lo->state=STAGE_LO_WAIT_PREARM; return cue; }
        if(bad_swa) { lo->swd_block=STAGE_LO_BLK_SWA_LAND; lo->state=STAGE_LO_WAIT_NEUTRAL; return cue; }
        lo->swd_block=STAGE_LO_BLK_NONE;
        lo->state=STAGE_LO_READY_GROUND;
        if(!lo->neutral_seen) {
            if(l->input.lift>=-0.12f && l->input.lift<=0.12f) {
                if(now-lo->neutral_since_ms>=300u) lo->neutral_seen=true;
            } else lo->neutral_since_ms=now;
            return cue;
        }
        if(l->input.lift>0.25f) {
            if(start_run(l,ctx,want,false,true,now)==STAGE_OK) {
                lo->post_land_ready=false; lo->state=STAGE_LO_READY_GROUND; cue|=STAGE_LO_CUE_ARMED;
            } else {
                lo->post_land_ready=false; lo->craft_block=STAGE_LO_BLK_RANGE; lo->state=STAGE_LO_WAIT_PREARM;
            }
        }
        return cue;
    }
    if(cblk!=STAGE_LO_BLK_NONE) {
        lo->swd_block=STAGE_LO_BLK_NONE; lo->state=STAGE_LO_WAIT_PREARM; lo->arm_since_ms=now;
        if(!lo->refuse_latched) { lo->refuse_latched=true; cue|=STAGE_LO_CUE_REFUSED; }
        return cue;
    }
    if(bad_swa) {
        lo->swd_block=STAGE_LO_BLK_SWA_LAND; lo->state=STAGE_LO_WAIT_NEUTRAL; lo->arm_since_ms=now;
        if(!lo->refuse_latched) { lo->refuse_latched=true; cue|=STAGE_LO_CUE_REFUSED; }
        return cue;
    }
    const bool knob_high=stage_param(PARAM_LIFTOFF_HEIGHT_KNOB) && l->input.height_knob>0.08f;
    if(l->input.lift<-0.15f || l->input.lift>0.15f || knob_high) {
        lo->swd_block=STAGE_LO_BLK_STICK; lo->state=STAGE_LO_WAIT_NEUTRAL; lo->arm_since_ms=now;
        if(!lo->refuse_latched) { lo->refuse_latched=true; cue|=STAGE_LO_CUE_REFUSED; }
        return cue;
    }
    lo->swd_block=STAGE_LO_BLK_NONE; lo->refuse_latched=false;
    if(lo->state!=STAGE_LO_ARMING) { lo->state=STAGE_LO_ARMING; lo->arm_since_ms=now; }
    if(now-lo->arm_since_ms>=(uint32_t)stage_param(PARAM_LIFTOFF_ARM_MS)) {
        if(start_run(l,ctx,want,false,true,now)==STAGE_OK) {
            lo->state=STAGE_LO_READY_GROUND; cue|=STAGE_LO_CUE_ARMED;
        } else {
            lo->craft_block=STAGE_LO_BLK_RANGE; lo->state=STAGE_LO_WAIT_PREARM; lo->arm_since_ms=now;
            if(!lo->refuse_latched) { lo->refuse_latched=true; cue|=STAGE_LO_CUE_REFUSED; }
        }
    }
    return cue;
}
/* Flight safety after the PID bench, by design:
 * - The power switch (SWD) cuts the motors at once, always.
 * - IMU: the last output is held across a gap up to IMU_GRACE_MS, then the
 *   run ends (no attitude, no flight); a tumble (rate beyond TUMBLE_RATE for
 *   TUMBLE_MS with the craft upset) also ends it, a single fast sample does not.
 * - Receiver loss: height-based descent and landing, or a thrust ramp without
 *   height; the receiver coming back returns control (RC_RECOVER_MS).
 * - Low battery: an airborne height stage lands by itself.
 * - Station STOP: an airborne height stage lands; the hop stops at once.
 * - Losing the station, power-measurement and DShot counters: reported only. */
void stage_service(struct stage_link *l,uint32_t now,bool battery_low,bool fresh_sample)
{
    {   /* Air calibration: windows count only airborne in a live step 5 run
         * (the flow does not fly the craft there); queued windows are taken. */
        const struct stage_controller *c=&l->control;
        l->air.flying=c->active && !c->preview && l->target==STAGE_HEIGHT && !c->on_ground && !c->takeoff &&
                      c->output.collective>0.f;
        stage_cal_air_drain(&l->air);
    }
    /* Fault injection (FINJ) belongs to a run and lasts STAGE_INJECT_MS. */
    if(l->estimator.fusion.inject && (!l->control.active || (int32_t)(now-l->estimator.inject_until)>=0))
        l->estimator.fusion.inject=0;
    if(!l->control.active) return;
    const bool lost=!l->standalone && (now-l->keepalive_ms>STAGE_CLIENT_TIMEOUT);
    /* The power switch first: it cuts even during an IMU gap. */
    if(!l->control.preview && l->input.rc_ok && !l->arm_high) { stage_disarm(l,STAGE_ARM_LOW); return; }
    if(l->input.imu_ok) l->imu_good_ms=now;
    else {
        const bool airborne=!l->control.preview && !l->control.on_ground && l->control.output.collective>0.f;
        if(!airborne || now-l->imu_good_ms>(uint32_t)stage_param(PARAM_IMU_GRACE_MS)) stage_disarm(l,STAGE_BAD_IMU);
        return; /* hold the last command */
    }
    if(l->control.preview && lost) { stage_disarm(l,STAGE_LINK_LOST); return; }
    if(!l->control.preview && battery_low && !l->control.land_request) {
        if(stage_land(&l->control)) { l->reason=l->land_cause=STAGE_POWER_FAULT; l->control.events|=STAGE_EV_BATTERY_LAND; }
    }
    if(!l->control.preview && (!l->input.rc_ok || l->control.rc_loss)) {
        if(fresh_sample) (void)stage_rc_loss(&l->control,&l->input);
        l->reason=l->control.reason;
        l->event_log|=l->control.events;
        return;
    }
    /* The receiver flies the craft; losing the Bluetooth client only stops
     * the station watching (reported below). The mode switch (or the legacy
     * takeover switch) and the station's stage decide the level flown. */
    if(l->input.rc_ok) {
        /* A step test needs SWA at the top all the way through. */
        if(stage_steptest_running(&l->control) && (l->takeover_high || (l->has_switch && l->level!=2u)))
            stage_steptest_abort(&l->control,STAGE_ST_SWITCH);
        const struct stage_input in=selected_input(l,l->control.preview,stage_wanted(l));
        stage_arbitrate(l,&in);
    }
    if(fresh_sample) {
        const struct stage_input in=selected_input(l,l->control.preview,l->control.mode);
        (void)stage_update(&l->control,&in);
        /* The stuck-range check only runs while a height level commands climb;
         * clear climb_cmd in manual/stepped modes so hover does not trip it. */
        l->estimator.climb_cmd=l->control.active && l->control.mode>=STAGE_HEIGHT ? l->control.climb_cmd : 0.f;
        /* A requested landing keeps its cause (15 station, 13 battery) while it
         * runs and as the final reason once it has landed. */
        const bool requested=l->control.land_request && l->land_cause;
        if(requested && l->control.active && l->control.reason==STAGE_OK) l->reason=l->land_cause;
        else if(requested && !l->control.active && l->control.reason==STAGE_LANDED) l->reason=l->land_cause;
        else l->reason=l->control.reason;
    }
    if(lost && l->control.active) l->reason=STAGE_LINK_LOST;
    l->event_log|=l->control.events;
}
unsigned stage_battery_check(struct stage_link *l,uint32_t now)
{
    struct stage_battery *b=&l->battery;
    const struct stage_controller *c=&l->control;
    if(!c->active || c->preview) { *b=(struct stage_battery){0}; return 0; }
    const float v=l->input.cell_v;
    /* Take-off: the motors have just lifted the craft (flying_s, stage_control). */
    const bool settling=c->flying_s>0.f && c->flying_s<.001f*(float)stage_param(PARAM_TAKEOFF_GRACE_MS);
    const float dt=b->have ? .001f*(float)(now-b->last_ms) : 0.f;
    b->last_ms=now;
    /* A stale or invalid measurement (cell_v 0) leaves the filtered value as it was. */
    if(v>=2.5f && v<=4.5f && !settling) {
        const float tc=.001f*(float)stage_param(PARAM_BATTERY_FILTER_MS);
        if(!b->have || !(tc>0.f)) b->cell_lp=v;
        else b->cell_lp+=(v-b->cell_lp)*(dt<tc ? dt/tc : 1.f);
        b->have=true;
    }
    if(!b->have || settling) return b->warned ? STAGE_BATTERY_WARN : 0u;
    unsigned result=0;
    /* First level: a notice for the rest of the run (no action). */
    const int32_t warn_mv=stage_param(PARAM_BATTERY_WARN_CELL);
    if(warn_mv && b->cell_lp*1000.f<(float)warn_mv && !b->warned) {
        b->warned=true;
        l->control.events|=STAGE_EV_BATTERY_WARN;
    }
    if(b->warned) result|=STAGE_BATTERY_WARN;
    const int32_t land_mv=stage_param(PARAM_BATTERY_LAND_CELL);
    if(!land_mv || b->cell_lp*1000.f>=(float)land_mv) { b->below=false; return result; }
    if(!b->below) { b->below=true; b->below_ms=now; }
    return now-b->below_ms>=(uint32_t)stage_param(PARAM_BATTERY_LAND_MS) ? result|STAGE_BATTERY_LAND : result;
}
void stage_commands(const struct stage_link *l,uint16_t commands[4])
{
    for(unsigned i=0;i<4;i++) {
        uint32_t p=l->control.output.motors[i];
        commands[i]=l->control.active && !l->control.preview && p && p<=1000 ?
            (uint16_t)(DSHOT_MIN_THROTTLE+p*(DSHOT_MAX_THROTTLE-DSHOT_MIN_THROTTLE)/1000u):0;
    }
}
