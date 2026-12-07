#include "stage_flow_cal.h"
#include "stage_math.h"
#include "flow_quality.h"

static bool inside(float x,float low,float high) { return x>=low && x<=high; }
static float clampf(float x,float lo,float hi) { return x<lo?lo:x>hi?hi:x; }

void stage_cal_abort(struct stage_flow_cal *c,unsigned reason)
{
    c->state=CAL_INVALID;
    c->reason=(uint8_t)reason;
    if(reason==CAL_GAP && !c->gap_detail) c->gap_detail=1;
}

void stage_cal_rot_gap(struct stage_flow_cal *c)
{
    if(c->state!=CAL_RUNNING || !c->rotation) return;
    ++c->skipped;
    c->reason=CAL_GAP;
    if(c->skip_why[CAL_GAP]<UINT16_MAX) ++c->skip_why[CAL_GAP];
    c->window_u=c->window_v=c->window_slant=0.f;
    c->rot_frames=0;
    c->rot_open=false;
    c->rot_bad=false;
    c->rot_have_h=false;
    c->expected_index=0;
}

static void gap(struct stage_flow_cal *c,unsigned detail)
{
    c->gap_detail=(uint8_t)detail;
    stage_cal_abort(c,CAL_GAP);
}

void stage_cal_start(struct stage_flow_cal *c,unsigned protocol,uint32_t now)
{
    *c=(struct stage_flow_cal){.state=CAL_RUNNING,.start_ms=now,.protocol=(uint8_t)protocol};
    if(protocol<1 || protocol>3) stage_cal_abort(c,CAL_PROTOCOL);
}

void stage_cal_start_rotation(struct stage_flow_cal *c,unsigned protocol,uint32_t now)
{
    stage_cal_start(c,protocol,now);
    c->rotation=true;
}

/* Over the eight axis maps and the candidate delays: the forward flow
 * (sf*u) against A and the right flow (sr*v) against B, each axis with its own
 * scale. The pair that explains most of the rotation wins. */
static bool rot_select(const struct stage_flow_cal *c,int *map_out,unsigned *delay_out,float *best_out)
{
    float best=-1.f; int best_map=-1; unsigned best_delay=0;
    for(unsigned d=0;d<CAL_ROT_DELAYS;d++) {
        const float total=c->s_aa[d]+c->s_bb[d];
        if(total<=0.f) continue;
        for(int map=0;map<8;map++) {
            const bool swap=(map&1)!=0;
            const float sf=(map&2)?-1.f:1.f, sr=(map&4)?-1.f:1.f;
            const float uu=swap?c->s_vv_a[d]:c->s_uu_a[d], vv=swap?c->s_uu_b[d]:c->s_vv_b[d];
            const float fa=sf*(swap?c->s_va[d]:c->s_ua[d]), fb=sr*(swap?c->s_ub[d]:c->s_vb[d]);
            if(uu<=0.f || vv<=0.f || fa<=0.f || fb<=0.f) continue;
            const float explained=(fa*fa/uu+fb*fb/vv)/total;
            if(explained>best) { best=explained; best_map=map; best_delay=d; }
        }
    }
    if(best_map<0) return false;
    *map_out=best_map; *delay_out=best_delay; *best_out=best;
    return true;
}

/* One axis: flow f against the angle a and a/h (the pivot term). Returns the
 * scale (angle per count), the pivot height over the lens, the explained
 * share and the scale's relative standard error. With one height only, the
 * pivot cannot be told apart and the plain fit (pivot 0) is kept. */
struct rot_joint { float scale, lever, r2, se; bool separated; };
static struct rot_joint rot_joint_fit(float aa,float aah,float aahh,float fa,float fah,float ff,uint32_t n)
{
    struct rot_joint j={0};
    const float det=aa*aahh-aah*aah;
    float p, q=0.f;
    if(aa>0.f && aahh>0.f && det>.02f*aa*aahh) { p=(fa*aahh-fah*aah)/det; q=(aa*fah-aah*fa)/det; j.separated=true; }
    else p=aa>0.f?fa/aa:0.f;
    if(p<=0.f || ff<=0.f) return j;
    j.scale=1.f/p; j.lever=q/p;
    const float explained=p*fa+q*fah;
    j.r2=explained/ff;
    const float dof=(float)n-(j.separated?2.f:1.f);
    float res=(ff-explained)/(dof>1.f?dof:1.f);
    if(res<0.f) res=0.f;
    const float var_p=j.separated?res*aahh/det:res/aa;
    j.se=__builtin_sqrtf(var_p)/p;
    return j;
}

static int32_t permille_of(float x) { return (int32_t)(1000.f*x+(x<0.f?-.5f:.5f)); }

bool stage_cal_rotation_detail(const struct stage_flow_cal *c, struct stage_cal_rotation_detail *o)
{
    *o=(struct stage_cal_rotation_detail){0};
    for(unsigned i=0;i<4u;i++) o->cell_deg[i]=(int32_t)(c->cell[i]*57.29578f+.5f);
    static const uint8_t why[5]={CAL_TILT,CAL_ROTATION,CAL_RANGE,CAL_FLOW,CAL_GAP};
    for(unsigned i=0;i<5u;i++) o->skip[i]=c->skip_why[why[i]];
    int map; unsigned d; float best;
    if(!c->rotation || c->pairs<10u || !rot_select(c,&map,&d,&best)) return false;
    const bool swap=(map&1)!=0;
    const float sf=(map&2)?-1.f:1.f, sr=(map&4)?-1.f:1.f;
    const struct rot_joint f=rot_joint_fit(c->s_aa[d],c->s_aah[d],c->s_aahh[d],
        sf*(swap?c->s_va[d]:c->s_ua[d]),sf*(swap?c->s_vah[d]:c->s_uah[d]),
        swap?c->s_vv_a[d]:c->s_uu_a[d],c->pairs_a[d]);
    const struct rot_joint r=rot_joint_fit(c->s_bb[d],c->s_bbh[d],c->s_bbhh[d],
        sr*(swap?c->s_ub[d]:c->s_vb[d]),sr*(swap?c->s_ubh[d]:c->s_vbh[d]),
        swap?c->s_uu_b[d]:c->s_vv_b[d],c->pairs_b[d]);
    if(f.scale<=0.f || r.scale<=0.f) return false;
    o->map=map; o->delay_ms=(int32_t)(d*CAL_ROT_DELAY_STEP);
    o->scale_micro=(int32_t)(1.e6f*f.scale+.5f);
    o->right_permille=permille_of(r.scale/f.scale);
    o->fit_permille=permille_of(f.r2<r.r2?f.r2:r.r2);
    o->se_permille=permille_of(f.se>r.se?f.se:r.se);
    o->lever_mm[0]=(int32_t)(1000.f*f.lever+(f.lever<0.f?-.5f:.5f));
    o->lever_mm[1]=(int32_t)(1000.f*r.lever+(r.lever<0.f?-.5f:.5f));
    o->separated=f.separated && r.separated;
    /* Mounting yaw psi: orthogonal 2x2 least squares on lever-arm-compensated
     * optical angles a*(1 + Lf/h), b*(1 + Lr/h) so neither diagonal hand
     * rocking nor differing wrist skew between low/high heights biases psi. */
    const float lf=f.separated?clampf(f.lever,-.35f,.35f):0.f;
    const float lr=r.separated?clampf(r.lever,-.35f,.35f):0.f;
    const float gaa=c->g_aa[d]+2.f*lf*c->g_aah[d]+lf*lf*c->g_aahh[d];
    const float gbb=c->g_bb[d]+2.f*lr*c->g_bbh[d]+lr*lr*c->g_bbhh[d];
    const float gab=c->g_ab[d]+(lf+lr)*c->g_abh[d]+lf*lr*c->g_abhh[d];
    const float gua=c->g_ua[d]+lf*c->g_uah[d], gub=c->g_ub[d]+lr*c->g_ubh[d];
    const float gva=c->g_va[d]+lf*c->g_vah[d], gvb=c->g_vb[d]+lr*c->g_vbh[d];
    const float fa=sf*(swap?gva:gua), fb=sf*(swap?gvb:gub);
    const float ra=sr*(swap?gua:gva), rb=sr*(swap?gub:gvb);
    const float gdet=gaa*gbb-gab*gab;
    float psi=0.f; unsigned terms=0;
    if(gaa>0.f && gbb>0.f && gdet>.01f*gaa*gbb) {
        const float c_fa=fa*gbb-fb*gab, c_fb=gaa*fb-gab*fa;
        const float c_rb=gaa*rb-gab*ra, c_ra=ra*gbb-rb*gab;
        if(c_fa>0.f) { psi+=stage_atan2(c_fb,c_fa); ++terms; }
        if(c_rb>0.f) { psi+=stage_atan2(-c_ra,c_rb); ++terms; }
    }
    if(terms) psi/=(float)terms;
    if(psi>.5f) psi=.5f; else if(psi<-.5f) psi=-.5f;
    o->yaw_cdeg=(int32_t)(psi*5729.578f+(psi<0.f?-.5f:.5f));
    (void)best;
    return true;
}

bool stage_cal_rotation_result(const struct stage_flow_cal *c, struct stage_cal_rotation_fit *out)
{
    if(!c->rotation || !c->pairs) return false;
    float best=-1.f, best_fa=0, best_fb=0; int best_map=-1; unsigned best_delay=0;
    for(unsigned d=0;d<CAL_ROT_DELAYS;d++) {
        const float total=c->s_aa[d]+c->s_bb[d];
        if(total<=0.f) continue;
        for(int map=0;map<8;map++) {
            const bool swap=(map&1)!=0;
            const float sf=(map&2)?-1.f:1.f, sr=(map&4)?-1.f:1.f;
            const float uu=swap?c->s_vv_a[d]:c->s_uu_a[d], vv=swap?c->s_uu_b[d]:c->s_vv_b[d];
            const float fa=sf*(swap?c->s_va[d]:c->s_ua[d]), fb=sr*(swap?c->s_ub[d]:c->s_vb[d]);
            if(uu<=0.f || vv<=0.f || fa<=0.f || fb<=0.f) continue;
            const float explained=(fa*fa/uu+fb*fb/vv)/total;
            if(explained>best) { best=explained; best_map=map; best_delay=d; best_fa=fa; best_fb=fb; }
        }
    }
    if(best_map<0) return false;
    /* Flow noise is far larger than gyro noise: regress the flow on the gyro
     * (unbiased by flow noise) for each scale; the fit is the correlation. */
    const float forward=c->s_aa[best_delay]/best_fa, right=c->s_bb[best_delay]/best_fb;
    out->map=best_map;
    out->scale_micro=(int32_t)(1.e6f*forward+.5f);
    out->fit_permille=(int32_t)(1000.f*best+.5f);
    out->travel_a_deg=(int32_t)(c->travel_a*57.29578f+.5f);
    out->travel_b_deg=(int32_t)(c->travel_b*57.29578f+.5f);
    out->delay_ms=(int32_t)(best_delay*CAL_ROT_DELAY_STEP);
    out->right_permille=(int32_t)(1000.f*right/forward+.5f);
    out->skipped=(int32_t)c->skipped;
    return true;
}

/* Gyro angle (A, B) over [t0, t1] from the ring; false if not covered. */
static bool rot_window(const struct stage_flow_cal *c,uint32_t t0,uint32_t t1,float *a,float *b)
{
    if(!c->rot_count) return false;
    const unsigned newest=(c->rot_head+CAL_ROT_RING-1u)%CAL_ROT_RING;
    if((int32_t)(c->rot_end_ms[newest]-t1)< -6) return false;
    const int32_t span=(int32_t)(t1-t0);
    float sa=0,sb=0;
    for(unsigned k=0;k<c->rot_count;k++) {
        const unsigned i=(newest+CAL_ROT_RING-k)%CAL_ROT_RING;
        const int32_t end=(int32_t)(c->rot_end_ms[i]-t0), start=end-(int32_t)c->rot_dt[i];
        const int32_t lo=start>0?start:0, hi=end<span?end:span;
        if(hi>lo) { sa+=c->rot_a[i]*(.001f*(float)(hi-lo)); sb+=c->rot_b[i]*(.001f*(float)(hi-lo)); }
        if(start<=0) { *a=sa; *b=sb; return true; }
    }
    return false;
}

static void rot_wait(struct stage_flow_cal *c,enum cal_reason why)
{
    c->rot_bad=true;
    c->reason=(uint8_t)why;
}

static void rot_sample(struct stage_flow_cal *c,const struct stage_cal_sample *s,enum cal_reason error)
{
    if(error==CAL_POWER || error==CAL_TIMEOUT || error==CAL_PROTOCOL || error==CAL_OVERFLOW) {
        stage_cal_abort(c,error); return;
    }
    if(error!=CAL_OK) rot_wait(c,error);
    /* Gyro ring: each sample holds its rate over (previous, imu_ms]. */
    if(error==CAL_IMU) c->rot_count=0, c->have_imu=false;
    else if(!c->have_imu || c->last_imu_ms!=s->imu_ms) {
        const uint32_t interval=s->imu_ms-c->last_imu_ms;
        if(!c->have_imu || interval>60u) c->rot_count=0;
        else {
            const unsigned i=c->rot_head;
            c->rot_end_ms[i]=s->imu_ms; c->rot_dt[i]=(uint8_t)interval;
            c->rot_a[i]=s->rate[1]; c->rot_b[i]=-s->rate[0];
            c->rot_head=(uint8_t)((i+1u)%CAL_ROT_RING);
            if(c->rot_count<CAL_ROT_RING) ++c->rot_count;
        }
        c->last_imu_ms=s->imu_ms;
        c->have_imu=true;
    }
    if((int32_t)(s->flow_ms-c->start_ms)<0) return;
    if(c->have_flow && c->last_flow_sequence==s->flow_sequence && c->last_flow_ms==s->flow_ms) return;
    unsigned count=s->batch_count?s->batch_count:1u;
    const unsigned idx=s->batch_index;
    if(count>11u || idx>=count) { rot_wait(c,CAL_GAP); count=idx+1u; }
    if(idx!=c->expected_index || (idx && (count!=c->batch_size || s->flow_ms!=c->last_flow_ms)) ||
       (!idx && c->have_flow && (int32_t)(s->flow_ms-c->last_flow_ms)<=0) ||
       (c->have_flow && (s->flow_sequence-c->last_flow_sequence!=1u ||
        s->have_sensor_clock!=c->have_sensor_clock || (s->have_sensor_clock &&
        (uint8_t)(s->sensor_sequence-c->sensor_sequence)!=1u)))) rot_wait(c,CAL_GAP);
    c->batch_size=(uint8_t)count;
    const bool last=idx+1u==count;
    c->expected_index=last?0:(uint8_t)(idx+1u);
    /* Rate protocols are integrated over the nominal 20.5 ms frame; MSP
     * integrated frames already are angles. */
    const float frame=c->protocol==2u?1.f:.0205f;
    c->window_u+=s->x*frame; c->window_v+=s->y*frame;
    if(last) {
        c->rot_frames=(uint8_t)(c->rot_frames+count);
        c->window_slant+=s->slant_m*(float)count;
        const unsigned win_frames=c->win_frames?(unsigned)c->win_frames:CAL_ROT_WINDOW_FRAMES;
        const uint32_t max_span_ms=60u+30u*win_frames;
        const uint32_t min_span_ms=12u*win_frames;
        const uint32_t end=s->flow_ms, start=c->window_start_ms;
        if(!c->rot_open || c->rot_bad || end-start>max_span_ms) {
            if(c->rot_open) {
                ++c->skipped;
                if(!c->rot_bad) c->reason=CAL_GAP;
                if(c->reason<=CAL_GROUND && c->skip_why[c->reason]<UINT16_MAX) ++c->skip_why[c->reason];
            }
            c->window_u=c->window_v=c->window_slant=0.f; c->rot_frames=0;
            c->window_start_ms=end; c->rot_open=true; c->rot_bad=false;
            c->rot_have_h=false;
        } else if(c->rot_frames>=win_frames && end-start>=min_span_ms) {
            const float dt_s=.001f*(float)(end-start);
            const float slant=c->window_slant/(float)c->rot_frames;
            const float h_vert=slant*stage_cos(s->roll)*stage_cos(s->pitch);
            const float dh_dt=(c->rot_have_h && end>c->rot_prev_ms) ?
                __builtin_fabsf(h_vert-c->rot_prev_h)/(.001f*(float)(end-c->rot_prev_ms)) : 0.f;
            c->rot_prev_h=h_vert; c->rot_prev_ms=end; c->rot_have_h=true;
            const float low_max=c->low_max_m>0.f?c->low_max_m:CAL_ROT_LOW_MAX;
            const float high_min=c->high_min_m>0.f?c->high_min_m:CAL_ROT_HIGH_MIN;
            const float climb_max=c->climb_max>0.f?c->climb_max:CAL_ROT_CLIMB_MAX;
            const bool in_band=(slant<=low_max || slant>=high_min) && dh_dt<=climb_max;
            bool good=dt_s>=.015f;
            float a[CAL_ROT_DELAYS],b[CAL_ROT_DELAYS];
            for(unsigned d=0;d<CAL_ROT_DELAYS && good;d++) {
                const uint32_t shift=d*CAL_ROT_DELAY_STEP;
                good=rot_window(c,start-shift,end-shift,&a[d],&b[d]);
            }
            if(good) {
                const float u=c->window_u, v=c->window_v;
                const float rate_gate=c->rate_min>0.f?c->rate_min:CAL_ROT_RATE_MIN;
                const float min_ang=rate_gate*dt_s;
                const float ih=1.f/slant;
                bool any_active=false;
                if(in_band) {
                    for(unsigned d=0;d<CAL_ROT_DELAYS;d++) {
                        const bool act_a=__builtin_fabsf(a[d])>=min_ang;
                        const bool act_b=__builtin_fabsf(b[d])>=min_ang;
                        if(act_a) {
                            c->s_aa[d]+=a[d]*a[d];
                            c->s_aah[d]+=a[d]*a[d]*ih; c->s_aahh[d]+=a[d]*a[d]*ih*ih;
                            c->s_ua[d]+=u*a[d]; c->s_va[d]+=v*a[d];
                            c->s_uah[d]+=u*a[d]*ih; c->s_vah[d]+=v*a[d]*ih;
                            c->s_uu_a[d]+=u*u; c->s_vv_a[d]+=v*v;
                            ++c->pairs_a[d];
                        }
                        if(act_b) {
                            c->s_bb[d]+=b[d]*b[d];
                            c->s_bbh[d]+=b[d]*b[d]*ih; c->s_bbhh[d]+=b[d]*b[d]*ih*ih;
                            c->s_ub[d]+=u*b[d]; c->s_vb[d]+=v*b[d];
                            c->s_ubh[d]+=u*b[d]*ih; c->s_vbh[d]+=v*b[d]*ih;
                            c->s_uu_b[d]+=u*u; c->s_vv_b[d]+=v*v;
                            ++c->pairs_b[d];
                        }
                        if(act_a || act_b) {
                            c->g_aa[d]+=a[d]*a[d]; c->g_ab[d]+=a[d]*b[d]; c->g_bb[d]+=b[d]*b[d];
                            c->g_aah[d]+=a[d]*a[d]*ih; c->g_aahh[d]+=a[d]*a[d]*ih*ih;
                            c->g_bbh[d]+=b[d]*b[d]*ih; c->g_bbhh[d]+=b[d]*b[d]*ih*ih;
                            c->g_abh[d]+=a[d]*b[d]*ih; c->g_abhh[d]+=a[d]*b[d]*ih*ih;
                            c->g_ua[d]+=u*a[d]; c->g_ub[d]+=u*b[d];
                            c->g_va[d]+=v*a[d]; c->g_vb[d]+=v*b[d];
                            c->g_uah[d]+=u*a[d]*ih; c->g_ubh[d]+=u*b[d]*ih;
                            c->g_vah[d]+=v*a[d]*ih; c->g_vbh[d]+=v*b[d]*ih;
                            if(!d) any_active=true;
                        }
                    }
                    if(slant<=low_max) {
                        if(__builtin_fabsf(a[0])>=min_ang) c->cell[0]+=__builtin_fabsf(a[0]);
                        if(__builtin_fabsf(b[0])>=min_ang) c->cell[1]+=__builtin_fabsf(b[0]);
                    } else if(slant>=high_min) {
                        if(__builtin_fabsf(a[0])>=min_ang) c->cell[2]+=__builtin_fabsf(a[0]);
                        if(__builtin_fabsf(b[0])>=min_ang) c->cell[3]+=__builtin_fabsf(b[0]);
                    }
                }
                if(any_active) {
                    c->s_uu+=u*u; c->s_vv+=v*v;
                    c->travel_a+=__builtin_fabsf(a[0]); c->travel_b+=__builtin_fabsf(b[0]);
                    c->pairs+=c->rot_frames;
                }
                c->elapsed_ms=end-c->start_ms;
                c->reason=CAL_OK;
            } else {
                ++c->skipped;
                c->reason=CAL_GAP;
                if(c->skip_why[CAL_GAP]<UINT16_MAX) ++c->skip_why[CAL_GAP];
            }
            c->window_u=c->window_v=c->window_slant=0.f; c->rot_frames=0;
            c->window_start_ms=end; c->rot_open=true; c->rot_bad=false;
        }
    }
    c->last_flow_ms=s->flow_ms; c->last_flow_sequence=s->flow_sequence;
    c->have_sensor_clock=s->have_sensor_clock;
    c->sensor_sequence=s->sensor_sequence; c->last_sensor_ms=s->sensor_ms;
    c->have_flow=true;
}

static enum cal_reason check(const struct stage_flow_cal *c,const struct stage_cal_sample *s)
{
    if(s->power_busy) return CAL_POWER;
    const uint32_t rot_timeout=c->timeout_ms?c->timeout_ms:CAL_ROT_TIMEOUT_MS;
    if(s->now_ms-c->start_ms>(c->rotation?rot_timeout:60000u)) return CAL_TIMEOUT;
    if(s->protocol<1 || s->protocol>3 || (c->protocol==1)!=(s->protocol==1)) return CAL_PROTOCOL;
    if(!s->imu_ok || s->now_ms-s->imu_ms>60u) return CAL_IMU;
    /* Hand-held: up to ~15 degrees of tilt and brisk wobble are fine; the
     * rotation calibration is made of tilting (parameters 140/141 on roll and
     * pitch, while yaw stays below parameter 132 so wrist twist does not add
     * lever-arm translation). */
    const float tilt=c->rotation?(c->tilt_max>0.f?c->tilt_max:CAL_ROT_TILT_MAX):.26f;
    const float spin=c->rotation?(c->spin_max>0.f?c->spin_max:CAL_ROT_SPIN_MAX):1.5f;
    const float yaw_spin=c->rotation?(c->yaw_max>0.f?c->yaw_max:CAL_ROT_YAW_MAX):spin;
    if(!inside(s->roll,-tilt,tilt) || !inside(s->pitch,-tilt,tilt)) return CAL_TILT;
    if(!inside(s->rate[0],-spin,spin) || !inside(s->rate[1],-spin,spin) || !inside(s->rate[2],-yaw_spin,yaw_spin))
        return CAL_ROTATION;
    const float range_max=c->rotation && c->range_max_m>0.f ? c->range_max_m : CAL_ROT_RANGE_MAX;
    const int32_t range_delta=(int32_t)(s->flow_ms-s->range_ms);
    if(!s->range_ok || range_delta>60 || range_delta< -60 || !inside(s->slant_m,.12f,range_max)) return CAL_RANGE;
    if(!s->flow_ok || !flow_quality_usable(s->quality)) return CAL_FLOW;
    /* At most four normal capture intervals may be in flight. Individual
     * passing intervals are subsequently checked against the frame count. */
    if(s->now_ms-s->flow_ms>100u) return CAL_GAP;
    if(!inside(s->x,-2.e9f,2.e9f) || !inside(s->y,-2.e9f,2.e9f)) return CAL_OVERFLOW;
    return CAL_OK;
}

static bool commit(struct stage_flow_cal *c,float weight,uint32_t elapsed)
{
    float sums[2];
    for(unsigned i=0;i<2;i++) {
        sums[i]=c->raw[i]+weight*c->pending[i];
        if(!inside(sums[i],-2.e6f,2.e6f)) { stage_cal_abort(c,CAL_OVERFLOW); return false; }
    }
    c->raw[0]=sums[0]; c->raw[1]=sums[1];
    c->elapsed_ms+=elapsed; c->pairs+=c->window_frames;
    c->window_groups=0; c->window_frames=0;
    c->pending[0]=c->pending[1]=0;
    return true;
}

/* MSP does not transmit a sensor clock. Delayed UART delivery can turn two
 * ordinary intervals into a long one followed by a short one. Check their
 * combined elapsed time against the number of actual CRC-checked reports.
 * The tolerance stays below one full MTF-02P frame even for a DMA batch. */
static bool close_rate_window(struct stage_flow_cal *c,uint32_t stamp,float height)
{
    const uint32_t elapsed=stamp-c->window_start_ms, n=c->window_frames;
    const float timing_error=(float)elapsed-20.5f*n;
    const float tolerance=n>8u?14.f:8.5f+.65f*n;
    if(!inside(timing_error,-tolerance,tolerance)) {
        if(c->window_groups==1u && n<=4u && inside(timing_error,-23.f,23.f))
            return true; /* a following complete group may resolve this boundary */
        gap(c,6); return false;
    }
    if(n>1u) {
        /* Unknown intra-batch time weights matter only if the vector changes.
         * Reject ambiguous acceleration instead of synthesising timestamps. */
        float size=0,spread=0;
        for(unsigned i=0;i<2;i++) {
            const float a=__builtin_fabsf(c->lowest[i]),b=__builtin_fabsf(c->highest[i]);
            if(a>size) size=a;
            if(b>size) size=b;
            if(c->highest[i]-c->lowest[i]>spread) spread=c->highest[i]-c->lowest[i];
        }
        if(spread>.25f*size+height) { gap(c,7); return false; }
    }
    const float weight=.001f*elapsed/n;
    if(!commit(c,weight,elapsed)) return false;
    c->window_start_ms=stamp;
    return true;
}

static bool close_displacement_batch(struct stage_flow_cal *c,uint32_t stamp)
{
    const uint32_t elapsed=stamp-c->window_start_ms;
    /* Each 0x1f02 payload IS a displacement. Host delivery intervals never
     * enter the sum. Explicit serial/CRC/queue errors and discontinuous
     * parser counts are handled upstream. MSP has no sender sequence number,
     * so a single delayed arrival cannot prove a silently missing exposure. */
    if(elapsed>100u) { gap(c,2); return false; }
    const uint32_t span=stamp-c->rate_check_ms;
    const uint32_t physical=c->pairs-c->rate_check_pairs+c->window_frames;
    if(span>=1000u) {
        /* Sustained under-delivery of a nominal 50 Hz source remains a bad
         * calibration leg. Observe at least one second, independent of poll
         * jitter. A 40 Hz floor leaves margin to the measured 48.5 Hz. */
        if(physical*1000u<40u*span) { gap(c,6); return false; }
        c->rate_check_ms=stamp;
        c->rate_check_pairs+=physical;
    }
    if(!commit(c,1.f,elapsed)) return false;
    c->window_start_ms=stamp;
    return true;
}

void stage_cal_sample(struct stage_flow_cal *c,const struct stage_cal_sample *s)
{
    if(c->state!=CAL_RUNNING) return;
    const enum cal_reason error=check(c,s);
    if(c->rotation) { rot_sample(c,s,error); return; }
    if(error==CAL_GAP) { gap(c,2); return; }
    if(error!=CAL_OK) { stage_cal_abort(c,error); return; }
    if(c->have_imu && c->last_imu_ms!=s->imu_ms) {
        const uint32_t interval=s->imu_ms-c->last_imu_ms;
        if(interval>60u) { stage_cal_abort(c,CAL_IMU); return; }
        /* Net (signed) attitude change since START: wobble that returns adds
         * apparent flow that cancels as well; a lasting turn of more than about
         * 8 degrees (heading, or a tilt kept to the end) would bias the leg. */
        for(unsigned i=0;i<3;i++) {
            c->angle_travel[i]+=s->rate[i]*(.001f*interval);
            if(!inside(c->angle_travel[i],-.14f,.14f)) { stage_cal_abort(c,CAL_ROTATION); return; }
        }
    }
    c->last_imu_ms=s->imu_ms;
    c->have_imu=true;
    /* A buffered frame from before START cannot contribute to the run. */
    if((int32_t)(s->flow_ms-c->start_ms)<0) return;
    if(c->have_flow && c->last_flow_sequence==s->flow_sequence && c->last_flow_ms==s->flow_ms) return;

    const unsigned count=s->batch_count?s->batch_count:1u;
    const unsigned idx=s->batch_index;
    if(count>11u || idx>=count || idx!=c->expected_index ||
       (idx && (count!=c->batch_size || s->flow_ms!=c->last_flow_ms)) ||
       (!idx && c->have_flow && (int32_t)(s->flow_ms-c->last_flow_ms)<=0)) {
        gap(c,5); return;
    }
    if(c->have_flow && (s->flow_sequence-c->last_flow_sequence!=1u ||
       s->have_sensor_clock!=c->have_sensor_clock || (s->have_sensor_clock &&
       (uint8_t)(s->sensor_sequence-c->sensor_sequence)!=1u))) {
        gap(c,3); return;
    }
    c->batch_size=(uint8_t)count;
    const bool last=idx+1u==count;
    c->expected_index=last?0:(uint8_t)(idx+1u);
    const float height=s->slant_m*stage_cos(s->roll)*stage_cos(s->pitch);
    const float raw[2]={s->x,s->y};
    if(!c->have_flow) c->initial_batch=true;
    if(c->initial_batch) {
        if(last) {
            c->window_start_ms=c->rate_check_ms=s->flow_ms;
            c->initial_batch=false;
        }
    } else {
        if(!idx) ++c->window_groups;
        for(unsigned axis=0;axis<2;axis++) {
            const float before=c->previous[axis]*c->previous_height,after=raw[axis]*height;
            if(!c->window_frames) c->lowest[axis]=c->highest[axis]=before;
            if(after<c->lowest[axis]) c->lowest[axis]=after;
            if(after>c->highest[axis]) c->highest[axis]=after;
            c->pending[axis]+=c->protocol==2u ? raw[axis]*.5f*(c->previous_height+height) :
                                                .5f*(before+after);
        }
        ++c->window_frames;
        if(s->have_sensor_clock) {
            const uint32_t dt=s->sensor_ms-c->last_sensor_ms;
            if(dt<5u || dt>35u) { gap(c,4); return; }
            if(!commit(c,c->protocol==2u?1.f:.001f*dt,dt)) return;
            c->window_start_ms=s->flow_ms;
        } else if(last) {
            if(c->protocol==2u) {
                if(!close_displacement_batch(c,s->flow_ms)) return;
            } else if(!close_rate_window(c,s->flow_ms,height)) return;
        }
    }
    c->previous[0]=s->x; c->previous[1]=s->y; c->previous_height=height;
    c->last_flow_ms=s->flow_ms; c->last_flow_sequence=s->flow_sequence;
    c->have_sensor_clock=s->have_sensor_clock;
    c->sensor_sequence=s->sensor_sequence; c->last_sensor_ms=s->sensor_ms;
    c->have_flow=true;
}

void stage_cal_finish(struct stage_flow_cal *c)
{
    if(c->state!=CAL_RUNNING) return;
    if(c->rotation) {
        /* About 170 degrees of back-and-forth tilt on each axis, 2 s of data. */
        struct stage_cal_rotation_fit fit;
        if(c->pairs<50u || c->travel_a<3.f || c->travel_b<3.f || !stage_cal_rotation_result(c,&fit))
            stage_cal_abort(c,CAL_TOO_SHORT);
        else { c->state=CAL_READY; c->reason=CAL_OK; }
        return;
    }
    if(c->expected_index || c->window_frames) gap(c,c->expected_index?5:6);
    else if(c->pairs<20u || c->elapsed_ms<500u) stage_cal_abort(c,CAL_TOO_SHORT);
    else if(c->protocol==2u && c->pairs*1000u<40u*c->elapsed_ms) gap(c,6);
    else c->state=CAL_READY;
}

/* ---- Air calibration (stage_flow_cal.h) ---- */

void stage_cal_air_start(struct stage_flow_air *a,uint32_t now)
{
    *a=(struct stage_flow_air){.state=CAL_RUNNING,.start_ms=now};
}

static void air_add(struct stage_flow_air_sums *s,const struct stage_cal_air_window *w)
{
    s->s_uu+=w->u*w->u; s->s_vv+=w->v*w->v; s->s_tt+=w->seconds*w->seconds;
    for(unsigned d=0;d<CAL_ROT_DELAYS;d++) {
        s->s_ua[d]+=w->u*w->a[d]; s->s_ub[d]+=w->u*w->b[d];
        s->s_va[d]+=w->v*w->a[d]; s->s_vb[d]+=w->v*w->b[d];
        s->s_aa[d]+=w->a[d]*w->a[d]; s->s_bb[d]+=w->b[d]*w->b[d];
    }
    ++s->pairs;
}

void stage_cal_air_window(struct stage_flow_air *a,const struct stage_cal_air_window *w,uint32_t now)
{
    if(a->state!=CAL_RUNNING) return;
    a->elapsed_ms=now-a->start_ms;
    bool finite=inside(w->u,-1.e6f,1.e6f) && inside(w->v,-1.e6f,1.e6f) && inside(w->seconds,.001f,.2f);
    for(unsigned d=0;d<CAL_ROT_DELAYS && finite;d++) finite=inside(w->a[d],-10.f,10.f) && inside(w->b[d],-10.f,10.f);
    if(!finite) { ++a->skipped; a->reason=CAL_OVERFLOW; return; }
    /* ArduPilot: no sample while yawing faster than 20 deg/s; a sample per
     * axis only with at least 20 deg/s of roll or pitch on it. A quiet window
     * is not a fault: the pilot simply is not rocking at that moment. */
    if(!inside(w->rate_yaw,-CAL_AIR_YAW_MAX,CAL_AIR_YAW_MAX)) { ++a->quiet; a->reason=CAL_ROTATION; return; }
    const float rmin=a->rate_min>0.f ? a->rate_min : CAL_AIR_RATE_MIN;
    const bool active_a=!inside(w->rate_a,-rmin,rmin);
    const bool active_b=!inside(w->rate_b,-rmin,rmin);
    if(!active_a && !active_b) { ++a->quiet; a->reason=CAL_OK; return; }
    if(active_a) ++a->active_a;
    if(active_b) ++a->active_b;
    air_add(&a->all,w);
    air_add(&a->half[((now-a->start_ms)/CAL_AIR_BLOCK_MS)&1u],w);
    const float ra=w->a[0]-w->trans_a, rb=w->b[0]-w->trans_b;
    a->rot_e+=ra*ra+rb*rb; a->trans_e+=w->trans_a*w->trans_a+w->trans_b*w->trans_b;
    a->reason=CAL_OK;
}

/* One axis of a map and delay: body motion energy, its cross term with the
 * mapped flow (sign of the map applied) and the mapped flow energy. */
struct air_axis { float aa, ua, uu; };
static void air_terms(const struct stage_flow_air_sums *s,int map,unsigned d,struct air_axis *f,struct air_axis *r)
{
    const bool swap=(map&1)!=0;
    const float sf=(map&2)?-1.f:1.f, sr=(map&4)?-1.f:1.f;
    f->uu=swap?s->s_vv:s->s_uu; r->uu=swap?s->s_uu:s->s_vv;
    f->ua=sf*(swap?s->s_va[d]:s->s_ua[d]); r->ua=sr*(swap?s->s_ub[d]:s->s_vb[d]);
    f->aa=s->s_aa[d]; r->aa=s->s_bb[d];
}
static int32_t permille(float x) { return (int32_t)(1000.f*x+(x<0?-.5f:.5f)); }
/* Mean squared rate residual of one axis at its least-squares scale
 * (ArduPilot calc_mean_squared_residuals: (flow x scale - body)^2, here
 * weighted by window length^2), and the relative standard error of the scale. */
static float air_fitness(const struct air_axis *x,float s_tt)
{
    const float residual=x->aa*(x->aa*x->uu/(x->ua*x->ua)-1.f);
    return s_tt>0.f ? (residual>0.f?residual:0.f)/s_tt : -1.f;
}
static float air_se(const struct air_axis *x,uint32_t n)
{
    if(n<3u) return -1.f;
    const float var=(x->uu-x->ua*x->ua/x->aa)/(float)(n-1u);
    return var>0.f ? stage_sqrt(var)*stage_sqrt(x->aa)/x->ua : 0.f;
}

bool stage_cal_air_result(const struct stage_flow_air *a,struct stage_cal_air_fit *out)
{
    const struct stage_flow_air_sums *s=&a->all;
    if(s->pairs<3u) return false;
    float best=-1.f; int best_map=-1; unsigned best_delay=0;
    for(unsigned d=0;d<CAL_ROT_DELAYS;d++) {
        if(s->s_aa[d]+s->s_bb[d]<=0.f) continue;
        for(int map=0;map<8;map++) {
            struct air_axis f,r; air_terms(s,map,d,&f,&r);
            if(f.uu<=0.f || r.uu<=0.f || f.ua<=0.f || r.ua<=0.f) continue;
            const float explained=(f.ua*f.ua/f.uu+r.ua*r.ua/r.uu)/(f.aa+r.aa);
            if(explained>best) { best=explained; best_map=map; best_delay=d; }
        }
    }
    if(best_map<0) return false;
    struct air_axis f,r; air_terms(s,best_map,best_delay,&f,&r);
    const float forward=f.aa/f.ua, right=r.aa/r.ua;
    *out=(struct stage_cal_air_fit){.map=best_map,.scale_micro=(int32_t)(1.e6f*forward+.5f),
        .fit_permille=permille(best),.delay_ms=(int32_t)(best_delay*CAL_ROT_DELAY_STEP),.right_permille=permille(right/forward),
        .split_permille=-1,.split_right_permille=-1};
    const float fa=air_fitness(&f,s->s_tt), fb=air_fitness(&r,s->s_tt);
    out->fitness_a=fa<0.f?-1:permille(fa); out->fitness_b=fb<0.f?-1:permille(fb);
    const float ea=air_se(&f,s->pairs), eb=air_se(&r,s->pairs);
    out->se_permille=ea<0.f || eb<0.f ? -1 : permille(ea>eb?ea:eb);
    /* The two halves (alternate 2 s blocks) at the same map and delay. */
    float half_f[2], half_r[2]; bool halves=true;
    for(unsigned h=0;h<2u;h++) {
        struct air_axis hf,hr; air_terms(&a->half[h],best_map,best_delay,&hf,&hr);
        if(a->half[h].pairs<CAL_AIR_MIN_ACTIVE/2u || hf.ua<=0.f || hr.ua<=0.f) { halves=false; break; }
        half_f[h]=hf.aa/hf.ua; half_r[h]=(hr.aa/hr.ua)/half_f[h];
    }
    if(halves) {
        const float df=half_f[0]-half_f[1], dr=half_r[0]-half_r[1];
        out->split_permille=permille((df<0.f?-df:df)/(.5f*(half_f[0]+half_f[1])));
        out->split_right_permille=permille((dr<0.f?-dr:dr)/(.5f*(half_r[0]+half_r[1])));
    }
    out->trans_permille=a->rot_e>0.f ? permille(stage_sqrt(a->trans_e/a->rot_e)) : -1;
    return true;
}

void stage_cal_air_drain(struct stage_flow_air *a)
{
    const uint8_t n=a->pending_n;
    a->pending_n=0;
    for(unsigned i=0;i<n;i++) stage_cal_air_window(a,&a->pending[i],a->pending_ms[i]);
}

unsigned stage_cal_air_finish(struct stage_flow_air *a)
{
    stage_cal_air_drain(a);
    if(a->state!=CAL_RUNNING) return a->state;
    struct stage_cal_air_fit fit;
    if(a->active_a>=CAL_AIR_MIN_ACTIVE && a->active_b>=CAL_AIR_MIN_ACTIVE && stage_cal_air_result(a,&fit)) {
        a->state=CAL_READY; a->reason=CAL_OK;
    } else a->reason=CAL_TOO_SHORT; /* keeps collecting: a disturbance pauses, it never voids */
    return a->state;
}
