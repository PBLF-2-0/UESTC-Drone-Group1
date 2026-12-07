#include "stage_flow_diag.h"
#include "flow_quality.h"
#include "mtf02.h"
#include <stddef.h>

volatile struct stage_flow_diag g_stage_flow_diag;
static uint32_t last_seq, last_imu_ms;
static bool have_sequence, waiting_recovery;
_Static_assert(offsetof(struct stage_flow_diag,accepted_frames)==18u*4u,"debug snapshot compatibility");

void stage_diag_imu_loss(uint32_t now)
{
    ++g_stage_flow_diag.imu_losses;
    ++g_stage_flow_diag.losses;
    waiting_recovery=true;
    g_stage_flow_diag.last_cause=FLOW_DIAG_IMU;
    g_stage_flow_diag.last_ms=now;
    g_stage_flow_diag.last_quality=0;
    g_stage_flow_diag.last_seq_step=0;
    g_stage_flow_diag.last_flow_age_ms=-1;
    g_stage_flow_diag.last_range_age_ms=-1;
    g_stage_flow_diag.last_flow_dt_ms=0;
    g_stage_flow_diag.last_gyro_window_ms=0;
    g_stage_flow_diag.last_accepted_age_ms=now-g_stage_flow_diag.accepted_ms;
    g_stage_flow_diag.last_decision=STAGE_FLOW_NONE;
    g_stage_flow_diag.last_queue_fault=0;
}

void stage_diag_capture(const struct stage_observation *o,const struct stage_input *in,
                        bool was_valid,uint32_t prior_flow_ms,float gyro_window,
                        uint32_t accepted_ms,unsigned decision,unsigned queue_fault)
{
    const uint32_t now=in->imu_ms;
    if(now!=last_imu_ms || !g_stage_flow_diag.estimates) ++g_stage_flow_diag.estimates;
    if(now-last_imu_ms>150u || !o->have_flow_sequence) have_sequence=false;
    last_imu_ms=now;
    const bool seen=have_sequence;
    const uint32_t step=seen?o->flow_sequence-last_seq:0;
    const bool fresh=o->have_flow_sequence && o->flow_sequence && (!seen || step!=0);
    const int32_t fa=(int32_t)(now-o->flow_ms), ra=(int32_t)(now-o->range_ms);
    const uint32_t dt=o->flow_ms-prior_flow_ms;
    /* The pre-fix gate compared this gyro window to [0.5,1.5] * flow dt.
     * Keep it as evidence only; the control estimator owns sample acceptance. */
    const uint32_t window=(uint32_t)(1000.f*gyro_window+.5f);
    const bool mismatch=fresh && was_valid && dt && dt<=150u &&
        (gyro_window<.0005f*dt || gyro_window>.0015f*dt);
    uint32_t cause=0;
    if(in->xy_ok && (!g_stage_flow_diag.accepted_frames || accepted_ms!=g_stage_flow_diag.accepted_ms)) {
        ++g_stage_flow_diag.accepted_frames; g_stage_flow_diag.accepted_ms=accepted_ms;
    }
    if(queue_fault&MTF_NAV_UART) ++g_stage_flow_diag.uart_faults;
    if(queue_fault&MTF_NAV_CRC) ++g_stage_flow_diag.crc_faults;
    if(queue_fault&MTF_NAV_OVERFLOW) ++g_stage_flow_diag.queue_overflows;
    if(fresh) {
        if(decision<10u) ++g_stage_flow_diag.frame_decisions[decision];
        ++g_stage_flow_diag.frames;
        if(!flow_quality_usable(o->flow_quality)) ++g_stage_flow_diag.weak_frames;
        if(seen && step>1u && step<0x80000000u) g_stage_flow_diag.missed_frames+=step-1u;
        if(mismatch) ++g_stage_flow_diag.phase_mismatches;
    }
    if(o->have_flow_sequence && o->flow_sequence) { last_seq=o->flow_sequence; have_sequence=true; }
    if(fa>150) { ++g_stage_flow_diag.stale_reads; cause|=FLOW_DIAG_STALE; }
    if(!in->height_ok) { ++g_stage_flow_diag.bad_height_reads; cause|=FLOW_DIAG_HEIGHT; }
    if(!flow_quality_usable(o->flow_quality)) cause|=FLOW_DIAG_WEAK;
    if(!o->flow_valid) cause|=FLOW_DIAG_STATUS;
    if(seen && step>1u) cause|=FLOW_DIAG_SKIP;
    if(mismatch) cause|=FLOW_DIAG_PHASE;
    if(in->xy_ok && waiting_recovery) { ++g_stage_flow_diag.recoveries; waiting_recovery=false; }
    if(!was_valid || in->xy_ok) return;
    ++g_stage_flow_diag.losses; waiting_recovery=true;
    const uint32_t good_age=now-g_stage_flow_diag.accepted_ms;
    if(good_age>150u) cause|=FLOW_DIAG_ESTIMATE_EXPIRED;
    if(queue_fault) cause|=FLOW_DIAG_QUEUE;
    g_stage_flow_diag.last_accepted_age_ms=good_age;
    g_stage_flow_diag.last_decision=decision;
    g_stage_flow_diag.last_queue_fault=queue_fault;
    g_stage_flow_diag.last_cause=cause?cause:FLOW_DIAG_OTHER;
    g_stage_flow_diag.last_ms=now;
    g_stage_flow_diag.last_quality=o->flow_quality;
    g_stage_flow_diag.last_seq_step=step;
    g_stage_flow_diag.last_flow_age_ms=fa;
    g_stage_flow_diag.last_range_age_ms=ra;
    g_stage_flow_diag.last_flow_dt_ms=dt;
    g_stage_flow_diag.last_gyro_window_ms=window;
}
