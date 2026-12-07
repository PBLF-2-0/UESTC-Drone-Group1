#ifndef STAGE_FLOW_DIAG_H
#define STAGE_FLOW_DIAG_H
#include "stage_control.h"

/* Fixed 32-bit words for a debugger read. First 10 are lifetime counters.
 * A snapshot's causes can overlap; bit meanings are given below. */
struct stage_flow_diag {
    uint32_t estimates, frames, weak_frames, missed_frames, phase_mismatches;
    uint32_t stale_reads, bad_height_reads, losses, recoveries, imu_losses;
    uint32_t last_cause, last_ms, last_quality, last_seq_step;
    int32_t last_flow_age_ms, last_range_age_ms;
    uint32_t last_flow_dt_ms, last_gyro_window_ms;
    /* Words 0..17 keep their previous layout. Words 18..25 distinguish an
     * expired velocity from fresh UART data, followed by decisions on frames. */
    uint32_t accepted_frames, queue_overflows, uart_faults, crc_faults;
    uint32_t accepted_ms, last_accepted_age_ms, last_decision, last_queue_fault;
    uint32_t frame_decisions[10]; /* indexed by STAGE_FLOW_* */
};
enum {
    FLOW_DIAG_WEAK=1, FLOW_DIAG_HEIGHT=2, FLOW_DIAG_STALE=4, FLOW_DIAG_STATUS=8,
    FLOW_DIAG_SKIP=16, FLOW_DIAG_PHASE=32, FLOW_DIAG_IMU=64, FLOW_DIAG_OTHER=128,
    FLOW_DIAG_ESTIMATE_EXPIRED=256, FLOW_DIAG_QUEUE=512
};
extern volatile struct stage_flow_diag g_stage_flow_diag;
void stage_diag_imu_loss(uint32_t now);
void stage_diag_capture(const struct stage_observation *obs,const struct stage_input *in,
                        bool was_valid,uint32_t prior_flow_ms,float gyro_window,
                        uint32_t accepted_ms,unsigned decision,unsigned queue_fault);
#endif
