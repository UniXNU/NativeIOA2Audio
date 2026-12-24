// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-C, zero-XNU-header helpers shared by NativeIOA2Audio.cpp and host unit tests.
#ifndef NATIVE_IOA2_CORE_H
#define NATIVE_IOA2_CORE_H

#include "NativeIOA2Audio.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct NativeIOA2Timebase {
    uint64_t ticks_num;
    uint64_t ticks_den;
};

struct NativeIOA2Slew {
    uint32_t enabled;
    uint32_t cum_extra[3];
};

struct NativeIOA2ClockState {
    uint64_t anchor_host;
    uint64_t wrap_count;
    uint64_t last_status_host;
    uint64_t prev_dma_frames;
    uint64_t prev_dma_host;
    uint64_t last_dma_host;
    bool dma_active;
    uint64_t dma_raw_base;
    uint64_t dma_eff_base;
    bool dma_needs_resync;
};

struct NativeIOA2ActuatorState {
    uint64_t read_pos;
    uint32_t bucket_frames;
    uint32_t bucket_peak;
    bool trailing;
};

struct NativeIOA2PublishState {
    bool audio_published;
    bool actuator_published;
    bool ahs_notifier_published;
    uint32_t audio_endpoint_mask;
};

struct NativeIOA2ActuatorPublishPlan {
    bool create_actuator;
    bool create_ahs_notifier;
};

struct NativeIOA2AudioPublishPlan {
    bool already_published;
    uint32_t create_audio_mask;
    bool create_actuator;
    bool create_ahs_notifier;
    bool preserve_existing_actuator;
};

// Normalizes and validates caller config into *out. Returns false on invalid parameters.
bool native_ioa2_config_normalize(const struct NativeIOA2Config *in,
                                  struct NativeIOA2Config *out);

// Normalizes and validates standalone Actuator publish config into *out.
// Requires in != NULL, in->enable_actuator == true, and in->actuator_ops->start != NULL.
bool native_ioa2_actuator_config_normalize(const struct NativeIOA2Config *in,
                                           struct NativeIOA2Config *out);

// Builds a normalized standalone Actuator config from explicit ops/flags/manufacturer.
bool native_ioa2_actuator_config_from_ops(const struct NativeIOA2ActuatorOps *ops,
                                          bool publish_ahs_ready,
                                          const char *manufacturer,
                                          struct NativeIOA2Config *out);

// Lifecycle planning helpers shared by NativeIOA2Audio.cpp and host unit tests to
// guarantee consistent early-before-audio, late-after-audio, and single-call publish orders.
void native_ioa2_publish_state_reset(struct NativeIOA2PublishState *st);

bool native_ioa2_publish_plan_actuator(const struct NativeIOA2PublishState *st,
                                       bool publish_ahs_ready,
                                       struct NativeIOA2ActuatorPublishPlan *plan);

void native_ioa2_publish_commit_actuator(struct NativeIOA2PublishState *st,
                                         bool actuator_created,
                                         bool ahs_created);

bool native_ioa2_publish_plan_audio(const struct NativeIOA2PublishState *st,
                                    const struct NativeIOA2Config *resolved,
                                    struct NativeIOA2AudioPublishPlan *plan);

void native_ioa2_publish_commit_audio(struct NativeIOA2PublishState *st,
                                      uint32_t created_audio_mask,
                                      bool actuator_created,
                                      bool ahs_created);

bool native_ioa2_publish_is_tick_active(const struct NativeIOA2PublishState *st,
                                        bool withdrawn);

// Computes GCD-reduced ticks/frame rational ratio from mach_timebase_info numer/denom.
bool native_ioa2_timebase_init(uint32_t rate_hz, uint32_t tb_numer, uint32_t tb_denom,
                               struct NativeIOA2Timebase *out);

uint64_t native_ioa2_ticks_to_frames(uint64_t ticks, const struct NativeIOA2Timebase *tb);
uint64_t native_ioa2_frames_to_ticks(uint64_t frames, const struct NativeIOA2Timebase *tb);

uint64_t native_ioa2_slew_target_hw_frames(uint64_t wrap, const struct NativeIOA2Slew *slew);
uint64_t native_ioa2_slew_hw_to_sample_frames(uint64_t hw_frames,
                                               const struct NativeIOA2Slew *slew);

void native_ioa2_clock_reset(struct NativeIOA2ClockState *st, uint64_t now_host);

// Re-anchors raw hardware DMA frames against the current wrap_count/last_status_host
// (using wall-clock elapsed frames when tb is non-null, or clamping up to cur_wrap_hw
// when tb is null) so DMA ZTS updates resume cleanly after a >250 ms fallback stall or
// DMA counter reset instead of being stranded behind wrap_count.
void native_ioa2_clock_resync_dma(struct NativeIOA2ClockState *st,
                                  const struct NativeIOA2Timebase *tb,
                                  const struct NativeIOA2Slew *slew,
                                  uint64_t dma_frames, uint64_t now_host);

// Returns true when a new zero-timestamp should be published to IOAudio2EngineStatus.
bool native_ioa2_clock_on_dma(struct NativeIOA2ClockState *st,
                              const struct NativeIOA2Slew *slew,
                              uint64_t dma_frames, uint64_t now_host,
                              uint64_t *out_sample_time, uint64_t *out_host_time);

// Same as native_ioa2_clock_on_dma(), clamping wrap host-time jitter to +/-0.2%
// (+/-2000 ppm) around expected_host when tb is non-null to prevent CoreAudio
// TimeStampOutOfLine dropouts under GLINK/scheduler latency spikes.
bool native_ioa2_clock_on_dma_clamped(struct NativeIOA2ClockState *st,
                                      const struct NativeIOA2Timebase *tb,
                                      const struct NativeIOA2Slew *slew,
                                      uint64_t dma_frames, uint64_t now_host,
                                      uint64_t *out_sample_time, uint64_t *out_host_time);

// Returns true when the fallback (non-DMA / idle DMA) timer crosses a wrap boundary.
bool native_ioa2_clock_tick(struct NativeIOA2ClockState *st,
                            const struct NativeIOA2Timebase *tb,
                            const struct NativeIOA2Slew *slew,
                            uint64_t now_host,
                            uint64_t *out_sample_time, uint64_t *out_host_time);

void native_ioa2_actuator_reset(struct NativeIOA2ActuatorState *st);

// Drains mono int16 samples from ring[0..ring_frames-1] up to target_pos, clearing
// consumed slots and extracting 7-bit peak envelopes (0..127) per bucket.
// Returns the number of bytes written to emit_buf (<= emit_cap).
uint32_t native_ioa2_actuator_consume(struct NativeIOA2ActuatorState *st,
                                      int16_t *ring, uint32_t ring_frames,
                                      uint64_t target_pos,
                                      uint32_t bucket_len, uint32_t noise_floor,
                                      uint8_t *emit_buf, uint32_t emit_cap,
                                      uint32_t *out_envelopes,
                                      uint32_t *out_max_peak);

#ifdef __cplusplus
}
#endif

#endif // NATIVE_IOA2_CORE_H
