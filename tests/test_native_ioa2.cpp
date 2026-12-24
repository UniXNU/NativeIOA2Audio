// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests exercising the production NativeIOA2Core.c implementation directly:
// volume curve, timebase ratio & overflow-safe scaling, ZTS slew, DMA/fallback clock,
// actuator envelope extraction, and config normalization (zero XNU/board headers).

#include "NativeIOA2Audio.h"
#include "NativeIOA2Core.h"

#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

extern "C" int native_ioa2_c11_header_check(void);

namespace {

int dummy_actuator_start(void *) { return 0; }
void dummy_endpoint_active(void *ctx, uint32_t ep_mask, bool running) {
    auto *last = static_cast<uint32_t *>(ctx);
    *last = ep_mask | (running ? 0x80000000u : 0u);
}

struct MockActuator {
    int starts = 0;
    int resets = 0;
    int cancels = 0;
    int start_rc = 0;
    std::vector<uint8_t> samples;
};

int mock_start(void *ctx) {
    auto *m = static_cast<MockActuator *>(ctx);
    ++m->starts;
    return m->start_rc;
}
void mock_reset(void *ctx) { ++static_cast<MockActuator *>(ctx)->resets; }
void mock_enqueue(void *ctx, uint8_t amp) { static_cast<MockActuator *>(ctx)->samples.push_back(amp); }
void mock_cancel(void *ctx) { ++static_cast<MockActuator *>(ctx)->cancels; }

void test_volume_curve() {
    assert(native_ioa2_volume_q15(0) == 0u);
    assert(native_ioa2_volume_q15(100) == 32768u);
    assert(native_ioa2_volume_q15(101) == 32768u);
    assert(native_ioa2_volume_q15(UINT32_MAX) == 32768u);
    for (uint32_t v = 1; v <= 100; ++v) {
        assert(native_ioa2_volume_q15(v) > native_ioa2_volume_q15(v - 1));
        const double expected = std::pow(10.0, (-36.0 + 0.36 * v) / 20.0) * 32768.0;
        const double actual = static_cast<double>(native_ioa2_volume_q15(v));
        assert(std::fabs(actual - expected) <= 2.0);
    }
}

void test_timebase_and_muldiv() {
    NativeIOA2Timebase tb = {};
    assert(!native_ioa2_timebase_init(0, 625, 12, &tb));
    assert(!native_ioa2_timebase_init(48000, 0, 12, &tb));
    assert(!native_ioa2_timebase_init(48000, 625, 0, &tb));
    assert(!native_ioa2_timebase_init(48000, 625, 12, nullptr));
    assert(native_ioa2_ticks_to_frames(1000, nullptr) == 0u);
    assert(native_ioa2_frames_to_ticks(1000, nullptr) == 0u);

    // 19.2 MHz (numer=625, denom=12 -> exact 400/1 ticks/frame @ 48 kHz)
    assert(native_ioa2_timebase_init(NATIVE_IOA2_RATE, 625, 12, &tb));
    assert(tb.ticks_num == 400u && tb.ticks_den == 1u);
    for (uint64_t wrap = 0; wrap <= 10000; ++wrap) {
        const uint64_t st = wrap * NATIVE_IOA2_RING_FRAMES;
        const uint64_t t = native_ioa2_frames_to_ticks(st, &tb);
        assert(t == st * 400u);
        assert(native_ioa2_ticks_to_frames(t, &tb) == st);
    }

    // 24.0 MHz (numer=125, denom=3 -> exact 500/1 ticks/frame @ 48 kHz)
    NativeIOA2Timebase tb24 = {};
    assert(native_ioa2_timebase_init(NATIVE_IOA2_RATE, 125, 3, &tb24));
    assert(tb24.ticks_num == 500u && tb24.ticks_den == 1u);
    for (uint64_t wrap = 0; wrap <= 10000; ++wrap) {
        const uint64_t st = wrap * NATIVE_IOA2_RING_FRAMES;
        const uint64_t t = native_ioa2_frames_to_ticks(st, &tb24);
        assert(t == st * 500u);
        assert(native_ioa2_ticks_to_frames(t, &tb24) == st);
    }

    // Force overflow-safe 128-bit-free muldiv64_floor fallback path (r * den > UINT64_MAX)
    NativeIOA2Timebase big = { (UINT64_C(1) << 61) + 17u, (UINT64_C(1) << 40) + 3u };
    const uint64_t samples[] = {
        0u, 1u, (UINT64_C(1) << 30) + 99u, (UINT64_C(1) << 60) + 123456789u,
        (UINT64_C(1) << 61) + 16u, (UINT64_C(1) << 62) + 555u,
    };
    for (uint64_t x : samples) {
        const uint64_t got = native_ioa2_ticks_to_frames(x, &big);
        const uint64_t ref = static_cast<uint64_t>(((__uint128_t)x * big.ticks_den) / big.ticks_num);
        assert(got == ref);
    }
}

void test_slew_math() {
    const uint64_t R = NATIVE_IOA2_RING_FRAMES;
    NativeIOA2Slew off = { 0u, { 716u, 1126u, 1280u } };
    for (uint64_t w = 0; w <= 8; ++w) {
        assert(native_ioa2_slew_target_hw_frames(w, nullptr) == w * R);
        assert(native_ioa2_slew_target_hw_frames(w, &off) == w * R);
        assert(native_ioa2_slew_hw_to_sample_frames(w * R + 123u, &off) == w * R + 123u);
    }

    NativeIOA2Config cfg = {};
    native_ioa2_config_init_defaults(&cfg);
    native_ioa2_config_set_slew_19_2mhz(&cfg);
    NativeIOA2Slew on = {
        cfg.enable_zts_slew,
        { cfg.zts_slew_cum_extra[0], cfg.zts_slew_cum_extra[1], cfg.zts_slew_cum_extra[2] },
    };
    const uint64_t e0 = (70u * R + 200u) / 400u;
    const uint64_t e1 = e0 + (40u * R + 200u) / 400u;
    const uint64_t e2 = e1 + (15u * R + 200u) / 400u;
    assert(native_ioa2_slew_target_hw_frames(0, &on) == 0u);
    assert(native_ioa2_slew_target_hw_frames(1, &on) == R + e0);
    assert(native_ioa2_slew_target_hw_frames(2, &on) == 2u * R + e1);
    assert(native_ioa2_slew_target_hw_frames(3, &on) == 3u * R + e2);
    assert(native_ioa2_slew_target_hw_frames(4, &on) == 4u * R + e2);
    assert(native_ioa2_slew_target_hw_frames(100, &on) == 100u * R + e2);
    // Verify 470 -> 440 -> 415 -> 400 ticks/frame slew curve at 19.2 MHz / 48 kHz
    const double tpf1 = static_cast<double>(R + e0) * 400.0 / static_cast<double>(R);
    const double tpf2 = static_cast<double>(R + (e1 - e0)) * 400.0 / static_cast<double>(R);
    const double tpf3 = static_cast<double>(R + (e2 - e1)) * 400.0 / static_cast<double>(R);
    assert(std::fabs(tpf1 - 470.0) < 0.2);
    assert(std::fabs(tpf2 - 440.0) < 0.2);
    assert(std::fabs(tpf3 - 415.0) < 0.2);

    // Exact inverse at every wrap boundary and monotonic across [0, 5*R]
    for (uint64_t w = 0; w <= 10; ++w) {
        const uint64_t hw = native_ioa2_slew_target_hw_frames(w, &on);
        assert(native_ioa2_slew_hw_to_sample_frames(hw, &on) == w * R);
    }
    uint64_t prev = 0;
    for (uint64_t hw = 0; hw <= 5u * R; ++hw) {
        const uint64_t cur = native_ioa2_slew_hw_to_sample_frames(hw, &on);
        assert(cur >= prev);
        prev = cur;
    }
}

void test_clock_dma_and_fallback() {
    const uint64_t R = NATIVE_IOA2_RING_FRAMES;
    NativeIOA2Timebase tb = {};
    assert(native_ioa2_timebase_init(NATIVE_IOA2_RATE, 625, 12, &tb)); // 400 ticks/frame
    NativeIOA2Slew slew = { 0u, { 0u, 0u, 0u } };
    NativeIOA2ClockState ck = {};
    uint64_t st = 0, ht = 0;

    native_ioa2_clock_reset(&ck, 1000000u);
    // Before wrap 1: fallback tick does not emit
    assert(!native_ioa2_clock_tick(&ck, &tb, &slew, 1000000u + (R - 1u) * 400u, &st, &ht));
    // Exact wrap 1 via fallback tick (no DMA yet)
    assert(native_ioa2_clock_tick(&ck, &tb, &slew, 1000000u + R * 400u + 50u, &st, &ht));
    assert(st == R);
    assert(ht == 1000000u + R * 400u);

    // DMA first sample activates DMA without emitting
    const uint64_t f_dma0 = 2u * R - 192u;
    const uint64_t t_dma0 = 1000000u + f_dma0 * 400u;
    assert(!native_ioa2_clock_on_dma(&ck, &slew, f_dma0, t_dma0, &st, &ht));
    assert(ck.dma_active);

    // Fallback tick suppressed while DMA active within 250 ms (12000 frames)
    assert(!native_ioa2_clock_tick(&ck, &tb, &slew, t_dma0 + 11999u * 400u, &st, &ht));

    // DMA crosses wrap 2 (2*R) halfway between 2*R - 192 and 2*R + 192
    const uint64_t t_dma1 = t_dma0 + 384u * 400u;
    assert(native_ioa2_clock_on_dma(&ck, &slew, 2u * R + 192u, t_dma1, &st, &ht));
    assert(st == 2u * R);
    assert(ht == t_dma0 + 192u * 400u);

    // Cross wrap 3 right at t_dma2, then cross wrap 4 at the exact same timestamp:
    // strictly monotonic host time must bump by +1 tick.
    const uint64_t t_dma2 = t_dma1 + (R - 192u) * 400u;
    assert(native_ioa2_clock_on_dma(&ck, &slew, 3u * R, t_dma2, &st, &ht));
    assert(st == 3u * R && ht == t_dma2);
    assert(native_ioa2_clock_on_dma(&ck, &slew, 4u * R, t_dma2, &st, &ht));
    assert(st == 4u * R && ht == t_dma2 + 1u);

    // Backwards DMA counter resets latch without emitting
    assert(!native_ioa2_clock_on_dma(&ck, &slew, 100u, ht + 100u, &st, &ht));

    // After >= 250 ms DMA idle, fallback tick resumes and catches up multi-wrap
    const uint64_t idle_frames = (3u * R > 12000u) ? (3u * R) : 12000u;
    const uint64_t t_idle = ht + idle_frames * 400u + 1000u;
    assert(native_ioa2_clock_tick(&ck, &tb, &slew, t_idle, &st, &ht));
    assert(st >= 5u * R);
    assert(ht <= t_idle);
}

void test_actuator_consume() {
    static int16_t ring[NATIVE_IOA2_RING_FRAMES];
    std::memset(ring, 0, sizeof(ring));
    NativeIOA2ActuatorState act = {};
    native_ioa2_actuator_reset(&act);
    uint8_t emit[16] = {};
    uint32_t env = 0, peak = 0;

    // 1. Sub-noise-floor (127) stays silent, zero trailing emit
    for (uint32_t i = 0; i < 369; ++i) ring[i] = 127;
    assert(native_ioa2_actuator_consume(&act, ring, NATIVE_IOA2_RING_FRAMES, 369, 369, 128, emit, 16, &env, &peak) == 0u);
    assert(env == 0u && peak == 127u && ring[0] == 0 && ring[368] == 0);

    // 2. Threshold (128) emits 1, then silence emits single trailing 0, next silence emits nothing
    ring[369 + 10] = 128;
    assert(native_ioa2_actuator_consume(&act, ring, NATIVE_IOA2_RING_FRAMES, 369 * 3, 369, 128, emit, 16, &env, &peak) == 2u);
    assert(emit[0] == 1u && emit[1] == 0u && env == 1u && peak == 128u);
    assert(native_ioa2_actuator_consume(&act, ring, NATIVE_IOA2_RING_FRAMES, 369 * 4, 369, 128, emit, 16, &env, &peak) == 0u);

    // 3. INT16_MIN (-32768) must not trigger signed overflow and clamps to 127
    ring[(369 * 4 + 5) & (NATIVE_IOA2_RING_FRAMES - 1u)] = std::numeric_limits<int16_t>::min();
    assert(native_ioa2_actuator_consume(&act, ring, NATIVE_IOA2_RING_FRAMES, 369 * 5, 369, 128, emit, 16, &env, &peak) == 1u);
    assert(emit[0] == 127u && env == 1u && peak == 32768u);

    // 4. Overrun catch-up (> RING_FRAMES ahead) skips stale frames and resets partial bucket cleanly
    act.bucket_frames = 50;
    act.bucket_peak = 999;
    ring[0] = 32767;
    const uint64_t jump = act.read_pos + NATIVE_IOA2_RING_FRAMES + 100u;
    const uint32_t n = native_ioa2_actuator_consume(&act, ring, NATIVE_IOA2_RING_FRAMES, jump, 256, 128, emit, 4, &env, &peak);
    assert(n <= 4u);
    assert(act.read_pos == jump);

    // 5. Invalid ring_frames (non-power-of-two) and zero bucket_len are safely ignored
    assert(native_ioa2_actuator_consume(&act, ring, 3000, jump + 10, 256, 128, emit, 4, &env, &peak) == 0u);
    assert(native_ioa2_actuator_consume(&act, ring, NATIVE_IOA2_RING_FRAMES, jump + 10, 0, 128, emit, 4, &env, &peak) == 0u);

    // 6. Optional mock actuator ops dispatch
    MockActuator mock = {};
    NativeIOA2ActuatorOps ops = { &mock, mock_start, mock_reset, mock_enqueue, mock_cancel };
    assert(ops.start(ops.ctx) == 0 && mock.starts == 1);
    ops.reset_cancel(ops.ctx);
    ops.enqueue_sample(ops.ctx, 64u);
    ops.cancel(ops.ctx);
    assert(mock.resets == 1 && mock.cancels == 1 && mock.samples.size() == 1 && mock.samples[0] == 64u);
}

void test_config_normalization() {
    NativeIOA2Config out = {};
    assert(!native_ioa2_config_normalize(nullptr, nullptr));
    assert(native_ioa2_config_normalize(nullptr, &out));
    assert(out.endpoint_mask == NATIVE_IOA2_EP_ALL);
    assert(out.initial_route == NATIVE_IOA2_ROUTE_SPEAKER);
    assert(out.speaker_channels == 2u && out.receiver_channels == 1u && out.mic_channels == 1u);
    assert(!out.enable_actuator && out.actuator_ops == nullptr);
    assert(out.enable_zts_slew == 0u);
    assert(std::strcmp(out.manufacturer, "Apple") == 0);

    // Tablet-style speaker + mic only, invalid initial_route=RECEIVER falls back to SPEAKER
    NativeIOA2Config tab = {};
    tab.endpoint_mask = NATIVE_IOA2_EP_SPEAKER | NATIVE_IOA2_EP_MIC;
    tab.initial_route = NATIVE_IOA2_ROUTE_RECEIVER;
    tab.speaker_channels = 4u;
    assert(native_ioa2_config_normalize(&tab, &out));
    assert(out.initial_route == NATIVE_IOA2_ROUTE_SPEAKER);
    assert(out.speaker_channels == 4u);

    // Mic-only gives initial_route=NONE
    NativeIOA2Config mic_only = {};
    mic_only.endpoint_mask = NATIVE_IOA2_EP_MIC;
    assert(native_ioa2_config_normalize(&mic_only, &out));
    assert(out.initial_route == NATIVE_IOA2_ROUTE_NONE);

    // enable_actuator without ops safely disables actuator
    NativeIOA2Config no_ops = {};
    no_ops.enable_actuator = true;
    assert(native_ioa2_config_normalize(&no_ops, &out));
    assert(!out.enable_actuator && out.actuator_ops == nullptr);

    // enable_actuator with ops->start enabled + board endpoint callback & V57AP AHS ready flag
    uint32_t ep_seen = 0u;
    NativeIOA2ActuatorOps ops = { nullptr, dummy_actuator_start, nullptr, nullptr, nullptr };
    NativeIOA2Config with_ops = {};
    with_ops.enable_actuator = true;
    with_ops.actuator_ops = &ops;
    with_ops.on_endpoint_active = dummy_endpoint_active;
    with_ops.on_endpoint_active_ctx = &ep_seen;
    with_ops.publish_ahs_ready = true;
    assert(native_ioa2_config_normalize(&with_ops, &out));
    assert(out.enable_actuator && out.actuator_ops == &ops);
    assert(out.on_endpoint_active == dummy_endpoint_active);
    assert(out.on_endpoint_active_ctx == &ep_seen);
    assert(out.publish_ahs_ready);
    out.on_endpoint_active(out.on_endpoint_active_ctx, NATIVE_IOA2_EP_RECEIVER, true);
    assert(ep_seen == (NATIVE_IOA2_EP_RECEIVER | 0x80000000u));
    out.on_endpoint_active(out.on_endpoint_active_ctx, NATIVE_IOA2_EP_SPEAKER, false);
    assert(ep_seen == NATIVE_IOA2_EP_SPEAKER);

    // Reject invalid endpoint mask bits, excessive channels, non-monotonic slew, huge noise floor
    NativeIOA2Config bad = {};
    bad.endpoint_mask = 0x80u;
    assert(!native_ioa2_config_normalize(&bad, &out));

    bad = {};
    bad.speaker_channels = 9u;
    assert(!native_ioa2_config_normalize(&bad, &out));

    bad = {};
    bad.enable_zts_slew = 1u;
    bad.zts_slew_cum_extra[0] = 500u;
    bad.zts_slew_cum_extra[1] = 400u;
    bad.zts_slew_cum_extra[2] = 600u;
    assert(!native_ioa2_config_normalize(&bad, &out));

    bad = {};
    bad.actuator_noise_floor = 40000u;
    assert(!native_ioa2_config_normalize(&bad, &out));

    // Standalone Actuator config normalization (both ops-based and config-based)
    assert(!native_ioa2_actuator_config_from_ops(nullptr, true, "Apple", &out));
    NativeIOA2ActuatorOps no_start_ops = {};
    assert(!native_ioa2_actuator_config_from_ops(&no_start_ops, true, "Apple", &out));
    assert(!native_ioa2_actuator_config_from_ops(&ops, true, "Apple", nullptr));

    assert(native_ioa2_actuator_config_from_ops(&ops, true, nullptr, &out));
    assert(out.enable_actuator && out.actuator_ops == &ops);
    assert(out.endpoint_mask == NATIVE_IOA2_EP_ACTUATOR);
    assert(out.initial_route == NATIVE_IOA2_ROUTE_NONE);
    assert(out.publish_ahs_ready);
    assert(std::strcmp(out.manufacturer, "Apple") == 0);
    assert(out.actuator_latency_frames == NATIVE_IOA2_DEFAULT_ACTUATOR_LATENCY_FRAMES);
    assert(out.actuator_safety_frames == NATIVE_IOA2_DEFAULT_ACTUATOR_SAFETY_FRAMES);
    assert(out.actuator_bucket_frames == NATIVE_IOA2_DEFAULT_ACTUATOR_BUCKET_FRAMES);
    assert(out.actuator_noise_floor == NATIVE_IOA2_DEFAULT_ACTUATOR_NOISE_FLOOR);

    assert(native_ioa2_actuator_config_from_ops(&ops, false, "Xiaomi", &out));
    assert(!out.publish_ahs_ready && std::strcmp(out.manufacturer, "Xiaomi") == 0);

    NativeIOA2Config custom_act = {};
    custom_act.endpoint_mask = NATIVE_IOA2_EP_ACTUATOR;
    custom_act.enable_actuator = true;
    custom_act.actuator_ops = &ops;
    custom_act.actuator_latency_frames = 300u;
    custom_act.actuator_safety_frames = 192u;
    custom_act.actuator_bucket_frames = 400u;
    custom_act.actuator_noise_floor = 256u;
    custom_act.publish_ahs_ready = true;
    native_ioa2_config_set_slew_19_2mhz(&custom_act);
    assert(native_ioa2_actuator_config_normalize(&custom_act, &out));
    assert(out.actuator_latency_frames == 300u && out.actuator_safety_frames == 192u);
    assert(out.actuator_bucket_frames == 400u && out.actuator_noise_floor == 256u);
    assert(out.enable_zts_slew == 1u && out.publish_ahs_ready);

    // Reject standalone actuator configs missing enable_actuator/ops or with invalid slew/noise_floor
    NativeIOA2Config bad_act = custom_act;
    bad_act.enable_actuator = false;
    assert(!native_ioa2_actuator_config_normalize(&bad_act, &out));
    bad_act = custom_act;
    bad_act.actuator_noise_floor = 40000u;
    assert(!native_ioa2_actuator_config_normalize(&bad_act, &out));
    bad_act = custom_act;
    bad_act.zts_slew_cum_extra[0] = 900u;
    bad_act.zts_slew_cum_extra[1] = 100u;
    assert(!native_ioa2_actuator_config_normalize(&bad_act, &out));
}

void test_publish_orders_and_ahs_notifier() {
    MockActuator mock = {};
    NativeIOA2ActuatorOps ops = { &mock, mock_start, mock_reset, mock_enqueue, mock_cancel };

    // Order 1: Early Actuator + AHSFirmwareReadyNotifier BEFORE audio endpoints (V57AP boot path).
    NativeIOA2PublishState st = {};
    native_ioa2_publish_state_reset(&st);
    assert(!native_ioa2_publish_is_tick_active(&st, false));

    NativeIOA2ActuatorPublishPlan act_plan = {};
    assert(native_ioa2_publish_plan_actuator(&st, true, &act_plan));
    assert(act_plan.create_actuator && act_plan.create_ahs_notifier);
    assert(ops.start(ops.ctx) == 0 && mock.starts == 1);
    native_ioa2_publish_commit_actuator(&st, true, true);
    assert(st.actuator_published && st.ahs_notifier_published && !st.audio_published);
    // Tick loop must already be active for Actuator before Speaker/Receiver/HPMic exist!
    assert(native_ioa2_publish_is_tick_active(&st, false));
    assert(!native_ioa2_publish_is_tick_active(&st, true));

    // Repeated early actuator call is an idempotent no-op (must not recreate Actuator or AHS notifier).
    assert(native_ioa2_publish_plan_actuator(&st, true, &act_plan));
    assert(!act_plan.create_actuator && !act_plan.create_ahs_notifier);

    // Subsequent audio publish preserves existing Actuator & AHSFirmwareReadyNotifier untouched.
    NativeIOA2Config audio_in = {};
    audio_in.endpoint_mask = NATIVE_IOA2_EP_SPEAKER | NATIVE_IOA2_EP_RECEIVER | NATIVE_IOA2_EP_MIC;
    audio_in.enable_actuator = true;
    audio_in.actuator_ops = &ops;
    audio_in.publish_ahs_ready = true;
    NativeIOA2Config audio_cfg = {};
    assert(native_ioa2_config_normalize(&audio_in, &audio_cfg));

    NativeIOA2AudioPublishPlan aud_plan = {};
    assert(native_ioa2_publish_plan_audio(&st, &audio_cfg, &aud_plan));
    assert(!aud_plan.already_published);
    assert(aud_plan.create_audio_mask == NATIVE_IOA2_EP_ALL);
    assert(aud_plan.preserve_existing_actuator);
    assert(!aud_plan.create_actuator);
    assert(!aud_plan.create_ahs_notifier);
    native_ioa2_publish_commit_audio(&st, aud_plan.create_audio_mask, false, false);
    assert(st.audio_published && st.actuator_published && st.ahs_notifier_published);
    assert(mock.starts == 1); // ops.start() was never called a second time

    // Second audio publish call is an idempotent no-op.
    assert(native_ioa2_publish_plan_audio(&st, &audio_cfg, &aud_plan));
    assert(aud_plan.already_published && aud_plan.create_audio_mask == 0u);
    assert(!aud_plan.create_actuator && !aud_plan.create_ahs_notifier);
    assert(aud_plan.preserve_existing_actuator);

    // Order 2: Early Actuator published WITHOUT AHS notifier, then audio requests publish_ahs_ready=true.
    native_ioa2_publish_state_reset(&st);
    assert(native_ioa2_publish_plan_actuator(&st, false, &act_plan));
    assert(act_plan.create_actuator && !act_plan.create_ahs_notifier);
    native_ioa2_publish_commit_actuator(&st, true, false);
    assert(native_ioa2_publish_plan_audio(&st, &audio_cfg, &aud_plan));
    assert(!aud_plan.already_published);
    assert(aud_plan.preserve_existing_actuator);
    assert(!aud_plan.create_actuator);
    assert(aud_plan.create_ahs_notifier); // upgrades existing Actuator with AHSFirmwareReadyNotifier
    native_ioa2_publish_commit_audio(&st, aud_plan.create_audio_mask, false, true);
    assert(st.audio_published && st.actuator_published && st.ahs_notifier_published);

    // Order 3: Audio publishes FIRST while haptics probe is still pending (start fails -19),
    // then haptics finishes later and calls publish_actuator_ops().
    native_ioa2_publish_state_reset(&st);
    mock.start_rc = -19;
    assert(native_ioa2_publish_plan_audio(&st, &audio_cfg, &aud_plan));
    assert(!aud_plan.already_published && !aud_plan.preserve_existing_actuator);
    assert(aud_plan.create_actuator && aud_plan.create_ahs_notifier);
    assert(ops.start(ops.ctx) == -19);
    // Actuator failed -> audio commits without actuator or AHS notifier.
    native_ioa2_publish_commit_audio(&st, aud_plan.create_audio_mask, false, false);
    assert(st.audio_published && !st.actuator_published && !st.ahs_notifier_published);
    assert(native_ioa2_publish_is_tick_active(&st, false));

    // Late haptics probe completes -> standalone actuator publish succeeds and registers AHS notifier.
    mock.start_rc = 0;
    assert(native_ioa2_publish_plan_actuator(&st, true, &act_plan));
    assert(act_plan.create_actuator && act_plan.create_ahs_notifier);
    assert(ops.start(ops.ctx) == 0);
    native_ioa2_publish_commit_actuator(&st, true, true);
    assert(st.audio_published && st.actuator_published && st.ahs_notifier_published);

    // Order 4: Normal single-call backward-compatible publish (no early actuator API used).
    native_ioa2_publish_state_reset(&st);
    assert(native_ioa2_publish_plan_audio(&st, &audio_cfg, &aud_plan));
    assert(!aud_plan.already_published && !aud_plan.preserve_existing_actuator);
    assert(aud_plan.create_audio_mask == NATIVE_IOA2_EP_ALL);
    assert(aud_plan.create_actuator && aud_plan.create_ahs_notifier);
    native_ioa2_publish_commit_audio(&st, aud_plan.create_audio_mask, true, true);
    assert(st.audio_published && st.actuator_published && st.ahs_notifier_published);

    // Order 5: Audio-only board (no actuator, even if publish_ahs_ready were set) skips AHS notifier.
    native_ioa2_publish_state_reset(&st);
    NativeIOA2Config no_act_in = {};
    no_act_in.endpoint_mask = NATIVE_IOA2_EP_SPEAKER | NATIVE_IOA2_EP_MIC;
    no_act_in.publish_ahs_ready = true;
    NativeIOA2Config no_act_cfg = {};
    assert(native_ioa2_config_normalize(&no_act_in, &no_act_cfg));
    assert(native_ioa2_publish_plan_audio(&st, &no_act_cfg, &aud_plan));
    assert(!aud_plan.create_actuator && !aud_plan.create_ahs_notifier);
    assert(aud_plan.create_audio_mask == (NATIVE_IOA2_EP_SPEAKER | NATIVE_IOA2_EP_MIC));

    // Null-guard checks
    assert(!native_ioa2_publish_plan_actuator(nullptr, true, &act_plan));
    assert(!native_ioa2_publish_plan_actuator(&st, true, nullptr));
    assert(!native_ioa2_publish_plan_audio(nullptr, &audio_cfg, &aud_plan));
    assert(!native_ioa2_publish_plan_audio(&st, nullptr, &aud_plan));
    assert(!native_ioa2_publish_plan_audio(&st, &audio_cfg, nullptr));
    assert(!native_ioa2_publish_is_tick_active(nullptr, false));
}

void test_clock_dma_jitter_clamp() {
    // 24 MHz timebase: 500 ticks/frame, R frames = R*500 ticks (+/-0.2% = +/-R ticks).
    const uint64_t R = NATIVE_IOA2_RING_FRAMES;
    NativeIOA2Timebase tb = {};
    assert(native_ioa2_timebase_init(NATIVE_IOA2_RATE, 125u, 3u, &tb));
    const NativeIOA2Slew no_slew = { 0u, { 0u, 0u, 0u } };

    NativeIOA2ClockState st = {};
    const uint64_t t0 = 10000000ULL;
    native_ioa2_clock_reset(&st, t0);

    uint64_t s = 0, h = 0;
    // Prime DMA at frame R - 256 (nominal time t0 + (R - 256)*500).
    assert(!native_ioa2_clock_on_dma_clamped(&st, &tb, &no_slew, R - 256u,
                                            t0 + (R - 256u) * 500ULL, &s, &h));
    // Simulate a +8 ms (+192,000 ticks) GLINK/scheduler spike on wrap 1 (frame R + 224).
    assert(native_ioa2_clock_on_dma_clamped(&st, &tb, &no_slew, R + 224u,
                                            t0 + (R + 224u) * 500ULL + 192000ULL, &s, &h));
    const uint64_t expected_w1 = t0 + R * 500ULL;
    const uint64_t max_delta = (R * 500ULL) / 500u; // R ticks (+/-0.2%)
    assert(s == R);
    assert(h == expected_w1 + max_delta);

    // Small +500 ppm crystal drift (+(R/4) ticks) passes through unclamped.
    const uint64_t w1_host = h;
    const uint64_t drift = R / 4u;
    assert(!native_ioa2_clock_on_dma_clamped(&st, &tb, &no_slew, 2u * R - 512u,
                                             w1_host + (R - 512u) * 500ULL + (drift * 3u) / 4u, &s, &h));
    assert(native_ioa2_clock_on_dma_clamped(&st, &tb, &no_slew, 2u * R,
                                            w1_host + R * 500ULL + drift, &s, &h));
    assert(s == 2u * R);
    assert(h == w1_host + R * 500ULL + drift);
}

void test_clock_stall_dma_resync() {
    const uint64_t R = NATIVE_IOA2_RING_FRAMES;
    // 1. 24 MHz (500 tpf): active DMA -> 500 ms stall -> wall-clock fallback advances wraps
    //    -> DMA resumes with stale frame counter far behind wrap_count -> must resync and emit
    //    the very next wrap on phase (never stranded!).
    NativeIOA2Timebase tb24 = {};
    assert(native_ioa2_timebase_init(NATIVE_IOA2_RATE, 125u, 3u, &tb24));
    const NativeIOA2Slew no_slew = { 0u, { 0u, 0u, 0u } };
    NativeIOA2ClockState st = {};
    const uint64_t t0 = 50000000ULL;
    native_ioa2_clock_reset(&st, t0);

    uint64_t s = 0, h = 0;
    // Prime and advance through wrap 1 via DMA.
    assert(!native_ioa2_clock_on_dma_clamped(&st, &tb24, &no_slew, R - 480u,
                                            t0 + (R - 480u) * 500ULL, &s, &h));
    assert(native_ioa2_clock_on_dma_clamped(&st, &tb24, &no_slew, R + 480u,
                                            t0 + (R + 480u) * 500ULL, &s, &h));
    assert(s == R && h == t0 + R * 500ULL);
    assert(st.wrap_count == 1u);

    // >500 ms (25000 frames) stall with no DMA callbacks -> crosses wraps 2, 3, and 4.
    const uint64_t stall_frames = 25000u;
    const uint64_t t_stall = t0 + (R + 480u + stall_frames) * 500ULL;
    assert(native_ioa2_clock_tick(&st, &tb24, &no_slew, t_stall, &s, &h));
    const uint64_t fallback_wraps = st.wrap_count;
    assert(fallback_wraps >= 4u);
    assert(s == fallback_wraps * R);
    assert(h == t0 + fallback_wraps * R * 500ULL);
    assert(st.dma_needs_resync && !st.dma_active);

    // DMA resumes 480 frames later, still carrying the stale pre-stall counter (R + 960),
    // which is ~24000 frames behind target_hw(fallback_wraps + 1).
    uint64_t raw_dma = R + 960u;
    uint64_t wall_frames = R + 480u + stall_frames + 480u;
    assert(!native_ioa2_clock_on_dma_clamped(&st, &tb24, &no_slew, raw_dma,
                                            t0 + wall_frames * 500ULL, &s, &h));
    assert(st.dma_active && !st.dma_needs_resync);

    // Step DMA in 480-frame (10 ms) periods; must emit wrap (fallback_wraps + 1) on exact phase
    // within <= 1 ring (never waiting 24000+ frames!).
    bool resumed_emit = false;
    for (uint32_t step = 0; step < 32u && !resumed_emit; ++step) {
        raw_dma += 480u;
        wall_frames += 480u;
        if (native_ioa2_clock_on_dma_clamped(&st, &tb24, &no_slew, raw_dma,
                                             t0 + wall_frames * 500ULL, &s, &h)) {
            resumed_emit = true;
            assert(s == (fallback_wraps + 1u) * R);
            assert(h == t0 + (fallback_wraps + 1u) * R * 500ULL);
        }
    }
    assert(resumed_emit);

    // 2. Unclamped legacy path (tb == NULL): stale DMA resumes after fallback and emits after 1 ring.
    NativeIOA2ClockState st_null = {};
    native_ioa2_clock_reset(&st_null, t0);
    assert(native_ioa2_clock_tick(&st_null, &tb24, &no_slew, t0 + (3u * R + 200u) * 500ULL, &s, &h));
    assert(st_null.wrap_count == 3u && st_null.dma_needs_resync);
    // Resume with raw dma_frames = 480 (< 3*R): resync clamps eff_base up to 3*R.
    assert(!native_ioa2_clock_on_dma(&st_null, &no_slew, 480u, t0 + (3u * R + 680u) * 500ULL, &s, &h));
    assert(native_ioa2_clock_on_dma(&st_null, &no_slew, 480u + R, t0 + (4u * R + 680u) * 500ULL, &s, &h));
    assert(s == 4u * R);

    // 3. Explicit native_ioa2_clock_resync_dma() with 19.2 MHz ZTS slew enabled + mid-stream backwards reset.
    NativeIOA2Timebase tb19 = {};
    assert(native_ioa2_timebase_init(NATIVE_IOA2_RATE, 625u, 12u, &tb19)); // 400 tpf
    NativeIOA2Config cfg = {};
    native_ioa2_config_init_defaults(&cfg);
    native_ioa2_config_set_slew_19_2mhz(&cfg);
    const NativeIOA2Slew slew19 = {
        cfg.enable_zts_slew,
        { cfg.zts_slew_cum_extra[0], cfg.zts_slew_cum_extra[1], cfg.zts_slew_cum_extra[2] },
    };
    NativeIOA2ClockState st19 = {};
    native_ioa2_clock_reset(&st19, t0);
    const uint64_t w2_hw = native_ioa2_slew_target_hw_frames(2u, &slew19);
    const uint64_t w3_hw = native_ioa2_slew_target_hw_frames(3u, &slew19);
    assert(native_ioa2_clock_tick(&st19, &tb19, &slew19, t0 + (w2_hw + 500u) * 400ULL, &s, &h));
    assert(st19.wrap_count == 2u && s == 2u * R);
    native_ioa2_clock_resync_dma(&st19, &tb19, &slew19, 100u, t0 + (w2_hw + 500u) * 400ULL);
    assert(st19.dma_active && !st19.dma_needs_resync);
    const uint64_t delta_to_w3 = w3_hw - (w2_hw + 500u);
    assert(native_ioa2_clock_on_dma_clamped(&st19, &tb19, &slew19, 100u + delta_to_w3,
                                            t0 + w3_hw * 400ULL, &s, &h));
    assert(s == 3u * R && h == t0 + w3_hw * 400ULL);

    // Mid-stream backwards DMA reset (without prior stall) re-anchors and emits wrap 4 cleanly.
    const uint64_t w4_hw = native_ioa2_slew_target_hw_frames(4u, &slew19);
    assert(!native_ioa2_clock_on_dma_clamped(&st19, &tb19, &slew19, 50u,
                                            t0 + (w3_hw + 480u) * 400ULL, &s, &h));
    assert(native_ioa2_clock_on_dma_clamped(&st19, &tb19, &slew19, 50u + (w4_hw - w3_hw - 480u),
                                            t0 + w4_hw * 400ULL, &s, &h));
    assert(s == 4u * R && h == t0 + w4_hw * 400ULL);
}

} // namespace

int main() {
    assert(native_ioa2_c11_header_check() == 0);
    test_volume_curve();
    test_timebase_and_muldiv();
    test_slew_math();
    test_clock_dma_and_fallback();
    test_clock_dma_jitter_clamp();
    test_clock_stall_dma_resync();
    test_actuator_consume();
    test_config_normalization();
    test_publish_orders_and_ahs_notifier();
    std::printf("test_native_ioa2: ALL PASSED (ring=%u, rate=%u)\n",
                unsigned(NATIVE_IOA2_RING_FRAMES), unsigned(NATIVE_IOA2_RATE));
    return 0;
}
