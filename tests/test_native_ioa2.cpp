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
    assert(native_ioa2_slew_target_hw_frames(0, &on) == 0u);
    assert(native_ioa2_slew_target_hw_frames(1, &on) == R + 716u);
    assert(native_ioa2_slew_target_hw_frames(2, &on) == 2u * R + 1126u);
    assert(native_ioa2_slew_target_hw_frames(3, &on) == 3u * R + 1280u);
    assert(native_ioa2_slew_target_hw_frames(4, &on) == 4u * R + 1280u);
    assert(native_ioa2_slew_target_hw_frames(100, &on) == 100u * R + 1280u);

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
    NativeIOA2Timebase tb = {};
    assert(native_ioa2_timebase_init(NATIVE_IOA2_RATE, 625, 12, &tb)); // 400 ticks/frame
    NativeIOA2Slew slew = { 0u, { 0u, 0u, 0u } };
    NativeIOA2ClockState ck = {};
    uint64_t st = 0, ht = 0;

    native_ioa2_clock_reset(&ck, 1000000u);
    // Before wrap 1: fallback tick does not emit
    assert(!native_ioa2_clock_tick(&ck, &tb, &slew, 1000000u + 4095u * 400u, &st, &ht));
    // Exact wrap 1 via fallback tick (no DMA yet)
    assert(native_ioa2_clock_tick(&ck, &tb, &slew, 1000000u + 4096u * 400u + 50u, &st, &ht));
    assert(st == 4096u);
    assert(ht == 1000000u + 4096u * 400u);

    // DMA first sample activates DMA without emitting
    const uint64_t t_dma0 = 1000000u + 8000u * 400u;
    assert(!native_ioa2_clock_on_dma(&ck, &slew, 8000u, t_dma0, &st, &ht));
    assert(ck.dma_active);

    // Fallback tick suppressed while DMA active within 250 ms (12000 frames)
    assert(!native_ioa2_clock_tick(&ck, &tb, &slew, t_dma0 + 11999u * 400u, &st, &ht));

    // DMA crosses wrap 2 (8192) halfway between 8000 and 8384
    const uint64_t t_dma1 = t_dma0 + 384u * 400u;
    assert(native_ioa2_clock_on_dma(&ck, &slew, 8384u, t_dma1, &st, &ht));
    assert(st == 8192u);
    assert(ht == t_dma0 + 192u * 400u);

    // Cross wrap 3 right at t_dma2, then cross wrap 4 at the exact same timestamp:
    // strictly monotonic host time must bump by +1 tick.
    const uint64_t t_dma2 = t_dma1 + 3904u * 400u;
    assert(native_ioa2_clock_on_dma(&ck, &slew, 12288u, t_dma2, &st, &ht));
    assert(st == 12288u && ht == t_dma2);
    assert(native_ioa2_clock_on_dma(&ck, &slew, 16384u, t_dma2, &st, &ht));
    assert(st == 16384u && ht == t_dma2 + 1u);

    // Backwards DMA counter resets latch without emitting
    assert(!native_ioa2_clock_on_dma(&ck, &slew, 100u, ht + 100u, &st, &ht));

    // After >= 250 ms DMA idle, fallback tick resumes and catches up multi-wrap
    const uint64_t t_idle = ht + 12000u * 400u + 1000u;
    assert(native_ioa2_clock_tick(&ck, &tb, &slew, t_idle, &st, &ht));
    assert(st >= 20480u);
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
}

void test_clock_dma_jitter_clamp() {
    // 24 MHz timebase: 500 ticks/frame, 4096 frames = 2,048,000 ticks (+/-0.2% = +/-4096 ticks).
    NativeIOA2Timebase tb = {};
    assert(native_ioa2_timebase_init(NATIVE_IOA2_RATE, 125u, 3u, &tb));
    const NativeIOA2Slew no_slew = { 0u, { 0u, 0u, 0u } };

    NativeIOA2ClockState st = {};
    const uint64_t t0 = 10000000ULL;
    native_ioa2_clock_reset(&st, t0);

    uint64_t s = 0, h = 0;
    // Prime DMA at frame 3840 (nominal time t0 + 3840*500).
    assert(!native_ioa2_clock_on_dma_clamped(&st, &tb, &no_slew, 3840u, t0 + 3840ULL * 500ULL, &s, &h));
    // Simulate a +8 ms (+192,000 ticks) GLINK/scheduler spike on wrap 1 (frame 4320).
    assert(native_ioa2_clock_on_dma_clamped(&st, &tb, &no_slew, 4320u,
                                            t0 + 4320ULL * 500ULL + 192000ULL, &s, &h));
    const uint64_t expected_w1 = t0 + 4096ULL * 500ULL;
    const uint64_t max_delta = (4096ULL * 500ULL) / 500u; // 4096 ticks
    assert(s == 4096u);
    assert(h == expected_w1 + max_delta);

    // Small +500 ppm crystal drift (+1024 ticks) passes through unclamped.
    const uint64_t w1_host = h;
    assert(!native_ioa2_clock_on_dma_clamped(&st, &tb, &no_slew, 7680u,
                                             w1_host + (7680ULL - 4096ULL) * 500ULL + 800ULL, &s, &h));
    assert(native_ioa2_clock_on_dma_clamped(&st, &tb, &no_slew, 8192u,
                                            w1_host + 4096ULL * 500ULL + 1024ULL, &s, &h));
    assert(s == 8192u);
    assert(h == w1_host + 4096ULL * 500ULL + 1024ULL);
}

} // namespace

int main() {
    assert(native_ioa2_c11_header_check() == 0);
    test_volume_curve();
    test_timebase_and_muldiv();
    test_slew_math();
    test_clock_dma_and_fallback();
    test_clock_dma_jitter_clamp();
    test_actuator_consume();
    test_config_normalization();
    std::printf("test_native_ioa2: ALL PASSED (ring=%u, rate=%u)\n",
                unsigned(NATIVE_IOA2_RING_FRAMES), unsigned(NATIVE_IOA2_RATE));
    return 0;
}
