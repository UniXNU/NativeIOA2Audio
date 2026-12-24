// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-C11 header compatibility check for NativeIOA2Audio.h and NativeIOA2Core.h.
#include "NativeIOA2Audio.h"
#include "NativeIOA2Core.h"

int native_ioa2_c11_header_check(void) {
    struct NativeIOA2Config cfg;
    native_ioa2_config_init_defaults(&cfg);
    if (cfg.initial_route != NATIVE_IOA2_ROUTE_SPEAKER) return 1;
    if (cfg.endpoint_mask != NATIVE_IOA2_EP_ALL) return 2;
    if (cfg.enable_actuator) return 3;
    if (cfg.enable_zts_slew != 0u) return 4;
    if (cfg.on_endpoint_active != NULL || cfg.publish_ahs_ready) return 5;
    if (native_ioa2_volume_q15(0u) != 0u) return 6;
    if (native_ioa2_volume_q15(100u) != 32768u) return 7;
    if (NATIVE_IOA2_RING_FRAMES != 8192u) return 8;
    if (NATIVE_IOA2_RING_PAGE_BYTES != 16384u) return 9;
    // Compile-time C11 prototype verification for early/standalone Actuator APIs (unevaluated sizeof).
    if (sizeof(native_ioa2_audio_publish_actuator_ops(NULL, true, "Apple")) != sizeof(int)) return 10;
    if (sizeof(native_ioa2_audio_publish_actuator(&cfg)) != sizeof(int)) return 11;
    struct NativeIOA2PublishState ps;
    native_ioa2_publish_state_reset(&ps);
    if (native_ioa2_publish_is_tick_active(&ps, false)) return 12;
    return 0;
}
