# NativeIOA2Audio

Pure-kernel `IOAudio2Device` endpoint driver for ARM64e kernels targeting prelinked `com.apple.iokit.IOAudio2Family` (`Speaker`, `Receiver`, `HPMic`, and optional `Actuator`) with zero userspace CoreAudio HAL plugins.

## Structure

- `include/NativeIOA2Audio.h`: Public C/C++ API, lock-free `NativeIOA2SharedState`, standalone early/late Actuator publishing (`native_ioa2_audio_publish_actuator*`), endpoint active callback, and `AHSFirmwareReadyNotifier` `IOService` publishing.
- `include/NativeIOA2Core.h`, `src/NativeIOA2Core.c`: Freestanding C11 core (volume curve, rational timebase, ZTS slew, DMA/fallback clock, actuator envelope extraction, config normalization, publish lifecycle planner).
- `include/OriginalIOAudio2ABI.h`, `src/NativeIOA2Audio.cpp`: Late-bound `IOAudio2Device` subclass and `AHSFirmwareReadyNotifier` `IOService` subclass with 16 KiB page-aligned shared rings.
- `abi/ios27-24A446/IOAudio2Bindings.S`: Thunks for iOS 27.0.1 (`24A446`, base `0xfffffff007004000`, vtable `0xfffffff008272528`).
- `abi/ios27-24A446-v57ap/IOAudio2Bindings.S`: Thunks for iOS 27.0.1 (`24A446` V57AP, base `0xfffffe0007004000`, vtable `0xfffffe00082d4408`).
- `scripts/patch_ioa2_asm.py`: Strips `__mod_init_func`, promotes late MetaClass init, patches 6 placeholder PAC discriminators, and verifies all 197 vtable slots against a decompressed kernelcache.

## Verification

```bash
./scripts/run_host_tests.sh
python3 scripts/patch_ioa2_asm.py --abi ios27-24A446-v57ap --in NativeIOA2Audio.raw.s --out NativeIOA2Audio.s --kernelcache <kernelcache.v57.decompressed>
```
