// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-kernel IOAudio2Device endpoints ("Speaker", "Receiver", "HPMic", optional "Actuator")
// for UniXNU ARM64 platforms targeting iOS 27.0.1 (24A446) com.apple.iokit.IOAudio2Family.
//
// Subclasses stock prelinked IOAudio2Device via late OSMetaClass registration so stock
// audiomxd (HALS_IOA2Manager) discovers and drives endpoints directly with zero userspace
// HAL plugins. Board-specific configuration, PCM backend transport, and optional haptic
// actuator sinks are supplied through NativeIOA2Config / NativeIOA2ActuatorOps.

#include "NativeIOA2Audio.h"
#include "NativeIOA2Core.h"
#include "OriginalIOAudio2ABI.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <machine/machine_routines.h>
#include <sys/errno.h>
#include <sys/systm.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;

// Direct super-method thunks in IOAudio2Bindings.S (avoids -fapple-kext __ZTV14IOAudio2Device lookup).
void native_ioa2_super_free(IOAudio2Device *self);
bool native_ioa2_super_start(IOAudio2Device *self, IOService *provider);
IOReturn native_ioa2_super_startIOEngine(IOAudio2Device *self);
IOReturn native_ioa2_super_stopIOEngine(IOAudio2Device *self);
IOReturn native_ioa2_super_startIOEngineWithFlags(IOAudio2Device *self, uint32_t flags, uint64_t *outStatus);
IOReturn native_ioa2_super_stopIOEngineWithFlags(IOAudio2Device *self, uint32_t flags, uint64_t *outStatus);
IOAudio2EngineStatus *native_ioa2_super_getIOEngineStatus(const IOAudio2Device *self);
}

namespace {

enum class EndpointKind : uint32_t {
    Speaker = 0,
    Receiver = 1,
    HPMic = 2,
    Actuator = 3,
};

constexpr uint32_t kStreamID = 1u;
constexpr uint32_t kVolumeControlID = 1u;
constexpr uint32_t kDataSourceControlID = 2u;
constexpr uint32_t kClockDomain = 1u;

constexpr uint32_t fourcc(char a, char b, char c, char d) {
    return (uint32_t(uint8_t(a)) << 24) | (uint32_t(uint8_t(b)) << 16) |
           (uint32_t(uint8_t(c)) << 8) | uint32_t(uint8_t(d));
}

constexpr uint32_t kTransportBuiltIn = fourcc('b', 'l', 't', 'n');
constexpr uint32_t kFormatLPCM = fourcc('l', 'p', 'c', 'm');
constexpr uint32_t kFormatFlagsSignedIntPacked = 0x0cu; // kAudioFormatFlagIsSignedInteger | kAudioFormatFlagIsPacked
constexpr uint32_t kTerminalSpeaker = fourcc('s', 'p', 'k', 'r');
constexpr uint32_t kTerminalReceiver = fourcc('r', 'c', 'v', 'r');
constexpr uint32_t kTerminalMicrophone = fourcc('m', 'i', 'c', 'r');
constexpr uint32_t kPortSpeaker = fourcc('p', 's', 'p', 'k');
constexpr uint32_t kPortReceiver = fourcc('p', 'r', 'e', 'c');
constexpr uint32_t kPortMicBottom = fourcc('p', 'm', 'b', 'i');
constexpr uint32_t kPortActuator = fourcc('p', 'a', 'c', 't');
constexpr uint32_t kClassLevel = fourcc('l', 'e', 'v', 'l');
constexpr uint32_t kClassVolume = fourcc('v', 'l', 'm', 'e');
constexpr uint32_t kClassSelector = fourcc('s', 'l', 'c', 't');
constexpr uint32_t kClassDataSource = fourcc('d', 's', 'r', 'c');
constexpr uint32_t kScopeOutput = fourcc('o', 'u', 't', 'p');
constexpr uint32_t kScopeInput = fourcc('i', 'n', 'p', 't');
constexpr uint32_t kScopeGlobal = fourcc('g', 'l', 'o', 'b');
constexpr uint32_t kSelectorIMic = fourcc('i', 'm', 'i', 'c');
constexpr uint32_t kSelectorSMic = fourcc('s', 'm', 'i', 'c');
constexpr uint32_t kPropPortType = fourcc('p', 't', 'y', 'p');
constexpr uint32_t kCustomDataRaw = fourcc('r', 'a', 'w', 'w');

struct EndpointActiveSlot {
    void (*fn)(void *ctx, uint32_t ep_mask, bool running);
    void *ctx;
};

struct ActuatorRuntimeConfig {
    uint32_t latency_frames;
    uint32_t safety_frames;
    uint32_t bucket_frames;
    uint32_t noise_floor;
    NativeIOA2ActuatorOps ops;
};

NativeIOA2SharedState gDefaultState = {};
NativeIOA2SharedState *gState = &gDefaultState;
NativeIOA2Config gConfig = {};
ActuatorRuntimeConfig gActuatorCfg = {};
NativeIOA2Timebase gTimebase = {};
volatile uint32_t gHasActuator = 0;
volatile int32_t *gServiceCounters = nullptr;
EndpointActiveSlot gActiveCbSlots[2] = {};
uint32_t gActiveCbIndex = 0;
EndpointActiveSlot *gActiveCb = nullptr;

inline NativeIOA2SharedState *currentState() {
    return __atomic_load_n(&gState, __ATOMIC_ACQUIRE);
}

inline void incServiceCounter(unsigned idx) {
    volatile int32_t *counters = __atomic_load_n(&gServiceCounters, __ATOMIC_ACQUIRE);
    if (counters) {
        __atomic_add_fetch(&counters[idx], 1, __ATOMIC_RELAXED);
    }
}

inline void setServiceCounter(unsigned idx, int32_t value) {
    volatile int32_t *counters = __atomic_load_n(&gServiceCounters, __ATOMIC_ACQUIRE);
    if (counters) {
        __atomic_store_n(&counters[idx], value, __ATOMIC_RELEASE);
    }
}

void installEndpointActiveCallbackLocked(void (*fn)(void *ctx, uint32_t ep_mask, bool running),
                                         void *ctx) {
    if (!fn) return;
    const uint32_t next = (gActiveCbIndex + 1u) & 1u;
    gActiveCbSlots[next].fn = fn;
    gActiveCbSlots[next].ctx = ctx;
    gActiveCbIndex = next;
    __atomic_store_n(&gActiveCb, &gActiveCbSlots[next], __ATOMIC_RELEASE);
}

inline NativeIOA2Slew slewFromConfig(const NativeIOA2Config &cfg) {
    NativeIOA2Slew s = {};
    s.enabled = cfg.enable_zts_slew;
    s.cum_extra[0] = cfg.zts_slew_cum_extra[0];
    s.cum_extra[1] = cfg.zts_slew_cum_extra[1];
    s.cum_extra[2] = cfg.zts_slew_cum_extra[2];
    return s;
}

bool initTimebase() {
    if (gTimebase.ticks_num && gTimebase.ticks_den) return true;
    mach_timebase_info_data_t tb = {};
    clock_timebase_info(&tb);
    return native_ioa2_timebase_init(NATIVE_IOA2_RATE, tb.numer, tb.denom, &gTimebase);
}

bool setU32(OSDictionary *dict, const char *key, uint32_t val) {
    OSNumber *n = OSNumber::withNumber(val, 32);
    if (!n) return false;
    const bool ok = dict->setObject(key, n);
    n->release();
    return ok;
}

bool setU64(OSDictionary *dict, const char *key, uint64_t val) {
    OSNumber *n = OSNumber::withNumber(val, 64);
    if (!n) return false;
    const bool ok = dict->setObject(key, n);
    n->release();
    return ok;
}

bool setStr(OSDictionary *dict, const char *key, const char *val) {
    OSString *s = OSString::withCString(val);
    if (!s) return false;
    const bool ok = dict->setObject(key, s);
    s->release();
    return ok;
}

OSDictionary *makeFormatDict(uint32_t channels, bool ranged) {
    OSDictionary *fmt = OSDictionary::withCapacity(10);
    if (!fmt) return nullptr;
    const uint64_t rateQ32 = uint64_t(NATIVE_IOA2_RATE) << 32;
    const uint32_t bpf = channels * sizeof(int16_t);
    bool ok = true;
    if (ranged) {
        ok &= setU64(fmt, "min sample rate", rateQ32);
        ok &= setU64(fmt, "max sample rate", rateQ32);
    } else {
        ok &= setU64(fmt, "sample rate", rateQ32);
    }
    ok &= setU32(fmt, "format ID", kFormatLPCM);
    ok &= setU32(fmt, "format flags", kFormatFlagsSignedIntPacked);
    ok &= setU32(fmt, "bytes per packet", bpf);
    ok &= setU32(fmt, "frames per packet", 1u);
    ok &= setU32(fmt, "bytes per frame", bpf);
    ok &= setU32(fmt, "channels per frame", channels);
    ok &= setU32(fmt, "bits per channel", 16u);
    if (!ok) {
        fmt->release();
        return nullptr;
    }
    return fmt;
}

OSArray *makeStreamsArray(uint32_t channels, uint32_t terminalType) {
    OSDictionary *stream = OSDictionary::withCapacity(6);
    OSDictionary *curFmt = makeFormatDict(channels, false);
    OSDictionary *availFmt = makeFormatDict(channels, true);
    OSArray *availList = OSArray::withCapacity(1);
    OSArray *streams = OSArray::withCapacity(1);
    if (!stream || !curFmt || !availFmt || !availList || !streams) {
        OSSafeReleaseNULL(stream);
        OSSafeReleaseNULL(curFmt);
        OSSafeReleaseNULL(availFmt);
        OSSafeReleaseNULL(availList);
        OSSafeReleaseNULL(streams);
        return nullptr;
    }
    bool ok = availList->setObject(availFmt);
    ok &= setU32(stream, "stream ID", kStreamID);
    ok &= setU32(stream, "starting channel", 1u);
    ok &= setU32(stream, "terminal type", terminalType);
    ok &= setU32(stream, "buffer mapping options", 1u); // kIOMapAnywhere (required by HALB_UCObject::MapMemory)
    ok &= stream->setObject("current format", curFmt);
    ok &= stream->setObject("available formats", availList);
    ok &= streams->setObject(stream);
    curFmt->release();
    availFmt->release();
    availList->release();
    stream->release();
    if (!ok) {
        streams->release();
        return nullptr;
    }
    return streams;
}

OSArray *makeVolumeControlsArray(uint32_t currentValue) {
    OSDictionary *ctrl = OSDictionary::withCapacity(10);
    OSDictionary *seg = OSDictionary::withCapacity(4);
    OSArray *rangeMap = OSArray::withCapacity(1);
    OSArray *controls = OSArray::withCapacity(1);
    if (!ctrl || !seg || !rangeMap || !controls) {
        OSSafeReleaseNULL(ctrl);
        OSSafeReleaseNULL(seg);
        OSSafeReleaseNULL(rangeMap);
        OSSafeReleaseNULL(controls);
        return nullptr;
    }
    // Linear dB mapping: integer 0..100 -> -36.0 dB .. 0.0 dB (0.36 dB/step) in Q32.32.
    const int64_t startDbQ32 = int64_t(-36) << 32;
    const int64_t dbPerStepQ32 = (int64_t(36) << 32) / 100;
    bool ok = setU32(seg, "start int value", 0u);
    ok &= setU64(seg, "start db value", static_cast<uint64_t>(startDbQ32));
    ok &= setU32(seg, "integer steps", 100u);
    ok &= setU64(seg, "db per step", static_cast<uint64_t>(dbPerStepQ32));
    ok &= rangeMap->setObject(seg);

    ok &= setU32(ctrl, "control ID", kVolumeControlID);
    ok &= setU32(ctrl, "base class", kClassLevel);
    ok &= setU32(ctrl, "class", kClassVolume);
    ok &= setU32(ctrl, "scope", kScopeOutput);
    ok &= setU32(ctrl, "element", 0u);
    ok &= ctrl->setObject("read only", kOSBooleanFalse);
    ok &= setU32(ctrl, "value", currentValue);
    ok &= ctrl->setObject("range map", rangeMap);
    ok &= setU32(ctrl, "transfer function", 0u);
    ok &= controls->setObject(ctrl);

    seg->release();
    rangeMap->release();
    ctrl->release();
    if (!ok) {
        controls->release();
        return nullptr;
    }
    return controls;
}

OSArray *makeMicControlsArray(uint32_t currentSelector) {
    OSDictionary *ctrl = OSDictionary::withCapacity(9);
    OSDictionary *s1 = OSDictionary::withCapacity(2);
    OSDictionary *s2 = OSDictionary::withCapacity(2);
    OSArray *selectors = OSArray::withCapacity(2);
    OSArray *controls = OSArray::withCapacity(1);
    if (!ctrl || !s1 || !s2 || !selectors || !controls) {
        OSSafeReleaseNULL(ctrl);
        OSSafeReleaseNULL(s1);
        OSSafeReleaseNULL(s2);
        OSSafeReleaseNULL(selectors);
        OSSafeReleaseNULL(controls);
        return nullptr;
    }
    bool ok = setU32(s1, "value", kSelectorIMic) && setStr(s1, "name", "Bottom");
    ok &= setU32(s2, "value", kSelectorSMic) && setStr(s2, "name", "Front");
    ok &= selectors->setObject(s1) && selectors->setObject(s2);

    ok &= setU32(ctrl, "control ID", kDataSourceControlID);
    ok &= setU32(ctrl, "base class", kClassSelector);
    ok &= setU32(ctrl, "class", kClassDataSource);
    ok &= setU32(ctrl, "scope", kScopeInput);
    ok &= setU32(ctrl, "element", 0u);
    ok &= ctrl->setObject("read only", kOSBooleanFalse);
    ok &= setU32(ctrl, "value", currentSelector);
    ok &= ctrl->setObject("selectors", selectors);
    ok &= controls->setObject(ctrl);

    s1->release();
    s2->release();
    selectors->release();
    ctrl->release();
    if (!ok) {
        controls->release();
        return nullptr;
    }
    return controls;
}

} // namespace

static void armTickCall();

class NativeIOA2Device : public IOAudio2Device {
    OSDeclareDefaultStructors(NativeIOA2Device)

    EndpointKind kind = EndpointKind::Speaker;
    IOBufferMemoryDescriptor *ringMem = nullptr;
    IOSimpleLock *clockLock = nullptr;
    uint32_t channels = 2;
    uint32_t volumeValue = 100;
    uint32_t selectorValue = kSelectorIMic;
    volatile uint32_t running = 0;
    uint64_t seed = 0;
    NativeIOA2ClockState clockState = {};
    NativeIOA2Slew endpointSlew = {};
    NativeIOA2ActuatorState actuatorState = {};
    volatile uint32_t actuatorBusy = 0;
    volatile uint32_t actuatorEpoch = 0;
    uint32_t actuatorConsumedEpoch = 0;

    void writeEngineStatusLocked(uint64_t sampleTime, uint64_t hostTime, uint64_t newSeed, bool clearClientPos) {
        IOAudio2EngineStatus *st = native_ioa2_super_getIOEngineStatus(this);
        if (!st) return;
        st->mSampleTime = sampleTime;
        st->mHostTime = hostTime;
        st->mSeed = newSeed;
        if (clearClientPos) {
            st->mClientInputPos = 0;
            st->mClientOutputPos = 0;
        }
        __atomic_thread_fence(__ATOMIC_RELEASE);
    }

    void writeEngineStatus(uint64_t sampleTime, uint64_t hostTime, uint64_t newSeed, bool clearClientPos) {
        if (clockLock) {
            const IOInterruptState state = IOSimpleLockLockDisableInterrupt(clockLock);
            writeEngineStatusLocked(sampleTime, hostTime, newSeed, clearClientPos);
            IOSimpleLockUnlockEnableInterrupt(clockLock, state);
            return;
        }
        const boolean_t prev = ml_set_interrupts_enabled(FALSE);
        writeEngineStatusLocked(sampleTime, hostTime, newSeed, clearClientPos);
        ml_set_interrupts_enabled(prev);
    }

    void publishProperties(const char *manufacturer) {
        const char *uid = kind == EndpointKind::Speaker ? "Speaker" :
                          kind == EndpointKind::Receiver ? "Receiver" :
                          kind == EndpointKind::HPMic ? "HPMic" : "Actuator";
        const char *name = kind == EndpointKind::Speaker ? "Speaker" :
                           kind == EndpointKind::Receiver ? "Receiver" :
                           kind == EndpointKind::HPMic ? "Microphone" : "Actuator";
        const bool isInput = (kind == EndpointKind::HPMic);
        const bool isActuator = (kind == EndpointKind::Actuator);
        const uint32_t terminal = kind == EndpointKind::Speaker ? kTerminalSpeaker :
                                  kind == EndpointKind::Receiver ? kTerminalReceiver :
                                  kind == EndpointKind::HPMic ? kTerminalMicrophone : kTerminalSpeaker;
        const uint32_t portType = kind == EndpointKind::Speaker ? kPortSpeaker :
                                  kind == EndpointKind::Receiver ? kPortReceiver :
                                  kind == EndpointKind::HPMic ? kPortMicBottom : kPortActuator;

        setProperty("device UID", uid);
        setProperty("device name", name);
        setProperty("device manufacturer", (manufacturer && manufacturer[0]) ? manufacturer : "Apple");
        setProperty("model UID", uid);
        setProperty("transport type", kTransportBuiltIn, 32);
        setProperty("clock domain", kClockDomain, 32);
        setProperty("sample rate", uint64_t(NATIVE_IOA2_RATE) << 32, 64);
        setProperty("io buffer frame size", uint32_t(NATIVE_IOA2_RING_FRAMES), 32);
        setProperty("allows auto route", kOSBooleanTrue);
        if (isInput) {
            setProperty("input latency", gConfig.in_latency_frames, 32);
            setProperty("input safety offset", gConfig.in_safety_frames, 32);
        } else if (isActuator) {
            setProperty("output latency", gActuatorCfg.latency_frames, 32);
            setProperty("output safety offset", gActuatorCfg.safety_frames, 32);
        } else {
            setProperty("output latency", gConfig.out_latency_frames, 32);
            setProperty("output safety offset", gConfig.out_safety_frames, 32);
        }

        // Expose custom property 'ptyp' ('pspk' / 'prec' / 'pmbi' / 'pact') for VirtualAudio port classification.
        if (OSData *ptypData = OSData::withBytes(&portType, sizeof(portType))) {
            setProperty("ptyp", ptypData);
            ptypData->release();
        }
        if (OSArray *customList = OSArray::withCapacity(1)) {
            if (OSDictionary *entry = OSDictionary::withCapacity(7)) {
                bool ok = setU32(entry, "property selector", kPropPortType);
                ok &= setStr(entry, "registry key", "ptyp");
                ok &= setU32(entry, "property scope", kScopeGlobal);
                ok &= entry->setObject("property is invariant", kOSBooleanTrue);
                ok &= entry->setObject("property is settable", kOSBooleanFalse);
                ok &= setU32(entry, "property data type", kCustomDataRaw);
                ok &= setU32(entry, "property qualifier data type", 0u);
                if (ok) customList->setObject(entry);
                entry->release();
            }
            setProperty("custom property info", customList);
            customList->release();
        }

        if (OSArray *streams = makeStreamsArray(channels, terminal)) {
            setProperty(isInput ? "input streams" : "output streams", streams);
            streams->release();
        }
        if (!isActuator) {
            if (OSArray *controls = isInput ? makeMicControlsArray(selectorValue)
                                            : makeVolumeControlsArray(volumeValue)) {
                setProperty("controls", controls);
                controls->release();
            }
        }
    }

    uint32_t endpointMask() const {
        switch (kind) {
            case EndpointKind::Speaker: return NATIVE_IOA2_EP_SPEAKER;
            case EndpointKind::Receiver: return NATIVE_IOA2_EP_RECEIVER;
            case EndpointKind::HPMic: return NATIVE_IOA2_EP_MIC;
            case EndpointKind::Actuator: return NATIVE_IOA2_EP_ACTUATOR;
        }
        return 0u;
    }

    void notifyEndpointActive(bool active) const {
        const EndpointActiveSlot *slot = __atomic_load_n(&gActiveCb, __ATOMIC_ACQUIRE);
        if (slot && slot->fn) {
            slot->fn(slot->ctx, endpointMask(), active);
        }
    }

    IOReturn handleStartIO() {
        const uint64_t now = mach_absolute_time();
        NativeIOA2SharedState *st = currentState();
        if (ringMem) {
            void *bytes = ringMem->getBytesNoCopy();
            if (bytes) memset(bytes, 0, ringMem->getLength());
        }
        if (kind == EndpointKind::Actuator &&
            __atomic_load_n(&gHasActuator, __ATOMIC_ACQUIRE) != 0u &&
            gActuatorCfg.ops.reset_cancel) {
            gActuatorCfg.ops.reset_cancel(gActuatorCfg.ops.ctx);
        }
        if (clockLock) {
            const IOInterruptState state = IOSimpleLockLockDisableInterrupt(clockLock);
            native_ioa2_clock_reset(&clockState, now);
            ++seed;
            writeEngineStatusLocked(0, now, seed, true);
            if (kind == EndpointKind::Actuator) {
                __atomic_store_n(&st->actuator_anchor_host, now, __ATOMIC_RELEASE);
                __atomic_add_fetch(&actuatorEpoch, 1u, __ATOMIC_ACQ_REL);
            }
            __atomic_store_n(&running, 1u, __ATOMIC_RELEASE);
            IOSimpleLockUnlockEnableInterrupt(clockLock, state);
        } else {
            native_ioa2_clock_reset(&clockState, now);
            ++seed;
            writeEngineStatus(0, now, seed, true);
            if (kind == EndpointKind::Actuator) {
                __atomic_store_n(&st->actuator_anchor_host, now, __ATOMIC_RELEASE);
                __atomic_add_fetch(&actuatorEpoch, 1u, __ATOMIC_ACQ_REL);
            }
            __atomic_store_n(&running, 1u, __ATOMIC_RELEASE);
        }

        if (kind == EndpointKind::Speaker) {
            __atomic_store_n(&st->speaker_anchor_host, now, __ATOMIC_RELEASE);
            __atomic_store_n(&st->wanted_route, NATIVE_IOA2_ROUTE_SPEAKER, __ATOMIC_RELEASE);
            __atomic_store_n(&st->speaker_running, 1u, __ATOMIC_RELEASE);
            __atomic_add_fetch(&st->output_epoch, 1u, __ATOMIC_ACQ_REL);
            const uint32_t starts = __atomic_add_fetch(&st->speaker_starts, 1u, __ATOMIC_RELAXED);
            printf("NativeIOA2: startIO Speaker starts=%u\n", starts);
        } else if (kind == EndpointKind::Receiver) {
            __atomic_store_n(&st->receiver_anchor_host, now, __ATOMIC_RELEASE);
            __atomic_store_n(&st->wanted_route, NATIVE_IOA2_ROUTE_RECEIVER, __ATOMIC_RELEASE);
            __atomic_store_n(&st->receiver_running, 1u, __ATOMIC_RELEASE);
            __atomic_add_fetch(&st->output_epoch, 1u, __ATOMIC_ACQ_REL);
            const uint32_t starts = __atomic_add_fetch(&st->receiver_starts, 1u, __ATOMIC_RELAXED);
            printf("NativeIOA2: startIO Receiver starts=%u\n", starts);
        } else if (kind == EndpointKind::HPMic) {
            __atomic_store_n(&st->mic_anchor_host, now, __ATOMIC_RELEASE);
            __atomic_store_n(&st->mic_running, 1u, __ATOMIC_RELEASE);
            __atomic_add_fetch(&st->input_epoch, 1u, __ATOMIC_ACQ_REL);
            const uint32_t starts = __atomic_add_fetch(&st->mic_starts, 1u, __ATOMIC_RELAXED);
            printf("NativeIOA2: startIO HPMic starts=%u\n", starts);
        } else {
            __atomic_store_n(&st->actuator_running, 1u, __ATOMIC_RELEASE);
            const uint32_t starts = __atomic_add_fetch(&st->actuator_starts, 1u, __ATOMIC_RELAXED);
            if (starts <= 5u || (starts % 20u) == 0u) {
                printf("NativeIOA2: startIO Actuator starts=%u\n", starts);
            }
        }
        incServiceCounter(1u);
        armTickCall();
        notifyEndpointActive(true);
        return kIOReturnSuccess;
    }

    IOReturn handleStopIO() {
        NativeIOA2SharedState *st = currentState();
        __atomic_store_n(&running, 0u, __ATOMIC_RELEASE);
        if (kind == EndpointKind::Speaker) {
            __atomic_store_n(&st->speaker_running, 0u, __ATOMIC_RELEASE);
            if ((gConfig.endpoint_mask & NATIVE_IOA2_EP_RECEIVER) != 0u &&
                __atomic_load_n(&st->receiver_running, __ATOMIC_ACQUIRE)) {
                __atomic_store_n(&st->wanted_route, NATIVE_IOA2_ROUTE_RECEIVER, __ATOMIC_RELEASE);
                __atomic_add_fetch(&st->output_epoch, 1u, __ATOMIC_ACQ_REL);
            }
            printf("NativeIOA2: stopIO Speaker\n");
        } else if (kind == EndpointKind::Receiver) {
            __atomic_store_n(&st->receiver_running, 0u, __ATOMIC_RELEASE);
            if ((gConfig.endpoint_mask & NATIVE_IOA2_EP_SPEAKER) != 0u &&
                __atomic_load_n(&st->speaker_running, __ATOMIC_ACQUIRE)) {
                __atomic_store_n(&st->wanted_route, NATIVE_IOA2_ROUTE_SPEAKER, __ATOMIC_RELEASE);
                __atomic_add_fetch(&st->output_epoch, 1u, __ATOMIC_ACQ_REL);
            }
            printf("NativeIOA2: stopIO Receiver\n");
        } else if (kind == EndpointKind::HPMic) {
            __atomic_store_n(&st->mic_running, 0u, __ATOMIC_RELEASE);
            printf("NativeIOA2: stopIO HPMic\n");
        } else {
            __atomic_store_n(&st->actuator_running, 0u, __ATOMIC_RELEASE);
            if (__atomic_load_n(&gHasActuator, __ATOMIC_ACQUIRE) != 0u &&
                gActuatorCfg.ops.cancel) {
                gActuatorCfg.ops.cancel(gActuatorCfg.ops.ctx);
            }
            const uint32_t starts = __atomic_load_n(&st->actuator_starts, __ATOMIC_RELAXED);
            if (starts <= 5u || (starts % 20u) == 0u) {
                printf("NativeIOA2: stopIO Actuator env=%u peak=%u\n",
                       __atomic_load_n(&st->actuator_envelopes, __ATOMIC_RELAXED),
                       __atomic_load_n(&st->actuator_peak, __ATOMIC_RELAXED));
            }
        }
        notifyEndpointActive(false);
        return kIOReturnSuccess;
    }

public:
    const char *manufacturerOverride = nullptr;

    void configureEndpoint(EndpointKind k, IOBufferMemoryDescriptor *mem, uint32_t ch,
                           const char *mfg, const NativeIOA2Slew &slew) {
        kind = k;
        ringMem = mem;
        if (ringMem) ringMem->retain();
        channels = ch;
        manufacturerOverride = mfg;
        endpointSlew = slew;
    }

    void free() override {
        if (clockLock) {
            IOSimpleLockFree(clockLock);
            clockLock = nullptr;
        }
        OSSafeReleaseNULL(ringMem);
        native_ioa2_super_free(this);
    }

    bool start(IOService *provider) override {
        if (!clockLock) {
            clockLock = IOSimpleLockAlloc();
            if (!clockLock) return false;
        }
        // Set all HALS_IOA2UCDevice properties BEFORE IOAudio2Device::start(),
        // because IOAudio2Device::start() allocates IOAudio2EngineStatus and calls registerService(0).
        publishProperties(manufacturerOverride);
        manufacturerOverride = nullptr;
        if (!native_ioa2_super_start(this, provider)) {
            return false;
        }
        writeEngineStatus(0, mach_absolute_time(), 1, true);
        return true;
    }

    IOReturn startIOEngine() override {
        handleStartIO();
        return native_ioa2_super_startIOEngine(this);
    }

    IOReturn stopIOEngine() override {
        handleStopIO();
        return native_ioa2_super_stopIOEngine(this);
    }

    IOReturn startIOEngineWithFlags(uint32_t flags, uint64_t *outStatus) override {
        handleStartIO();
        return native_ioa2_super_startIOEngineWithFlags(this, flags, outStatus);
    }

    IOReturn stopIOEngineWithFlags(uint32_t flags, uint64_t *outStatus) override {
        handleStopIO();
        return native_ioa2_super_stopIOEngineWithFlags(this, flags, outStatus);
    }

    IOReturn getIOBufferForStream(uint32_t streamID, IOOptionBits *options,
                                  IOMemoryDescriptor **memory) override {
        if (streamID != kStreamID || !ringMem || !memory) {
            return kIOReturnBadArgument;
        }
        if (options) *options = 0;
        ringMem->retain();
        *memory = ringMem;
        incServiceCounter(5u);
        return kIOReturnSuccess;
    }

    IOReturn setControlValue(uint32_t controlID, uint32_t newValue, uint32_t *outValue) override {
        NativeIOA2SharedState *st = currentState();
        __atomic_add_fetch(&st->control_sets, 1u, __ATOMIC_RELAXED);
        incServiceCounter(3u);
        if (kind == EndpointKind::Actuator) {
            return kIOReturnBadArgument;
        }
        if (kind == EndpointKind::HPMic) {
            if (controlID != kDataSourceControlID) return kIOReturnBadArgument;
            selectorValue = (newValue == kSelectorIMic || newValue == kSelectorSMic) ? newValue : kSelectorIMic;
            if (outValue) *outValue = selectorValue;
            if (OSArray *controls = makeMicControlsArray(selectorValue)) {
                setProperty("controls", controls);
                controls->release();
            }
            return kIOReturnSuccess;
        }
        if (controlID != kVolumeControlID) return kIOReturnBadArgument;
        volumeValue = newValue > 100u ? 100u : newValue;
        if (kind == EndpointKind::Speaker) {
            __atomic_store_n(&st->speaker_volume, volumeValue, __ATOMIC_RELEASE);
        } else {
            __atomic_store_n(&st->receiver_volume, volumeValue, __ATOMIC_RELEASE);
        }
        if (outValue) *outValue = volumeValue;
        if (OSArray *controls = makeVolumeControlsArray(volumeValue)) {
            setProperty("controls", controls);
            controls->release();
        }
        return kIOReturnSuccess;
    }

    IOReturn setStreamActive(uint32_t streamID, uint32_t active) override {
        (void)active;
        return streamID == kStreamID ? kIOReturnSuccess : kIOReturnBadArgument;
    }

    IOReturn setClientDescription(uint64_t desc1, int64_t desc2) override {
        (void)desc1;
        (void)desc2;
        return kIOReturnSuccess;
    }

    IOReturn performConfigChange(IOAudio2Notification *notification) override {
        (void)notification;
        return kIOReturnSuccess;
    }

    void consumeActuatorRing() {
        if (kind != EndpointKind::Actuator || !ringMem || !__atomic_load_n(&running, __ATOMIC_ACQUIRE)) {
            return;
        }
        // Non-blocking atomic busy guard serializes audioThread and the 2 ms ioa2TickCallback
        // on actuatorState and enqueue_sample() without spinning, blocking, or holding a spinlock
        // across board actuator callbacks.
        if (__atomic_exchange_n(&actuatorBusy, 1u, __ATOMIC_ACQ_REL) != 0u) {
            return;
        }
        struct BusyGuard {
            volatile uint32_t *flag;
            ~BusyGuard() { __atomic_store_n(flag, 0u, __ATOMIC_RELEASE); }
        } guard{ &actuatorBusy };

        if (!__atomic_load_n(&running, __ATOMIC_ACQUIRE)) {
            return;
        }
        const uint32_t epoch = __atomic_load_n(&actuatorEpoch, __ATOMIC_ACQUIRE);
        if (epoch != actuatorConsumedEpoch) {
            native_ioa2_actuator_reset(&actuatorState);
            actuatorConsumedEpoch = epoch;
        }
        NativeIOA2SharedState *st = currentState();
        const uint64_t now = mach_absolute_time();
        const uint64_t anchor = __atomic_load_n(&st->actuator_anchor_host, __ATOMIC_ACQUIRE);
        if (now <= anchor) return;
        const uint64_t elapsedHw = native_ioa2_ticks_to_frames(now - anchor, &gTimebase);
        uint64_t targetPos = native_ioa2_slew_hw_to_sample_frames(elapsedHw, &endpointSlew);
        const uint64_t cpos = clientOutputPos();
        if (cpos > targetPos && (cpos - targetPos) <= gActuatorCfg.safety_frames) {
            targetPos = cpos;
        }
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        auto *ring = static_cast<int16_t *>(ringMem->getBytesNoCopy());
        if (!ring) return;

        uint8_t emit[32];
        uint32_t envelopes = 0;
        uint32_t maxPeak = __atomic_load_n(&st->actuator_peak, __ATOMIC_RELAXED);
        const uint32_t emitCount = native_ioa2_actuator_consume(
            &actuatorState, ring, NATIVE_IOA2_RING_FRAMES, targetPos,
            gActuatorCfg.bucket_frames, gActuatorCfg.noise_floor,
            emit, sizeof(emit), &envelopes, &maxPeak);
        if (maxPeak > __atomic_load_n(&st->actuator_peak, __ATOMIC_RELAXED)) {
            __atomic_store_n(&st->actuator_peak, maxPeak, __ATOMIC_RELAXED);
        }
        if (envelopes > 0u) {
            __atomic_add_fetch(&st->actuator_envelopes, envelopes, __ATOMIC_RELAXED);
        }
        if (__atomic_load_n(&gHasActuator, __ATOMIC_ACQUIRE) != 0u &&
            gActuatorCfg.ops.enqueue_sample &&
            __atomic_load_n(&running, __ATOMIC_ACQUIRE) &&
            __atomic_load_n(&actuatorEpoch, __ATOMIC_ACQUIRE) == epoch) {
            for (uint32_t i = 0; i < emitCount; ++i) {
                gActuatorCfg.ops.enqueue_sample(gActuatorCfg.ops.ctx, emit[i]);
            }
        }
    }

    uint64_t clientOutputPos() const {
        IOAudio2EngineStatus *st = native_ioa2_super_getIOEngineStatus(this);
        return st ? __atomic_load_n(&st->mClientOutputPos, __ATOMIC_ACQUIRE) : 0;
    }

    void onHardwareDma(uint64_t dmaFrames, uint64_t nowHost) {
        if (!clockLock || !nowHost) return;
        const IOInterruptState state = IOSimpleLockLockDisableInterrupt(clockLock);
        if (__atomic_load_n(&running, __ATOMIC_ACQUIRE)) {
            uint64_t sampleTime = 0;
            uint64_t hostTime = 0;
            if (native_ioa2_clock_on_dma_clamped(&clockState, &gTimebase, &endpointSlew, dmaFrames, nowHost, &sampleTime, &hostTime)) {
                writeEngineStatusLocked(sampleTime, hostTime, seed, false);
            }
        }
        IOSimpleLockUnlockEnableInterrupt(clockLock, state);
    }

    void tickZeroTimeStamp() {
        if (!clockLock) return;
        const IOInterruptState state = IOSimpleLockLockDisableInterrupt(clockLock);
        if (__atomic_load_n(&running, __ATOMIC_ACQUIRE)) {
            uint64_t sampleTime = 0;
            uint64_t hostTime = 0;
            if (native_ioa2_clock_tick(&clockState, &gTimebase, &endpointSlew, mach_absolute_time(), &sampleTime, &hostTime)) {
                writeEngineStatusLocked(sampleTime, hostTime, seed, false);
            }
        }
        IOSimpleLockUnlockEnableInterrupt(clockLock, state);
    }
};

// IOService subclass matched by AudioToolbox HapticServerManager::SetupFirmwareReadyObservation()
// via IOServiceMatching("AHSFirmwareReadyNotifier") to unblock Haptic 2.0 Engine initialization.
class AHSFirmwareReadyNotifier : public IOService {
    OSDeclareDefaultStructors(AHSFirmwareReadyNotifier)
};

// Late MetaClass registration against stock prelinked com.apple.iokit.IOAudio2Family
// (matches UniXNU SoftwareAES late-object pattern).
// __GLOBAL__sub_I_NativeIOA2Audio.cpp constructs BOTH NativeIOA2Device::gMetaClass and
// AHSFirmwareReadyNotifier::gMetaClass inside the single OSMetaClass::preModLoad/postModLoad
// block after patch_ioa2_asm.py strips __DATA,__mod_init_func.
extern "C" void native_ioa2_meta_init(void) __asm__("__GLOBAL__sub_I_NativeIOA2Audio.cpp");

static const OSMetaClass *originalIOAudio2DeviceClass = nullptr;

NativeIOA2Device::MetaClass NativeIOA2Device::gMetaClass;
const OSMetaClass *const NativeIOA2Device::metaClass = &NativeIOA2Device::gMetaClass;
NativeIOA2Device::NativeIOA2Device(const OSMetaClass *meta) : IOAudio2Device(meta) {}
NativeIOA2Device::~NativeIOA2Device() {}
const OSMetaClass *NativeIOA2Device::getMetaClass() const { return &gMetaClass; }
NativeIOA2Device::MetaClass::MetaClass()
    : OSMetaClass("NativeIOA2Device", originalIOAudio2DeviceClass, sizeof(NativeIOA2Device)) {}
OSDefineDefaultStructors(NativeIOA2Device, IOAudio2Device)

OSDefineMetaClassAndStructors(AHSFirmwareReadyNotifier, IOService)
static_assert(sizeof(AHSFirmwareReadyNotifier) == sizeof(IOService),
              "AHSFirmwareReadyNotifier size mismatch");

namespace {

IOLock *gPublishLock = nullptr;
bool gMetaRegistered = false;
NativeIOA2PublishState gPublishState = {};
volatile uint32_t gAudioPublished = 0;
volatile uint32_t gActuatorPublished = 0;
volatile uint32_t gWithdrawn = 0;
NativeIOA2Device *gEndpoints[4] = {};
IOBufferMemoryDescriptor *gRingMems[4] = {};
AHSFirmwareReadyNotifier *gAhsNotifier = nullptr;
thread_call_t gTickCall = nullptr;
volatile uint32_t gTickArmed = 0;

IOLock *getPublishLock() {
    IOLock *lk = __atomic_load_n(&gPublishLock, __ATOMIC_ACQUIRE);
    if (lk) return lk;
    IOLock *fresh = IOLockAlloc();
    if (!fresh) return nullptr;
    IOLock *expected = nullptr;
    if (__atomic_compare_exchange_n(&gPublishLock, &expected, fresh, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return fresh;
    }
    IOLockFree(fresh);
    return expected;
}

inline bool anyEndpointActive() {
    if (__atomic_load_n(&gWithdrawn, __ATOMIC_ACQUIRE) != 0u) return false;
    return __atomic_load_n(&gAudioPublished, __ATOMIC_ACQUIRE) != 0u ||
           __atomic_load_n(&gActuatorPublished, __ATOMIC_ACQUIRE) != 0u;
}

inline bool audioEndpointsActive() {
    if (__atomic_load_n(&gWithdrawn, __ATOMIC_ACQUIRE) != 0u) return false;
    return __atomic_load_n(&gAudioPublished, __ATOMIC_ACQUIRE) != 0u;
}

void ioa2TickCallback(thread_call_param_t, thread_call_param_t) {
    if (!anyEndpointActive()) {
        __atomic_store_n(&gTickArmed, 0u, __ATOMIC_RELEASE);
        return;
    }
    native_ioa2_audio_tick();
    NativeIOA2SharedState *st = currentState();
    const bool actRunning =
        __atomic_load_n(&st->actuator_running, __ATOMIC_ACQUIRE) != 0;
    const bool anyRunning =
        actRunning ||
        __atomic_load_n(&st->speaker_running, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&st->receiver_running, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&st->mic_running, __ATOMIC_ACQUIRE);
    thread_call_t call = __atomic_load_n(&gTickCall, __ATOMIC_ACQUIRE);
    if (anyRunning && call) {
        uint64_t next = 0;
        clock_interval_to_deadline(actRunning ? 2u : 5u, NSEC_PER_MSEC, &next);
        thread_call_enter_delayed(call, next);
    } else {
        __atomic_store_n(&gTickArmed, 0u, __ATOMIC_RELEASE);
    }
}

void ensureTickCallAllocatedLocked() {
    if (!__atomic_load_n(&gTickCall, __ATOMIC_ACQUIRE)) {
        thread_call_t call = thread_call_allocate(ioa2TickCallback, nullptr);
        __atomic_store_n(&gTickCall, call, __ATOMIC_RELEASE);
    }
}

bool registerMetaClassOnce() {
    if (gMetaRegistered) return true;
    if (!IOService::metaClass || IOService::metaClass->getClassSize() != sizeof(IOService)) {
        printf("NativeIOA2: IOService metaclass mismatch ptr=%p size=%u expected=%zu\n",
               IOService::metaClass,
               IOService::metaClass ? IOService::metaClass->getClassSize() : 0u,
               sizeof(IOService));
        return false;
    }
    const OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IOAudio2Family");
    if (loaded != kOSReturnSuccess) {
        printf("NativeIOA2: failed loading com.apple.iokit.IOAudio2Family rc=%d\n", loaded);
        return false;
    }
    const OSSymbol *name = OSSymbol::withCString("IOAudio2Device");
    originalIOAudio2DeviceClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
    OSSafeReleaseNULL(name);
    if (!originalIOAudio2DeviceClass ||
        originalIOAudio2DeviceClass->getClassSize() != sizeof(IOAudio2Device)) {
        printf("NativeIOA2: IOAudio2Device metaclass mismatch ptr=%p size=%u expected=%zu\n",
               originalIOAudio2DeviceClass,
               originalIOAudio2DeviceClass ? originalIOAudio2DeviceClass->getClassSize() : 0u,
               sizeof(IOAudio2Device));
        return false;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        printf("NativeIOA2: preModLoad failed\n");
        return false;
    }
    native_ioa2_meta_init();
    if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) {
        printf("NativeIOA2: postModLoad failed\n");
        return false;
    }
    gMetaRegistered = true;
    return true;
}

NativeIOA2Device *createEndpoint(IOService *provider, EndpointKind kind,
                                 IOBufferMemoryDescriptor *mem, uint32_t channels,
                                 const char *manufacturer, const NativeIOA2Slew &slew) {
    NativeIOA2Device *dev = OSDynamicCast(NativeIOA2Device, OSMetaClass::allocClassWithName("NativeIOA2Device"));
    if (!dev) return nullptr;
    if (!dev->init()) {
        dev->release();
        return nullptr;
    }
    dev->configureEndpoint(kind, mem, channels, manufacturer, slew);
    if (!dev->attach(provider)) {
        dev->release();
        return nullptr;
    }
    if (!dev->start(provider)) {
        dev->detach(provider);
        dev->release();
        return nullptr;
    }
    return dev;
}

AHSFirmwareReadyNotifier *createAhsFirmwareReadyNotifier(IOService *provider) {
    AHSFirmwareReadyNotifier *svc = OSDynamicCast(
        AHSFirmwareReadyNotifier,
        OSMetaClass::allocClassWithName("AHSFirmwareReadyNotifier"));
    if (!svc) return nullptr;
    if (!svc->init()) {
        svc->release();
        return nullptr;
    }
    svc->setName("AHSFirmwareReadyNotifier");
    svc->setProperty("FirmwareReadyTimestamp", mach_absolute_time(), 64);
    if (!svc->attach(provider)) {
        svc->release();
        return nullptr;
    }
    if (!svc->start(provider)) {
        svc->detach(provider);
        svc->release();
        return nullptr;
    }
    svc->registerService();
    return svc;
}

bool publishAhsNotifierLocked(IOService *provider) {
    if (gAhsNotifier) return true;
    gAhsNotifier = createAhsFirmwareReadyNotifier(provider);
    if (!gAhsNotifier) {
        printf("NativeIOA2: AHSFirmwareReadyNotifier IOService creation failed\n");
        return false;
    }
    printf("NativeIOA2: registered AHSFirmwareReadyNotifier IOService\n");
    return true;
}

int16_t *allocRing(unsigned slot, uint32_t channels) {
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    const size_t align = PAGE_SIZE > NATIVE_IOA2_RING_PAGE_BYTES
                             ? size_t(PAGE_SIZE)
                             : size_t(NATIVE_IOA2_RING_PAGE_BYTES);
    const size_t bytes = size_t(NATIVE_IOA2_RING_FRAMES) * channels * sizeof(int16_t);
    const size_t alloc = (bytes + align - 1u) & ~(align - 1u);
    gRingMems[slot] = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, opts, alloc, align);
    if (!gRingMems[slot]) return nullptr;
    auto *buf = static_cast<int16_t *>(gRingMems[slot]->getBytesNoCopy());
    if (!buf) {
        OSSafeReleaseNULL(gRingMems[slot]);
        return nullptr;
    }
    memset(buf, 0, alloc);
    return buf;
}

void cleanupAudioPublishFailureLocked(NativeIOA2SharedState *prevState,
                                      bool preserveExistingActuator) {
    for (unsigned i = 0; i < 3u; ++i) {
        NativeIOA2Device *ep = __atomic_load_n(&gEndpoints[i], __ATOMIC_ACQUIRE);
        if (ep) {
            __atomic_store_n(&gEndpoints[i], static_cast<NativeIOA2Device *>(nullptr), __ATOMIC_RELEASE);
            ep->terminate();
            ep->release();
        }
        OSSafeReleaseNULL(gRingMems[i]);
    }
    NativeIOA2SharedState *st = currentState();
    st->speaker_ring = nullptr;
    st->receiver_ring = nullptr;
    st->mic_ring = nullptr;
    if (!preserveExistingActuator) {
        st->actuator_ring = nullptr;
        __atomic_store_n(&gState, prevState ? prevState : &gDefaultState, __ATOMIC_RELEASE);
    }
}

int createActuatorEndpointLocked(IOService *provider, const NativeIOA2Config &resolved,
                                 const NativeIOA2Slew &actSlew) {
    if (!resolved.enable_actuator || !resolved.actuator_ops || !resolved.actuator_ops->start) {
        return EINVAL;
    }
    const int hapErr = resolved.actuator_ops->start(resolved.actuator_ops->ctx);
    if (hapErr != 0) {
        printf("NativeIOA2: actuator start hook failed err=%d\n", hapErr);
        return hapErr < 0 ? -hapErr : hapErr;
    }
    int16_t *actBuf = allocRing(3, 1u);
    if (!actBuf) {
        printf("NativeIOA2: Actuator ring allocation failed\n");
        return ENOMEM;
    }
    gActuatorCfg.latency_frames = resolved.actuator_latency_frames;
    gActuatorCfg.safety_frames = resolved.actuator_safety_frames;
    gActuatorCfg.bucket_frames = resolved.actuator_bucket_frames;
    gActuatorCfg.noise_floor = resolved.actuator_noise_floor;
    gActuatorCfg.ops = *resolved.actuator_ops;

    NativeIOA2SharedState *st = currentState();
    st->actuator_ring = actBuf;
    __atomic_store_n(&gHasActuator, 1u, __ATOMIC_RELEASE);

    NativeIOA2Device *ep = createEndpoint(provider, EndpointKind::Actuator, gRingMems[3], 1u,
                                          resolved.manufacturer, actSlew);
    if (!ep) {
        __atomic_store_n(&gHasActuator, 0u, __ATOMIC_RELEASE);
        st->actuator_ring = nullptr;
        gActuatorCfg = {};
        OSSafeReleaseNULL(gRingMems[3]);
        printf("NativeIOA2: Actuator endpoint creation failed\n");
        return EIO;
    }
    __atomic_store_n(&gWithdrawn, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gEndpoints[3], ep, __ATOMIC_RELEASE);
    __atomic_store_n(&gActuatorPublished, 1u, __ATOMIC_RELEASE);
    if (__atomic_load_n(&st->actuator_running, __ATOMIC_ACQUIRE)) {
        armTickCall();
    }
    return 0;
}

int publishActuatorResolved(const NativeIOA2Config &resolved) {
    IOLock *lk = getPublishLock();
    if (!lk) return ENOMEM;
    IOLockLock(lk);

    NativeIOA2ActuatorPublishPlan plan = {};
    native_ioa2_publish_plan_actuator(&gPublishState, resolved.publish_ahs_ready, &plan);
    if (!plan.create_actuator && !plan.create_ahs_notifier) {
        if (__atomic_load_n(&gEndpoints[3], __ATOMIC_ACQUIRE) != nullptr) {
            __atomic_store_n(&gWithdrawn, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&gActuatorPublished, 1u, __ATOMIC_RELEASE);
        }
        IOLockUnlock(lk);
        return 0;
    }
    if (!initTimebase()) {
        IOLockUnlock(lk);
        return EIO;
    }
    if (!registerMetaClassOnce()) {
        IOLockUnlock(lk);
        return ENODEV;
    }
    IOService *provider = IOService::getPlatform();
    if (!provider) {
        IOLockUnlock(lk);
        return ENODEV;
    }

    ensureTickCallAllocatedLocked();
    if (resolved.service_counters && !__atomic_load_n(&gServiceCounters, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&gServiceCounters, resolved.service_counters, __ATOMIC_RELEASE);
    }
    if (resolved.on_endpoint_active && !__atomic_load_n(&gActiveCb, __ATOMIC_ACQUIRE)) {
        installEndpointActiveCallbackLocked(resolved.on_endpoint_active, resolved.on_endpoint_active_ctx);
    }

    bool actuatorCreated = false;
    if (plan.create_actuator) {
        const NativeIOA2Slew actSlew = slewFromConfig(resolved);
        const int rc = createActuatorEndpointLocked(provider, resolved, actSlew);
        if (rc != 0) {
            IOLockUnlock(lk);
            return rc;
        }
        actuatorCreated = true;
    }

    bool ahsCreated = false;
    if (plan.create_ahs_notifier && __atomic_load_n(&gEndpoints[3], __ATOMIC_ACQUIRE) != nullptr) {
        ahsCreated = publishAhsNotifierLocked(provider);
    }

    native_ioa2_publish_commit_actuator(&gPublishState, actuatorCreated, ahsCreated);
    if (actuatorCreated) {
        printf("NativeIOA2: published Actuator IOAudio2Device (ring=%u ahs_notifier=%u)\n",
               unsigned(NATIVE_IOA2_RING_FRAMES), gAhsNotifier ? 1u : 0u);
    }
    IOLockUnlock(lk);
    return 0;
}

} // namespace

static void armTickCall() {
    thread_call_t call = __atomic_load_n(&gTickCall, __ATOMIC_ACQUIRE);
    if (!call) return;
    NativeIOA2SharedState *st = currentState();
    const bool actRunning =
        __atomic_load_n(&st->actuator_running, __ATOMIC_ACQUIRE) != 0;
    if (!__atomic_exchange_n(&gTickArmed, 1u, __ATOMIC_ACQ_REL) || actRunning) {
        uint64_t next = 0;
        clock_interval_to_deadline(actRunning ? 2u : 5u, NSEC_PER_MSEC, &next);
        thread_call_enter_delayed(call, next);
    }
}

extern "C" struct NativeIOA2SharedState *native_ioa2_audio_state(void) {
    return currentState();
}

extern "C" int native_ioa2_audio_publish_actuator(const struct NativeIOA2Config *cfg) {
    NativeIOA2Config resolved = {};
    if (!native_ioa2_actuator_config_normalize(cfg, &resolved)) {
        return EINVAL;
    }
    return publishActuatorResolved(resolved);
}

extern "C" int native_ioa2_audio_publish_actuator_ops(const struct NativeIOA2ActuatorOps *ops,
                                                      bool publish_ahs_ready,
                                                      const char *manufacturer) {
    NativeIOA2Config resolved = {};
    if (!native_ioa2_actuator_config_from_ops(ops, publish_ahs_ready, manufacturer, &resolved)) {
        return EINVAL;
    }
    return publishActuatorResolved(resolved);
}

extern "C" int native_ioa2_audio_publish_into(const struct NativeIOA2Config *cfg,
                                              struct NativeIOA2SharedState *external_state) {
    NativeIOA2Config resolved = {};
    if (!native_ioa2_config_normalize(cfg, &resolved)) {
        return EINVAL;
    }

    IOLock *lk = getPublishLock();
    if (!lk) return ENOMEM;
    IOLockLock(lk);

    NativeIOA2AudioPublishPlan plan = {};
    native_ioa2_publish_plan_audio(&gPublishState, &resolved, &plan);
    if (plan.already_published) {
        IOLockUnlock(lk);
        return 0;
    }
    if (!initTimebase()) {
        IOLockUnlock(lk);
        return EIO;
    }
    if (!registerMetaClassOnce()) {
        IOLockUnlock(lk);
        return ENODEV;
    }

    IOService *provider = IOService::getPlatform();
    if (!provider) {
        IOLockUnlock(lk);
        return ENODEV;
    }

    NativeIOA2SharedState *prevState = currentState();
    NativeIOA2SharedState *targetState = external_state ? external_state : &gDefaultState;
    if (targetState != prevState) {
        if (plan.preserve_existing_actuator) {
            targetState->actuator_ring = prevState->actuator_ring;
            targetState->actuator_running = __atomic_load_n(&prevState->actuator_running, __ATOMIC_ACQUIRE);
            targetState->actuator_anchor_host = __atomic_load_n(&prevState->actuator_anchor_host, __ATOMIC_ACQUIRE);
            targetState->actuator_starts = __atomic_load_n(&prevState->actuator_starts, __ATOMIC_RELAXED);
            targetState->actuator_envelopes = __atomic_load_n(&prevState->actuator_envelopes, __ATOMIC_RELAXED);
            targetState->actuator_peak = __atomic_load_n(&prevState->actuator_peak, __ATOMIC_RELAXED);
        }
        __atomic_store_n(&gState, targetState, __ATOMIC_RELEASE);
    }

    gConfig = resolved;
    if (resolved.service_counters) {
        __atomic_store_n(&gServiceCounters, resolved.service_counters, __ATOMIC_RELEASE);
    }
    if (resolved.on_endpoint_active) {
        installEndpointActiveCallbackLocked(resolved.on_endpoint_active, resolved.on_endpoint_active_ctx);
    }
    const NativeIOA2Slew audioSlew = slewFromConfig(resolved);

    const bool wantSpk = (plan.create_audio_mask & NATIVE_IOA2_EP_SPEAKER) != 0u;
    const bool wantRcv = (plan.create_audio_mask & NATIVE_IOA2_EP_RECEIVER) != 0u;
    const bool wantMic = (plan.create_audio_mask & NATIVE_IOA2_EP_MIC) != 0u;

    int16_t *spkBuf = wantSpk ? allocRing(0, resolved.speaker_channels) : nullptr;
    int16_t *rcvBuf = wantRcv ? allocRing(1, resolved.receiver_channels) : nullptr;
    int16_t *micBuf = wantMic ? allocRing(2, resolved.mic_channels) : nullptr;
    if ((wantSpk && !spkBuf) || (wantRcv && !rcvBuf) || (wantMic && !micBuf)) {
        cleanupAudioPublishFailureLocked(prevState, plan.preserve_existing_actuator);
        IOLockUnlock(lk);
        return ENOMEM;
    }

    targetState->speaker_ring = spkBuf;
    targetState->receiver_ring = rcvBuf;
    targetState->mic_ring = micBuf;
    if (!plan.preserve_existing_actuator) {
        targetState->actuator_ring = nullptr;
    }
    targetState->wanted_route = resolved.initial_route;
    targetState->active_route = resolved.initial_route;
    targetState->speaker_volume = 100u;
    targetState->receiver_volume = 100u;

    ensureTickCallAllocatedLocked();

    const char *mfg = resolved.manufacturer;
    NativeIOA2Device *epSpk = wantSpk ? createEndpoint(provider, EndpointKind::Speaker, gRingMems[0], resolved.speaker_channels, mfg, audioSlew) : nullptr;
    NativeIOA2Device *epRcv = wantRcv ? createEndpoint(provider, EndpointKind::Receiver, gRingMems[1], resolved.receiver_channels, mfg, audioSlew) : nullptr;
    NativeIOA2Device *epMic = wantMic ? createEndpoint(provider, EndpointKind::HPMic, gRingMems[2], resolved.mic_channels, mfg, audioSlew) : nullptr;
    __atomic_store_n(&gEndpoints[0], epSpk, __ATOMIC_RELEASE);
    __atomic_store_n(&gEndpoints[1], epRcv, __ATOMIC_RELEASE);
    __atomic_store_n(&gEndpoints[2], epMic, __ATOMIC_RELEASE);
    if ((wantSpk && !epSpk) || (wantRcv && !epRcv) || (wantMic && !epMic)) {
        printf("NativeIOA2: endpoint creation failed spk=%p rcv=%p mic=%p\n",
               epSpk, epRcv, epMic);
        cleanupAudioPublishFailureLocked(prevState, plan.preserve_existing_actuator);
        IOLockUnlock(lk);
        return EIO;
    }

    bool actuatorCreated = false;
    if (plan.create_actuator) {
        if (createActuatorEndpointLocked(provider, resolved, audioSlew) == 0) {
            actuatorCreated = true;
        }
    }

    bool ahsCreated = false;
    if (plan.create_ahs_notifier && __atomic_load_n(&gEndpoints[3], __ATOMIC_ACQUIRE) != nullptr) {
        ahsCreated = publishAhsNotifierLocked(provider);
    }

    native_ioa2_publish_commit_audio(&gPublishState, plan.create_audio_mask, actuatorCreated, ahsCreated);
    __atomic_store_n(&gWithdrawn, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudioPublished, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&targetState->published, 1u, __ATOMIC_RELEASE);
    setServiceCounter(0u, 1);

    if (__atomic_load_n(&targetState->speaker_running, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&targetState->receiver_running, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&targetState->mic_running, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&targetState->actuator_running, __ATOMIC_ACQUIRE)) {
        armTickCall();
    }

    const bool hasAct = __atomic_load_n(&gHasActuator, __ATOMIC_ACQUIRE) != 0u;
    printf("NativeIOA2: published IOAudio2Device endpoints (%s%s%s%s) ring=%u slew=%u ahs_notifier=%u\n",
           wantSpk ? "Speaker" : "",
           wantRcv ? (wantSpk ? ", Receiver" : "Receiver") : "",
           wantMic ? ((wantSpk || wantRcv) ? ", HPMic" : "HPMic") : "",
           hasAct ? (plan.preserve_existing_actuator ? ", Actuator(existing)" : ", Actuator") : "",
           unsigned(NATIVE_IOA2_RING_FRAMES),
           unsigned(audioSlew.enabled),
           gAhsNotifier ? 1u : 0u);
    IOLockUnlock(lk);
    return 0;
}

extern "C" int native_ioa2_audio_publish(const struct NativeIOA2Config *cfg) {
    return native_ioa2_audio_publish_into(cfg, nullptr);
}

extern "C" void native_ioa2_audio_withdraw(void) {
    __atomic_store_n(&gWithdrawn, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudioPublished, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gActuatorPublished, 0u, __ATOMIC_RELEASE);
    NativeIOA2SharedState *st = currentState();
    __atomic_store_n(&st->published, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&st->speaker_running, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&st->receiver_running, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&st->mic_running, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&st->actuator_running, 0u, __ATOMIC_RELEASE);
    if (__atomic_load_n(&gHasActuator, __ATOMIC_ACQUIRE) != 0u && gActuatorCfg.ops.cancel) {
        gActuatorCfg.ops.cancel(gActuatorCfg.ops.ctx);
    }
    thread_call_t call = __atomic_load_n(&gTickCall, __ATOMIC_ACQUIRE);
    if (call) thread_call_cancel(call);
    __atomic_store_n(&gTickArmed, 0u, __ATOMIC_RELEASE);
    setServiceCounter(0u, 0);
}

extern "C" void native_ioa2_audio_tick(void) {
    if (!anyEndpointActive()) return;
    for (unsigned i = 0; i < 4; ++i) {
        if (NativeIOA2Device *ep = __atomic_load_n(&gEndpoints[i], __ATOMIC_ACQUIRE)) {
            ep->tickZeroTimeStamp();
        }
    }
    if (NativeIOA2Device *act = __atomic_load_n(&gEndpoints[3], __ATOMIC_ACQUIRE)) {
        act->consumeActuatorRing();
    }
}

extern "C" void native_ioa2_on_output_dma(uint32_t route, uint64_t dma_frames, uint64_t now_host) {
    if (!audioEndpointsActive()) return;
    if (route == NATIVE_IOA2_ROUTE_RECEIVER) {
        if (NativeIOA2Device *ep = __atomic_load_n(&gEndpoints[1], __ATOMIC_ACQUIRE)) {
            ep->onHardwareDma(dma_frames, now_host);
        }
    } else if (route == NATIVE_IOA2_ROUTE_SPEAKER) {
        if (NativeIOA2Device *ep = __atomic_load_n(&gEndpoints[0], __ATOMIC_ACQUIRE)) {
            ep->onHardwareDma(dma_frames, now_host);
        }
    }
}

extern "C" void native_ioa2_on_input_dma(uint64_t dma_frames, uint64_t now_host) {
    if (!audioEndpointsActive()) return;
    if (NativeIOA2Device *ep = __atomic_load_n(&gEndpoints[2], __ATOMIC_ACQUIRE)) {
        ep->onHardwareDma(dma_frames, now_host);
    }
}

extern "C" uint64_t native_ioa2_client_output_pos(uint32_t route) {
    if (!audioEndpointsActive()) return 0;
    if (route == NATIVE_IOA2_ROUTE_RECEIVER) {
        NativeIOA2Device *ep = __atomic_load_n(&gEndpoints[1], __ATOMIC_ACQUIRE);
        return ep ? ep->clientOutputPos() : 0;
    }
    if (route == NATIVE_IOA2_ROUTE_SPEAKER) {
        NativeIOA2Device *ep = __atomic_load_n(&gEndpoints[0], __ATOMIC_ACQUIRE);
        return ep ? ep->clientOutputPos() : 0;
    }
    return 0;
}
