// BFVR mounted-callback trace implementation (BFVR_MOUNTED_CALLBACK_TRACE, default
// off). See D3D8MountedCallbackTrace.h for schema and lifetime notes.
//
// Design invariants:
//  - Fixed, write-once, process-lifetime buffer of kCapacity=256 slots. No ring
//    reuse, never reset on Impl ClearPose/DisableAndRemove. Fully independent of
//    the D3D8RenderViewPoseHook Impl, so the drain cannot dangle after the hook
//    object is torn down.
//  - TRACE_START owns slot 0 under the single atomic start CAS; other recording
//    is gated by gRecording, published only after TRACE_START's ready flag. Thus
//    slot 0 / ordinal 1 is always TRACE_START and order is preserved by slot.
//  - Reservation saturates at the final slot: once the counter reaches capacity
//    no further fetch_add occurs and no (potentially unbounded) drop counter is
//    incremented; the cap marker simply notes the tail may be incomplete.
//  - Measured callbacks (UpdatePose/setter/frustum) perform only atomic ops and
//    GetCurrentThreadId. No synchronous I/O, allocation, or locking. All logging
//    happens in the drain, outside measured callbacks.
#include "client/internal/D3D8MountedCallbackTrace.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cwchar>
#include <iterator>
#include <cstring>

#include <windows.h>

#include "client/MountedWeaponAimResolver.h"

namespace bfvr
{
namespace diagnostics
{

namespace
{
constexpr std::size_t kCapacity = 256;
constexpr std::size_t kDrainBatch = 24;

enum class MctType : std::uint8_t
{
    TraceStart = 0,
    UpdatePose = 1,
    SetterEntry = 2,
    SetterReturn = 3,
    FrustumEntry = 4,
    FrustumReturn = 5,
};

struct MctEvent
{
    std::uint8_t type;
    std::uint32_t ordinal; // == slot index + 1 (reservation order, not request order)
    DWORD threadId;
    long sequence;         // sampled request.sequence at sample time (-1 for start)
    std::uint32_t entryToken; // entry slot+1 for pairing; 0 = unpaired/none
    std::atomic<std::uint8_t> ready{0};
};

// Process-lifetime, write-once buffer. Never freed and never reset by Impl
// ClearPose/DisableAndRemove, and never reset on re-arm/disarm or hook
// re-creation, so the drain cannot dangle and no stale slot is replayed. No
// observation (e.g., stationValid) is retained across the lifecycle: the one-shot
// start fires from the passed-in flag and the buffer is never invalidated.
MctEvent gEvents[kCapacity] = {};
std::atomic<std::uint32_t> gReserved{0};
std::atomic<std::uint32_t> gDrainCursor{0};
std::atomic<std::uint32_t> gArmed{0};
std::atomic<std::uint32_t> gStarted{0};
// Recording of non-start events is enabled only after TRACE_START is published.
std::atomic<std::uint32_t> gRecording{0};
std::atomic<std::uint32_t> gCapped{0};
std::atomic<std::uint32_t> gCapMarkerEmitted{0};

const wchar_t* TypeName(std::uint8_t type)
{
    switch (type)
    {
        case static_cast<std::uint8_t>(MctType::TraceStart):
            return L"TRACE_START";
        case static_cast<std::uint8_t>(MctType::UpdatePose):
            return L"UPDATE_POSE";
        case static_cast<std::uint8_t>(MctType::SetterEntry):
            return L"SETTER_ENTRY";
        case static_cast<std::uint8_t>(MctType::SetterReturn):
            return L"SETTER_RETURN";
        case static_cast<std::uint8_t>(MctType::FrustumEntry):
            return L"FRUSTUM_ENTRY";
        case static_cast<std::uint8_t>(MctType::FrustumReturn):
            return L"FRUSTUM_RETURN";
        default:
            return L"?";
    }
}

// Saturating reservation: returns a slot index < kCapacity, or kCapacity (a
// sentinel meaning "dropped") once the buffer is full. After capacity is
// reached no further fetch_add is performed, so counts cannot grow unbounded.
std::uint32_t Reserve()
{
    std::uint32_t idx = gReserved.load(std::memory_order_relaxed);
    for (;;)
    {
        if (idx >= kCapacity)
        {
            gCapped.store(1, std::memory_order_relaxed);
            return static_cast<std::uint32_t>(kCapacity);
        }
        if (gReserved.compare_exchange_weak(
                idx,
                idx + 1,
                std::memory_order_relaxed,
                std::memory_order_relaxed))
        {
            return idx;
        }
        // idx reloaded by CAS failure; retry.
    }
}

// Publish one non-start event. Returns the entry token (slot+1) for entry events.
std::uint32_t Emit(MctType type, long sequence, std::uint32_t entryToken)
{
    // Admit only while armed AND actively recording. If disarmed during startup
    // (gStarted set but gArmed cleared), no new events are written; previously
    // captured records still drain (drain is gated on gStarted, not gArmed).
    if (gArmed.load(std::memory_order_acquire) == 0 ||
        gRecording.load(std::memory_order_acquire) == 0)
    {
        return 0;
    }
    const std::uint32_t idx = Reserve();
    if (idx >= kCapacity)
    {
        return 0;
    }
    MctEvent& e = gEvents[idx];
    e.type = static_cast<std::uint8_t>(type);
    e.ordinal = idx + 1;
    e.threadId = GetCurrentThreadId();
    e.sequence = sequence;
    e.entryToken = (type == MctType::SetterEntry ||
                    type == MctType::FrustumEntry)
        ? (idx + 1)
        : entryToken;
    e.ready.store(1, std::memory_order_release);
    return (type == MctType::SetterEntry ||
            type == MctType::FrustumEntry)
        ? (idx + 1)
        : 0;
}
} // namespace

namespace
{
constexpr std::size_t kPcSamples = 96;
constexpr std::size_t kPcCapacity = 1 + 2 * kPcSamples;
constexpr DWORD kPcIntervalMs = 150;
enum class PcType : std::uint8_t { Start, Pre, Confirm, Terminal };
struct PcEvent {
    PcType type{};
    long sequence = 0;
    std::uint8_t seat = 0;
    std::uint8_t matrix = 0;
    std::uint8_t source = 0;
    std::atomic<std::uint8_t> ready{0};
};
PcEvent gPcEvents[kPcCapacity] = {};
std::atomic<std::uint32_t> gPcCount{0}, gPcDrain{0};
constexpr std::uint32_t kPcBusy = 0x80000000u;
constexpr std::uint32_t kPcClaimed = 0x80000000u;
std::atomic<std::uint32_t> gPcArmed{0};
std::atomic<DWORD> gPcOwner{0};
std::atomic<std::uint32_t> gPcAdmission{0}; // busy bit + first terminal reason
std::atomic<std::uint32_t> gPcStarted{0};
std::atomic<std::uint32_t> gPcAttempts{0};
std::atomic<std::uint32_t> gPcStopReported{0};
std::atomic<std::uint32_t> gPcCaptureState{1}; // epoch + claimed bit; epoch never wraps
bool gPcRefValid = false;
std::uintptr_t gPcRefSeat = 0;
float gPcRefMatrix[16] = {};
long gPcStartSeq = 0, gPcHighSeq = 0, gPcPendingSeq = 0;
DWORD gPcLastSample = 0;

bool PcOwnerStillCurrent(DWORD tid) noexcept
{
    return tid != 0 && gPcOwner.load(std::memory_order_acquire) == tid;
}
bool PcStopped() noexcept
{
    return (gPcAdmission.load(std::memory_order_acquire) & ~kPcBusy) != 0;
}
bool PcEnter() noexcept
{
    auto state = gPcAdmission.load(std::memory_order_acquire);
    return state == 0 && gPcAdmission.compare_exchange_strong(
        state, kPcBusy, std::memory_order_acq_rel);
}
void PcLeave() noexcept
{
    gPcAdmission.fetch_and(~kPcBusy, std::memory_order_release);
}
struct PcGuard
{
    bool entered = false;
    ~PcGuard() { if (entered) PcLeave(); }
};
void PcStop(std::uint32_t reason) noexcept;
bool PcPublish(PcType type, long seq, std::uint8_t seat = 0,
               std::uint8_t matrix = 0, std::uint8_t source = 0) noexcept
{
    if (gPcAdmission.load(std::memory_order_acquire) != kPcBusy) return false;
    const std::uint32_t i = gPcCount.load(std::memory_order_relaxed);
    if (i >= kPcCapacity) {
        PcStop(3);
        return false;
    }
    PcEvent& e = gPcEvents[i];
    e.type = type; e.sequence = seq; e.seat = seat; e.matrix = matrix; e.source = source;
    if (gPcAdmission.load(std::memory_order_acquire) != kPcBusy) return false;
    e.ready.store(1, std::memory_order_release);
    gPcCount.store(i + 1, std::memory_order_release);
    return true;
}
void PcStop(std::uint32_t reason) noexcept
{
    gPcArmed.store(0, std::memory_order_release);
    auto state = gPcAdmission.load(std::memory_order_acquire);
    while ((state & ~kPcBusy) == 0 &&
           !gPcAdmission.compare_exchange_weak(
               state, (state & kPcBusy) | reason, std::memory_order_acq_rel)) {}
}
const wchar_t* PcName(PcType t) noexcept
{
    switch (t) {
    case PcType::Start: return L"START";
    case PcType::Pre: return L"PRE";
    case PcType::Confirm: return L"CONFIRM";
    default: return L"TERMINAL";
    }
}
} // namespace

// Forward declaration (external linkage) so MountedCallbackTraceDrain can call it.
void MountedCallbackTracePreCullDrain(MountedCallbackTraceLogFn log) noexcept;

void MountedCallbackTraceArm(bool enabled) noexcept
{
    gArmed.store(enabled ? 1u : 0u, std::memory_order_release);
}

bool MountedCallbackTraceArmed() noexcept
{
    return gArmed.load(std::memory_order_acquire) != 0;
}

void MountedCallbackTraceMaybeStartOnMountedStation(bool stationValid) noexcept
{
    if (gArmed.load(std::memory_order_acquire) == 0)
    {
        return;
    }
    if (!stationValid)
    {
        // Cannot pair the trigger to a valid occupied mounted station; omit it.
        return;
    }
    // One-shot start: the successful CAS owns the start. Reserve slot 0 for
    // TRACE_START (no other event reserves before gRecording is set), publish it,
    // then enable other recording.
    std::uint32_t expected = 0;
    if (gStarted.compare_exchange_strong(
            expected, 1u, std::memory_order_acq_rel))
    {
        const std::uint32_t idx = Reserve(); // == 0 under start ownership
        MctEvent& e = gEvents[idx];
        e.type = static_cast<std::uint8_t>(MctType::TraceStart);
        e.ordinal = idx + 1;
        e.threadId = GetCurrentThreadId();
        e.sequence = -1;
        e.entryToken = 0;
        e.ready.store(1, std::memory_order_release);
        gRecording.store(1, std::memory_order_release);
    }
}

void MountedCallbackTraceRecordUpdatePose(long sequence) noexcept
{
    Emit(MctType::UpdatePose, sequence, 0);
}

unsigned int MountedCallbackTraceBeginSetter(long sequence) noexcept
{
    return Emit(MctType::SetterEntry, sequence, 0);
}

void MountedCallbackTraceEndSetter(
    long sequence,
    unsigned int entryToken) noexcept
{
    if (entryToken == 0)
    {
        // No matching entry recorded (trace started after this call's entry, or
        // never started): do not emit an unpaired return.
        return;
    }
    Emit(MctType::SetterReturn, sequence, entryToken);
}

unsigned int MountedCallbackTraceBeginFrustum(long sequence) noexcept
{
    return Emit(MctType::FrustumEntry, sequence, 0);
}

void MountedCallbackTraceEndFrustum(
    long sequence,
    unsigned int entryToken) noexcept
{
    if (entryToken == 0)
    {
        return;
    }
    Emit(MctType::FrustumReturn, sequence, entryToken);
}

void MountedCallbackTraceDrain(MountedCallbackTraceLogFn log) noexcept
{
    if (log == nullptr)
    {
        return;
    }
    if (gStarted.load(std::memory_order_acquire) != 0)
    {
        std::uint32_t drained = 0;
        while (drained < kDrainBatch)
        {
            const std::uint32_t idx = gDrainCursor.load(std::memory_order_relaxed);
            if (idx >= kCapacity) break;
            MctEvent& e = gEvents[idx];
            if (e.ready.load(std::memory_order_acquire) == 0) break;
            wchar_t message[256] = {};
            if (e.type == static_cast<std::uint8_t>(MctType::TraceStart))
            {
            _snwprintf_s(
                message,
                std::size(message),
                _TRUNCATE,
                L"MCT type=%ls ordinal=%lu thread=%lu seq=%ld entryToken=%u "
                L"note=sampleDoesNotImplyCoherentPose",
                TypeName(e.type),
                e.ordinal,
                e.threadId,
                e.sequence,
                e.entryToken);
            }
            else
            {
            _snwprintf_s(
                message,
                std::size(message),
                _TRUNCATE,
                L"MCT type=%ls ordinal=%lu thread=%lu seq=%ld entryToken=%u",
                TypeName(e.type),
                e.ordinal,
                e.threadId,
                e.sequence,
                e.entryToken);
            }
            log(message);
            gDrainCursor.store(idx + 1, std::memory_order_relaxed);
            ++drained;
        }
        if (gCapped.load(std::memory_order_relaxed) != 0 &&
            gCapMarkerEmitted.exchange(1u, std::memory_order_relaxed) == 0)
        {
        wchar_t cap[256] = {};
        _snwprintf_s(
            cap,
            std::size(cap),
            _TRUNCATE,
            L"MCT_CAP capReached=1 capacity=%lu "
            L"note=tailMayBeIncomplete returnsMayBeMissing. Trace stopped; "
            L"restart the process for another session.",
            static_cast<unsigned long>(kCapacity));
        log(cap);
        }
    }
    // Separate shadow drain at the same pinned Present boundary (neutral if unset).
    MountedCallbackTracePreCullDrain(log);
}

void MountedCallbackTraceArmPreCull(bool enabled) noexcept
{
    if (!enabled) {
        const bool wasArmed = gPcArmed.exchange(0, std::memory_order_acq_rel) != 0;
        if (wasArmed) PcStop(1);
    } else if (gPcOwner.load(std::memory_order_acquire) == 0 &&
               !PcStopped())
        gPcArmed.store(1, std::memory_order_release);
}

void MountedCallbackTracePreCullFrustumSample(
    long sequence, const std::atomic<bool>* sourceValid) noexcept
{
    if (gPcArmed.load(std::memory_order_acquire) == 0 || sequence <= 0) return;
    const DWORD tid = GetCurrentThreadId(), owner = gPcOwner.load(std::memory_order_acquire);
    if (owner != 0 && owner != tid) { PcStop(2); return; }
    if (!PcOwnerStillCurrent(tid) || gPcStarted.load(std::memory_order_acquire) == 0 ||
        PcStopped()) return;
    PcGuard guard{PcEnter()};
    if (!guard.entered) return;
    if (sequence <= gPcHighSeq) return;
    gPcHighSeq = sequence;
    if (gPcPendingSeq != 0 && sequence > gPcPendingSeq) {
        gPcPendingSeq = 0;
        if (gPcAttempts.load(std::memory_order_relaxed) >= kPcSamples) {
            PcStop(3);
            return;
        }
    }
    if (sequence <= gPcStartSeq || sequence <= 0) return;
    const DWORD now = GetTickCount();
    if (now - gPcLastSample < kPcIntervalMs) return;
    if (gPcAttempts.load(std::memory_order_relaxed) >= kPcSamples) {
        PcStop(3);
        return;
    }
    gPcAttempts.fetch_add(1, std::memory_order_relaxed);
    gPcLastSample = now;
    if (PcStopped() || !PcOwnerStillCurrent(tid)) return;
    const bool valid = sourceValid != nullptr &&
        sourceValid->load(std::memory_order_acquire);
    std::uint8_t seat = 0, src = valid ? 1u : 0u;
    if (valid) {
        LocalPlayerControlContext ctx = {};
        const bool ok = ReadLocalPlayerControlContext(ctx);
        const bool occupied = ok && ctx.alive && ctx.currentControlObject != nullptr &&
            ctx.currentControlObject != ctx.defaultControlObject;
        if (occupied) seat = ctx.currentControlObject ==
            reinterpret_cast<const void*>(gPcRefSeat) ? 1u : 2u;
    }
    if (!PcOwnerStillCurrent(tid) || PcStopped()) return;
    if (PcPublish(PcType::Pre, sequence, seat, 0, src)) gPcPendingSeq = sequence;
}

void MountedCallbackTracePreCullSetterConfirm(
    long sequence,
    std::uint32_t epoch,
    bool stationValid,
    const void* controlObject,
    const float* stationWorld16) noexcept
{
    if (gPcArmed.load(std::memory_order_acquire) == 0 || sequence <= 0) return;
    const DWORD tid = GetCurrentThreadId(), owner = gPcOwner.load(std::memory_order_acquire);
    if (owner == 0) {
        if (PcStopped() || epoch == 0 || !stationValid || controlObject == nullptr ||
            stationWorld16 == nullptr) return;
        PcGuard guard{PcEnter()};
        if (!guard.entered || PcStopped()) return;
        DWORD expected = 0;
        if (!gPcOwner.compare_exchange_strong(expected, tid, std::memory_order_acq_rel)) {
            if (expected != tid) PcStop(2);
            return;
        }
        if (!PcOwnerStillCurrent(tid) || PcStopped()) {
            DWORD claimed = tid;
            gPcOwner.compare_exchange_strong(
                claimed, 0, std::memory_order_release);
            return;
        }
        gPcStartSeq = sequence;
        gPcRefSeat = reinterpret_cast<std::uintptr_t>(controlObject);
        std::memcpy(gPcRefMatrix, stationWorld16, sizeof(gPcRefMatrix));
        gPcRefValid = true;
        std::uint32_t expectedCapture = epoch;
        if (!gPcCaptureState.compare_exchange_strong(
                expectedCapture, epoch | kPcClaimed, std::memory_order_acq_rel) ||
            PcStopped() || !PcOwnerStillCurrent(tid)) {
            DWORD claimed = tid;
            gPcOwner.compare_exchange_strong(
                claimed, 0, std::memory_order_release);
            return;
        }
        if (!PcPublish(PcType::Start, sequence, 1)) return;
        gPcStarted.store(1, std::memory_order_release);
        return;
    }
    if (owner != tid) { PcStop(2); return; }
    if (!PcOwnerStillCurrent(tid) || gPcStarted.load(std::memory_order_acquire) == 0 ||
        PcStopped()) return;
    PcGuard guard{PcEnter()};
    if (!guard.entered) return;
    if (sequence > gPcHighSeq) {
        gPcHighSeq = sequence;
        if (gPcPendingSeq != 0 && sequence > gPcPendingSeq) {
            gPcPendingSeq = 0;
            if (gPcAttempts.load(std::memory_order_relaxed) >= kPcSamples) {
                PcStop(3);
                return;
            }
        }
    }
    if (sequence <= gPcStartSeq || sequence != gPcPendingSeq) return;
    if (!PcOwnerStillCurrent(tid) || PcStopped()) return;
    std::uint8_t seat = stationValid && controlObject != nullptr
        ? (controlObject == reinterpret_cast<const void*>(gPcRefSeat) ? 1u : 2u) : 0u;
    std::uint8_t matrix = gPcRefValid && stationValid && stationWorld16 != nullptr
        ? (std::memcmp(stationWorld16, gPcRefMatrix, sizeof(gPcRefMatrix)) == 0 ? 1u : 2u) : 0u;
    if (!PcOwnerStillCurrent(tid) || PcStopped()) return;
    if (PcPublish(PcType::Confirm, sequence, seat, matrix)) {
        gPcPendingSeq = 0;
        if (gPcAttempts.load(std::memory_order_relaxed) >= kPcSamples)
            PcStop(3); // final attempt permits only its matched confirmation
    }
}

void MountedCallbackTraceInvalidatePreCull(bool disable) noexcept
{
    auto state = gPcCaptureState.load(std::memory_order_acquire);
    if ((state & kPcClaimed) != 0 ||
        (disable && gPcArmed.load(std::memory_order_acquire) != 0)) {
        PcStop(1);
        return;
    }
    if (gPcArmed.load(std::memory_order_acquire) == 0) return;
    for (;;) {
        if ((state & kPcClaimed) != 0) {
            PcStop(1);
            return;
        }
        if (state == (kPcClaimed - 1)) {
            PcStop(3); // epoch exhausted; never wrap into a valid stale token
            return;
        }
        if (gPcCaptureState.compare_exchange_weak(
                state, state + 1, std::memory_order_acq_rel)) return;
    }
}

std::uint32_t MountedCallbackTracePreCullEpoch() noexcept
{
    if (gPcArmed.load(std::memory_order_acquire) == 0) return 0;
    const auto state = gPcCaptureState.load(std::memory_order_acquire);
    return (state & kPcClaimed) == 0 ? state : 0;
}

// Separate shadow drain at the pinned Present boundary; neutral when unset.
void MountedCallbackTracePreCullDrain(MountedCallbackTraceLogFn log) noexcept
{
    if (log == nullptr)
    {
        return;
    }
    std::uint32_t n = 0;
    while (n++ < 24) {
        const auto i = gPcDrain.load(std::memory_order_relaxed);
        if (i >= gPcCount.load(std::memory_order_acquire)) break;
        PcEvent& e = gPcEvents[i];
        if (!e.ready.load(std::memory_order_acquire)) break;
        wchar_t msg[256] = {};
        _snwprintf_s(msg, std::size(msg), _TRUNCATE,
            L"MCT_PC type=%ls seq=%ld seatVsRef=%u bitsVsRef=%u sourceValid=%u "
            L"tail=%ls",
            PcName(e.type), e.sequence, e.seat, e.matrix, e.source,
            PcStopped() ? L"stop-race-inconclusive" : L"open");
        log(msg);
        gPcDrain.store(i + 1, std::memory_order_relaxed);
    }
    const auto state = gPcAdmission.load(std::memory_order_acquire);
    const auto reason = state & ~kPcBusy;
    if (reason != 0 && (state & kPcBusy) == 0 &&
        gPcStopReported.load(std::memory_order_acquire) == 0 &&
        gPcDrain.load(std::memory_order_acquire) == gPcCount.load(std::memory_order_acquire)) {
        wchar_t msg[128] = {};
        _snwprintf_s(msg, std::size(msg), _TRUNCATE,
            L"MCT_PC type=TERMINAL reason=%ls pendingMayBeMissing=1",
            reason == 1 ? L"stop" : reason == 2 ? L"foreign" : L"cap");
        log(msg);
        gPcStopReported.store(1, std::memory_order_release);
    }
}

} // namespace diagnostics
} // namespace bfvr
