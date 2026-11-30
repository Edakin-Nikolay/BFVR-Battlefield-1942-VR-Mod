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

#include <windows.h>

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
    // Drain already-captured data even if later disarmed: gated on captured state
    // (gStarted), not on the current armed admission, so no event is lost.
    if (gStarted.load(std::memory_order_acquire) == 0)
    {
        return;
    }
    std::uint32_t drained = 0;
    while (drained < kDrainBatch)
    {
        const std::uint32_t idx = gDrainCursor.load(std::memory_order_relaxed);
        if (idx >= kCapacity)
        {
            break;
        }
        MctEvent& e = gEvents[idx];
        if (e.ready.load(std::memory_order_acquire) == 0)
        {
            // Not yet published; preserve slot order and retry next frame.
            break;
        }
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

} // namespace diagnostics
} // namespace bfvr
