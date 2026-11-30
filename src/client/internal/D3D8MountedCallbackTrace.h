// BFVR internal opt-in diagnostics: mounted-callback trace.
//
// Default-off. Enabled only when BFVR_MOUNTED_CALLBACK_TRACE=1 AND normal/deep
// runtime diagnostics are active. It records lightweight metadata (no poses,
// matrices, or addresses) for the RenderView setter, getFrustum, and UpdatePose
// measured callbacks, and drains them once per frame at the pinned successful
// Present boundary via MountedCallbackTraceDrain (which is handed the existing
// narrow log callback).
//
// Buffer order / schema:
//   - Fixed write-once buffer of kCapacity=256 slots, index = reservation order.
//   - The one-shot TRACE_START owns slot 0 under the single atomic start CAS; all
//     other recording is enabled only after its ready flag is published, so
//     TRACE_START is always first.
//   - Each event's ordinal == slot index + 1 (reservation order). This is NOT a
//     proof of request-publication order and the sampled seq is only the value
//     read at sample time.
//   - entryToken pairs a setter/frustum entry (token = its slot+1) with its
//     return. At capacity a return may be dropped, leaving an entry with no
//     matching return; that is expected and recognizable by the missing token.
//   - The buffer is process-lifetime and never reset (no ClearPose/DisableAnd
//     Remove reset, no slot invalidation); a cap marker notes the tail may be
//     incomplete.
//
// Event line format:
//   MCT type=<TYPE> ordinal=<n> thread=<tid> seq=<reqSeq> entryToken=<tok>
//   MCT type=TRACE_START ... note=sampleDoesNotImplyCoherentPose
//   MCT_CAP capReached=1 capacity=256 note=tailMayBeIncomplete returnsMayBeMissing
#pragma once

#include <cstdint>
#include <atomic>

namespace bfvr
{
namespace diagnostics
{

// Narrow log sink handed to the drain (same shape as D3D8ObserverCallbacks::appendLog).
using MountedCallbackTraceLogFn = void (*)(const wchar_t* message);

// Arm/disarm the trace. Called once at hook init with the resolved enable flag
// (BFVR_MOUNTED_CALLBACK_TRACE=1 AND normal/deep diagnostics). Re-arm/disarm is
// accepted; captured data is never reset. Default off.
void MountedCallbackTraceArm(bool enabled) noexcept;

// True when armed (env + diagnostics gating satisfied).
bool MountedCallbackTraceArmed() noexcept;

// One-shot start: call from the existing RenderView setter once it observes a
// valid occupied mounted weapon station. Reuses the already-computed station
// observation; performs no additional reads. Omits the trigger (start event) if
// the observation cannot be paired (station invalid), and starts at most once
// per process lifetime.
void MountedCallbackTraceMaybeStartOnMountedStation(bool stationValid) noexcept;

// Record UpdatePose after its existing request-sequence publication.
void MountedCallbackTraceRecordUpdatePose(long sequence) noexcept;

// Setter entry/return. Begin returns a non-zero entry token; pass it to End so
// the return can be matched to its entry. A zero token means no entry was
// recorded (trace not yet started) and End is a no-op.
unsigned int MountedCallbackTraceBeginSetter(long sequence) noexcept;
void MountedCallbackTraceEndSetter(long sequence, unsigned int entryToken) noexcept;

// Frustum (getFrustum) entry/return, same token pairing as the setter.
unsigned int MountedCallbackTraceBeginFrustum(long sequence) noexcept;
void MountedCallbackTraceEndFrustum(long sequence, unsigned int entryToken) noexcept;

// One drain owner at the pinned successful Present boundary (D3D device thread,
// active state 2). Preserves slot order, processes a small bounded batch outside
// any measured callback, and emits one explicit cap/drop marker.
void MountedCallbackTraceDrain(MountedCallbackTraceLogFn log) noexcept;

// Separate, default-off pre-cull shadow. Exact opt-in is documented at arm site.
// First occupied setter owns it; fixed 96-sample write-once PRE/CONFIRM buffer.
// PRE records source validity/seat match; CONFIRM compares the existing setter
// seat and exact matrix bytes. An absent CONFIRM is MISSING offline.
void MountedCallbackTraceArmPreCull(bool enabled) noexcept;
void MountedCallbackTracePreCullFrustumSample(
    long sequence, const std::atomic<bool>* sourceValid) noexcept;
void MountedCallbackTracePreCullSetterConfirm(
    long sequence,
    std::uint32_t epoch,
    bool stationValid,
    const void* controlObject,
    const float* stationWorld16) noexcept;
std::uint32_t MountedCallbackTracePreCullEpoch() noexcept;
void MountedCallbackTraceInvalidatePreCull(bool disable) noexcept;

// RAII scopes used by the measured callbacks; forward to the entry/return
// helpers above. The wrapper samples the armed state at the point of construction
// and passes it as `active`: when false the scope is inactive and performs no
// Begin/End, so a value sampled while disarmed (e.g. a fabricated seq=0) can
// never be emitted. Construction is cheap when the trace is disabled (one atomic
// load, no buffer write). These must live only in SEH-free wrappers: the
// underlying hook functions contain __try and MSVC C2712 forbids a non-trivial
// destructor there, so the wrapper owns the scope and delegates the SEH body.
struct MountedCallbackTraceSetterScope
{
    bool active;
    long sequence;
    unsigned int entryToken;
    explicit MountedCallbackTraceSetterScope(long seq, bool isActive) noexcept
        : active(isActive),
          sequence(seq),
          entryToken(isActive ? MountedCallbackTraceBeginSetter(seq) : 0u)
    {
    }
    ~MountedCallbackTraceSetterScope() noexcept
    {
        if (active)
        {
            MountedCallbackTraceEndSetter(sequence, entryToken);
        }
    }
    MountedCallbackTraceSetterScope(const MountedCallbackTraceSetterScope&) = delete;
    MountedCallbackTraceSetterScope& operator=(
        const MountedCallbackTraceSetterScope&) = delete;
};

struct MountedCallbackTraceFrustumScope
{
    bool active;
    long sequence;
    unsigned int entryToken;
    explicit MountedCallbackTraceFrustumScope(long seq, bool isActive) noexcept
        : active(isActive),
          sequence(seq),
          entryToken(isActive ? MountedCallbackTraceBeginFrustum(seq) : 0u)
    {
    }
    ~MountedCallbackTraceFrustumScope() noexcept
    {
        if (active)
        {
            MountedCallbackTraceEndFrustum(sequence, entryToken);
        }
    }
    MountedCallbackTraceFrustumScope(const MountedCallbackTraceFrustumScope&) = delete;
    MountedCallbackTraceFrustumScope& operator=(
        const MountedCallbackTraceFrustumScope&) = delete;
};

} // namespace diagnostics
} // namespace bfvr
