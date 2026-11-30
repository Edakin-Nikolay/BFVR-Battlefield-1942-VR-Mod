#pragma once
#include <cstdint>
namespace bfvr::stereo
{
// Pure single-owner no-runtime gate for ONE XR frame request; correct-thread host gates every call.
// Owner supplies a positive monotonic request sequence per epoch plus proof to choose a mode. Stores
// only tiny POD decision state; never copies pose matrices; asserts no game-object lifetime. No GPU/UI
// privacy, atomics, transport, runtime, or comfort claims. Explicit host eligibility/provenance required;
// no runtime wiring. Dispatch: Inactive/Discard never publish; Native/Experimental from Begin/Check only
// select the callback pose, and only a matching one-shot Finalize may return publish authorization.
enum class MountedStickFrameDecision : std::uint8_t
{
    Inactive = 0,     // no active request, or rejected/nonmatching call
    Native = 1,       // publish native (fallback) data
    Experimental = 2, // publish experimental data
    Discard = 3,      // drop request; never publish anything for it
};
// Owner proof; policy derives mode, validates no lifetime.
struct MountedStickFrameEvidence
{
    std::uint64_t seatGeneration = 0; // session-local seat generation; 0 = none
    bool poseComplete = false;        // owner-validated complete eligible pose
};
// Default construction = NEW transport epoch (high water 0, idle); only at a genuine epoch change.
// sequenceHighWater is the monotonic accepted high water; while a request is active
// (decision != Inactive) it also holds that request's sequence key. capturedSeatGeneration
// is the begin-seat, used only for Experimental within-request mismatch.
struct MountedStickFrameGateState
{
    std::uint64_t sequenceHighWater = 0;
    MountedStickFrameDecision decision = MountedStickFrameDecision::Inactive;
    std::uint64_t capturedSeatGeneration = 0;
};
// Open request (no active request). Only a fresh higher sequence accepted; duplicates/older
// and an already-active gate return Inactive, no mutation. Native when not fully eligible;
// Experimental only with nonzero seatGeneration + complete pose. No later Native->Experimental upgrade.
[[nodiscard]] inline MountedStickFrameDecision BeginMountedStickFrame(
    MountedStickFrameGateState& state,
    std::uint64_t requestSequence,
    const MountedStickFrameEvidence& evidence) noexcept
{
    if (state.decision != MountedStickFrameDecision::Inactive ||
        requestSequence == 0 || requestSequence <= state.sequenceHighWater)
        return MountedStickFrameDecision::Inactive;
    const bool eligible = evidence.seatGeneration != 0 && evidence.poseComplete;
    state.decision = eligible ? MountedStickFrameDecision::Experimental
                             : MountedStickFrameDecision::Native;
    state.sequenceHighWater = requestSequence;
    state.capturedSeatGeneration = evidence.seatGeneration;
    return state.decision;
}
// Query open decision for a matching consumer; nonmatching/missing/stale return Inactive and
// never authorize publication or mutate state; matching ones observe the same stored decision.
[[nodiscard]] inline MountedStickFrameDecision CheckMountedStickFrame(
    const MountedStickFrameGateState& state,
    std::uint64_t requestSequence) noexcept
{
    if (state.decision == MountedStickFrameDecision::Inactive ||
        requestSequence != state.sequenceHighWater)
        return MountedStickFrameDecision::Inactive;
    return state.decision;
}
// Re-check proof during before/mid callbacks for an experimental request. Loss of eligibility
// (incomplete pose) or seat mismatch (0/changed) latches Discard even if proof returns. Native
// unaffected; mismatched ignored.
[[nodiscard]] inline MountedStickFrameDecision VetoMountedStickFrame(
    MountedStickFrameGateState& state,
    std::uint64_t requestSequence,
    const MountedStickFrameEvidence& evidence) noexcept
{
    if (state.decision == MountedStickFrameDecision::Inactive ||
        requestSequence != state.sequenceHighWater)
        return MountedStickFrameDecision::Inactive;
    if (state.decision == MountedStickFrameDecision::Experimental)
    {
        const bool lost = evidence.seatGeneration == 0 ||
            evidence.seatGeneration != state.capturedSeatGeneration ||
            !evidence.poseComplete;
        if (lost) state.decision = MountedStickFrameDecision::Discard;
    }
    return state.decision;
}
// Flip decision to Inactive and clear seat; high water preserved so the consumed sequence cannot
// reopen. Used once inside Finalize.
inline void ClearMountedStickFrame(MountedStickFrameGateState& state) noexcept
{
    state.decision = MountedStickFrameDecision::Inactive;
    state.capturedSeatGeneration = 0;
}
// One-shot close of the matching request. Re-checks proof via Veto (matching only) before consuming,
// so eligibility loss at finalization is caught even if the caller skipped an earlier veto (Native
// unaffected); then clears and returns the decision (Native/Experimental/Discard) as publish authorization.
// Nonmatching/missing/stale return Inactive and never mutate state.
[[nodiscard]] inline MountedStickFrameDecision FinalizeMountedStickFrame(
    MountedStickFrameGateState& state,
    std::uint64_t requestSequence,
    const MountedStickFrameEvidence& evidence) noexcept
{
    const MountedStickFrameDecision rechecked =
        VetoMountedStickFrame(state, requestSequence, evidence);
    if (rechecked == MountedStickFrameDecision::Inactive)
        return MountedStickFrameDecision::Inactive; // nonmatching: no mutation
    ClearMountedStickFrame(state);
    return rechecked;
}
} // namespace bfvr::stereo
