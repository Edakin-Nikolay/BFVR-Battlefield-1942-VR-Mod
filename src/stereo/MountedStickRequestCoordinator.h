#pragma once

#include "stereo/MountedStickFrameGate.h"
#include "stereo/MountedCameraMath.h"

#include <atomic>
#include <cstdint>
namespace bfvr::stereo
{
enum class MountedStickRequestPhase : std::uint8_t { Cull, Setter };

struct MountedStickRequestEvidence
{
    MountedStickFrameEvidence proof{};
    bool snapshotComplete = false;
    Matrix4 cameraWorld{};
};
// Owner-only except Abort(token); host must synchronize callback lifetime before destruction.
class MountedStickRequestCoordinator
{
public:
    using FaultToken = std::uint64_t;

    [[nodiscard]] MountedStickFrameDecision Begin(
        std::uint64_t sequence, const MountedStickRequestEvidence& evidence) noexcept
    {
        if (gate_.decision != MountedStickFrameDecision::Inactive ||
            sequence == 0 || sequence <= gate_.sequenceHighWater)
            return MountedStickFrameDecision::Inactive;
        auto proof = evidence.proof;
        proof.poseComplete = proof.poseComplete && Valid(evidence);
        const auto decision = BeginMountedStickFrame(gate_, sequence, proof);
        if (decision == MountedStickFrameDecision::Inactive)
            return decision;
        snapshot_ = {};
        phases_ = 0;
        token_ = 0;
        if (decision == MountedStickFrameDecision::Experimental)
        {
            snapshot_ = evidence.cameraWorld;
            const auto token = NextToken();
            if (token == 0) gate_.decision = MountedStickFrameDecision::Discard;
            token_ = token;
            if (token != 0) fault_.store(Open(token), std::memory_order_release);
        }
        return gate_.decision;
    }
    [[nodiscard]] MountedStickFrameDecision Check(std::uint64_t sequence) const noexcept
    {
        return CheckMountedStickFrame(gate_, sequence);
    }
    [[nodiscard]] MountedStickFrameDecision Acknowledge(
        std::uint64_t sequence, MountedStickRequestPhase phase,
        const MountedStickRequestEvidence& evidence) noexcept
    {
        auto result = Check(sequence);
        if (result == MountedStickFrameDecision::Inactive)
            return gate_.decision == MountedStickFrameDecision::Inactive &&
                sequence > gate_.sequenceHighWater ? result : MountedStickFrameDecision::Discard;
        if (result == MountedStickFrameDecision::Native) return result;
        result = VetoMountedStickFrame(gate_, sequence, evidence.proof);
        if (result == MountedStickFrameDecision::Experimental && !Valid(evidence))
            gate_.decision = result = MountedStickFrameDecision::Discard;
        if (result == MountedStickFrameDecision::Experimental)
        {
            if (phase == MountedStickRequestPhase::Cull)
                phases_ |= 1u;
            else if (phase == MountedStickRequestPhase::Setter && (phases_ & 1u) != 0)
                phases_ |= 2u;
            else
                gate_.decision = result = MountedStickFrameDecision::Discard;
            // Owner calls only after successfully applying this stored matrix.
            if (result == MountedStickFrameDecision::Experimental &&
                !SamePose(snapshot_, evidence.cameraWorld))
                gate_.decision = result = MountedStickFrameDecision::Discard;
        }
        return result;
    }
    [[nodiscard]] FaultToken CapturedFaultToken(std::uint64_t sequence) const noexcept
    {
        return sequence == gate_.sequenceHighWater &&
            gate_.decision == MountedStickFrameDecision::Experimental ? token_ : 0;
    }
    [[nodiscard]] bool Snapshot(std::uint64_t sequence, Matrix4& cameraWorld) const noexcept
    {
        if (sequence != gate_.sequenceHighWater ||
            gate_.decision != MountedStickFrameDecision::Experimental)
            return false;
        cameraWorld = snapshot_;
        return true;
    }
    // Cross-thread-safe only with a previously captured token.
    [[nodiscard]] bool Abort(FaultToken token) noexcept
    {
        if (token == 0) return false;
        auto expected = Open(token);
        return fault_.compare_exchange_strong(
            expected, Latched(token), std::memory_order_acq_rel);
    }

    [[nodiscard]] MountedStickFrameDecision Finalize(
        std::uint64_t sequence, const MountedStickRequestEvidence& evidence) noexcept
    {
        auto result = Check(sequence);
        if (result == MountedStickFrameDecision::Inactive)
            return gate_.decision == MountedStickFrameDecision::Inactive &&
                (sequence > gate_.sequenceHighWater ||
                    (sequence == 0 && gate_.sequenceHighWater == 0))
                ? result : MountedStickFrameDecision::Discard;
        result = VetoMountedStickFrame(gate_, sequence, evidence.proof);
        if (result == MountedStickFrameDecision::Experimental &&
            (!Valid(evidence) || !SamePose(snapshot_, evidence.cameraWorld)))
            gate_.decision = result = MountedStickFrameDecision::Discard;
        if (result == MountedStickFrameDecision::Experimental && phases_ != 3u)
            gate_.decision = result = MountedStickFrameDecision::Discard;
        if (result == MountedStickFrameDecision::Experimental)
        {
            auto expected = Open(token_);
            if (!fault_.compare_exchange_strong(expected, Closed(token_), std::memory_order_acq_rel))
            {
                if (expected == Latched(token_))
                    static_cast<void>(fault_.compare_exchange_strong(expected, Closed(token_), std::memory_order_acq_rel));
                result = MountedStickFrameDecision::Discard;
            }
        }
        else if (token_ != 0)
        {
            CloseToken();
        }
        ClearMountedStickFrame(gate_);
        phases_ = 0;
        snapshot_ = {};
        token_ = 0;
        return result;
    }
    bool Cancel() noexcept
    {
        const bool mayHaveDirtiedUi =
            gate_.decision == MountedStickFrameDecision::Experimental ||
            gate_.decision == MountedStickFrameDecision::Discard;
        if (token_ != 0) CloseToken();
        ClearMountedStickFrame(gate_);
        phases_ = 0;
        snapshot_ = {};
        token_ = 0;
        return mayHaveDirtiedUi;
    }

    void ResetEpoch() noexcept
    {
        static_cast<void>(Cancel());
        gate_ = {};
    }
private:
    static constexpr FaultToken Open(FaultToken token) noexcept { return token << 2; }
    static constexpr FaultToken Latched(FaultToken token) noexcept { return (token << 2) | 1; }
    static constexpr FaultToken Closed(FaultToken token) noexcept { return (token << 2) | 2; }
    static bool Valid(const MountedStickRequestEvidence& e) noexcept
    {
        return e.snapshotComplete && IsD3D8MountedCameraPoseRigid(e.cameraWorld);
    }
    static bool SamePose(const Matrix4& a, const Matrix4& b) noexcept
    {
        for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) if (a.values[r][c] != b.values[r][c]) return false;
        return true;
    }
    FaultToken NextToken() noexcept
    {
        if (nextToken_ >= (UINT64_MAX >> 2)) return 0;
        ++nextToken_;
        return nextToken_;
    }
    void CloseToken() noexcept
    {
        auto expected = Open(token_);
        if (!fault_.compare_exchange_strong(expected, Closed(token_), std::memory_order_acq_rel))
        {
            expected = Latched(token_);
            static_cast<void>(fault_.compare_exchange_strong(expected, Closed(token_), std::memory_order_acq_rel));
        }
    }
    MountedStickFrameGateState gate_{};
    Matrix4 snapshot_{};
    std::atomic<FaultToken> fault_{0};
    FaultToken nextToken_ = 0;
    FaultToken token_ = 0;
    unsigned phases_ = 0;
};
} // namespace bfvr::stereo
