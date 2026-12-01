#pragma once

#include <cstdint>

namespace bfvr
{
// Pure owner-only phase shadow for the mounted-callback diagnostic. It performs
// no game reads, calls no game code, and stores no pointers or matrices. The
// owner thread tags one positive request with the current shadow epoch. The
// first cull and first setter reaching the relevant read are recorded even when
// invalid; validity/order are reported separately. A reset closes or replaces
// the epoch, so every observation from the old tag becomes stale and is ignored.
// Foreign threads never enter this object.
class D3D8MountedPhaseShadow final
{
public:
    using ThreadId = std::uint32_t;

    static constexpr std::uint32_t kMaxSummaries = 32;

    enum Flags : std::uint16_t
    {
        kCullSeen = 1U << 0,
        kCullValid = 1U << 1,
        kSetterSeen = 1U << 2,
        kSetterValid = 1U << 3, // first setter only
        kSetterBeforeCull = 1U << 4,
        kCullMissing = 1U << 5,
        kOccupiedSeen = 1U << 6, // any setter yielded an occupied station
    };

    struct Summary
    {
        std::uint32_t ordinal = 0;
        std::uint32_t cullOrdinal = 0;
        std::uint32_t setterOrdinal = 0;
        std::uint16_t flags = 0;
    };

    // Enables the shadow for exactly one process-lifetime owner. Re-arming after
    // Retire is refused.
    void Arm(bool enabled, ThreadId ownerThreadId) noexcept
    {
        armed_ = enabled && ownerThreadId != 0 && !retired_;
        ownerThreadId_ = armed_ ? ownerThreadId : 0;
        if (!armed_)
            ClearRequest();
    }

    void Retire() noexcept
    {
        retired_ = true;
        armed_ = false;
        ownerThreadId_ = 0;
        ClearRequest();
    }

    [[nodiscard]] bool Armed() const noexcept { return armed_; }

    // Owner opens a positive request after its sequence publication. A duplicate
    // or lower sequence in the same epoch is stale and is ignored; a new epoch
    // may reuse any sequence.
    void Open(
        std::uint64_t epoch,
        long sequence,
        ThreadId currentThreadId) noexcept
    {
        if (!armed_ || currentThreadId != ownerThreadId_)
            return;
        if (epoch == 0 || sequence <= 0)
        {
            ClearRequest();
            return;
        }
        if (epoch == epoch_ && sequence <= request_)
            return;
        open_ = true;
        epoch_ = epoch;
        request_ = sequence;
        summaryTaken_ = false;
        cullSeen_ = false;
        cullValid_ = false;
        setterSeen_ = false;
        setterValid_ = false;
        setterBeforeCull_ = false;
        occupiedSeen_ = false;
        cullOrdinal_ = 0;
        setterOrdinal_ = 0;
    }

    // Records the first cull reaching the relevant read, regardless of validity.
    void NoteCull(
        std::uint64_t epoch,
        long sequence,
        bool sourceValid,
        ThreadId currentThreadId) noexcept
    {
        if (!CanObserve(epoch, sequence, currentThreadId) || cullSeen_)
            return;
        cullSeen_ = true;
        cullValid_ = sourceValid;
        cullOrdinal_ = ++nextOrdinal_;
    }

    // Records the first setter reaching the relevant read, regardless of station
    // validity. Any later occupied setter makes the request relevant without
    // replacing the first order/validity observation.
    void NoteSetter(
        std::uint64_t epoch,
        long sequence,
        bool stationValid,
        ThreadId currentThreadId) noexcept
    {
        if (!CanObserve(epoch, sequence, currentThreadId))
            return;
        if (stationValid)
            occupiedSeen_ = true;
        if (setterSeen_)
            return;
        setterSeen_ = true;
        setterValid_ = stationValid;
        if (!cullSeen_)
            setterBeforeCull_ = true;
        setterOrdinal_ = ++nextOrdinal_;
    }

    // Owner-only drain bound to the exact presentation request. Emits at most one
    // summary per request and at most 32 per process. A request is relevant only
    // after at least one setter observed an occupied station; missing cull stays a
    // diagnostic flag, never an abort condition.
    [[nodiscard]] bool TakeSummary(
        std::uint64_t epoch,
        long currentSequence,
        ThreadId currentThreadId,
        Summary& summary) noexcept
    {
        if (!armed_ || currentThreadId != ownerThreadId_ || !open_ ||
            epoch == 0 || epoch != epoch_ || currentSequence <= 0 ||
            currentSequence != request_ || summaryTaken_ || !occupiedSeen_)
            return false;
        summaryTaken_ = true;
        if (summariesEmitted_ >= kMaxSummaries)
            return false;
        summary.ordinal = ++summariesEmitted_;
        summary.cullOrdinal = cullOrdinal_;
        summary.setterOrdinal = setterOrdinal_;
        std::uint16_t flags = static_cast<std::uint16_t>(
            kSetterSeen | kOccupiedSeen);
        if (setterValid_)
            flags |= kSetterValid;
        if (cullSeen_)
        {
            flags |= kCullSeen;
            if (cullValid_)
                flags |= kCullValid;
        }
        else
        {
            flags |= kCullMissing;
        }
        if (setterBeforeCull_)
            flags |= kSetterBeforeCull;
        summary.flags = flags;
        return true;
    }

private:
    [[nodiscard]] bool CanOpen(
        std::uint64_t epoch,
        long sequence,
        ThreadId currentThreadId) const noexcept
    {
        return armed_ && currentThreadId != 0 &&
            currentThreadId == ownerThreadId_ && epoch != 0 && sequence > 0;
    }

    [[nodiscard]] bool CanObserve(
        std::uint64_t epoch,
        long sequence,
        ThreadId currentThreadId) const noexcept
    {
        return CanOpen(epoch, sequence, currentThreadId) && open_ &&
            epoch == epoch_ && sequence == request_;
    }

    void ClearRequest() noexcept
    {
        open_ = false;
        summaryTaken_ = false;
        cullSeen_ = false;
        cullValid_ = false;
        setterSeen_ = false;
        setterValid_ = false;
        setterBeforeCull_ = false;
        occupiedSeen_ = false;
        cullOrdinal_ = 0;
        setterOrdinal_ = 0;
    }

    bool armed_ = false;
    bool retired_ = false;
    ThreadId ownerThreadId_ = 0;
    bool open_ = false;
    std::uint64_t epoch_ = 0;
    long request_ = 0;
    bool summaryTaken_ = false;
    bool cullSeen_ = false;
    bool cullValid_ = false;
    bool setterSeen_ = false;
    bool setterValid_ = false;
    bool setterBeforeCull_ = false;
    bool occupiedSeen_ = false;
    std::uint32_t cullOrdinal_ = 0;
    std::uint32_t setterOrdinal_ = 0;
    std::uint32_t nextOrdinal_ = 0;
    std::uint32_t summariesEmitted_ = 0;
};
} // namespace bfvr
