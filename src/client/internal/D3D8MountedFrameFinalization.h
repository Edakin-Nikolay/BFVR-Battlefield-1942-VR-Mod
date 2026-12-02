#pragma once

#include "stereo/MountedStickFrameGate.h"

namespace bfvr
{
[[nodiscard]] inline bool FinalizeMountedFrameForPresentation(
    stereo::MountedStickFrameDecision decision,
    bool& presentationFramePublished,
    bool& uiColorClearPending) noexcept
{
    if (decision != stereo::MountedStickFrameDecision::Discard &&
        decision != stereo::MountedStickFrameDecision::Experimental)
        return true;

    uiColorClearPending = true;
    presentationFramePublished = false;
    return false;
}
} // namespace bfvr
