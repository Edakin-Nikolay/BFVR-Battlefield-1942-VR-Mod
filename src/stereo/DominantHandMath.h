#pragma once

#include <cstdint>

namespace bfvr::stereo
{

// Pure handedness index mapping. Index 0 is the left controller and index 1 is
// the right controller, matching the runtime kLeftControllerHand / kRightControllerHand
// convention in BFSoldierNativeArmIk. Right is the default weapon hand, so a
// right-dominant user holds the weapon in controller 1 and the support in
// controller 0; a left-dominant user swaps those roles. Keeping the swap in this
// one place lets Phase 2+ route input, HUD, haptics, and visuals from a single
// bool instead of scattering controller indices through the runtime.
[[nodiscard]] constexpr std::uint32_t DominantHandIndex(
    bool leftDominant) noexcept
{
    return leftDominant ? 0U : 1U;
}

[[nodiscard]] constexpr std::uint32_t SupportHandIndex(
    bool leftDominant) noexcept
{
    return leftDominant ? 1U : 0U;
}

// Physical output mask: left = bit 0, right = bit 1.
[[nodiscard]] constexpr std::uint32_t DominantHandMask(
    bool leftDominant) noexcept
{
    return 1U << DominantHandIndex(leftDominant);
}

} // namespace bfvr::stereo
