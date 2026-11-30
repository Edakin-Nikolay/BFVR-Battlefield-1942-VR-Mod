#pragma once

#include "stereo/StereoMath.h"

#include <array>
#include <optional>

namespace bfvr
{
class BFSoldierBoneResolver;

// L thumb/index, then R thumb/index. Optional extra chains are L middle,
// ring, and little finger; their failure does not invalidate the primary rig.
struct BarGripFingerBones
{
    using Chain = std::array<int, 3>;
    std::array<Chain, 4> primary = {};
    std::array<std::optional<Chain>, 3> extraLeft = {};
    std::array<std::optional<Chain>, 3> extraRight = {};

    [[nodiscard]] constexpr std::size_t size() const noexcept { return primary.size(); }
    [[nodiscard]] constexpr Chain& operator[](std::size_t index) noexcept { return primary[index]; }
    [[nodiscard]] constexpr const Chain& operator[](std::size_t index) const noexcept { return primary[index]; }
};

struct BFSoldierReferenceFrames
{
    stereo::Matrix4 rightHand = {};
    stereo::Matrix4 leftHand = {};
    bool palmLocalZ = false;
    std::optional<BarGripFingerBones> barGripFingerBones;
};

// Call only after ValidateBFSoldierReferenceFrameSource succeeds for this
// game image. Reads the template skeleton; animated locals are never a fallback.
[[nodiscard]] std::optional<BFSoldierReferenceFrames>
ReadBFSoldierReferenceFrames(
    void* soldier,
    void* expectedLiveSkeleton,
    int rightHandBone,
    int leftHandBone,
    const BFSoldierBoneResolver* palmResolver = nullptr) noexcept;

[[nodiscard]] bool ValidateBFSoldierReferenceFrameSource(
    void* gameImage) noexcept;

} // namespace bfvr
