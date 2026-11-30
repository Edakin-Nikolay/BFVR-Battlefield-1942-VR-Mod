#pragma once

#include "stereo/StereoMath.h"

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>

namespace bfvr::stereo
{

// Row vectors, active rigid transforms, BF1942 common/soldier space:
// X right, Y up, Z forward; all translations use the same units.
// References are each bone's own global reference frame, not animated locals.
// S reflects X about the common origin. Given a source hand/functional relation
// Q, returns Btarget * S * inverse(Bsource) * Q * S. The corresponding source
// functional pose is S * targetFunctional * S, including its local basis.
// This is a deformation retarget, not proof of an ergonomic weapon grip.
[[nodiscard]] std::optional<Matrix4>
MakeD3D8MirroredHandFromFunctionalTransform(
    const Matrix4& sourceReference,
    const Matrix4& targetReference,
    const Matrix4& sourceHandFromFunctional) noexcept;

// A weapon socket is a contact point on the item, not an arm rest offset.
// Retarget the wrist axes, but mirror the authored socket position directly
// in item space, without importing the two arms' different rest positions.
[[nodiscard]] std::optional<Matrix4> MakeD3D8MirroredWeaponSocket(
    const Matrix4& sourceReference,
    const Matrix4& targetReference,
    const Matrix4& sourceHandFromFunctional) noexcept;

// Ordered thumb, index, little-finger roots in each wrist's local frame.
using PalmLandmarks = std::array<std::array<float, 3>, 3>;
[[nodiscard]] bool HasD3D8LocalZPalmSymmetry(
    const PalmLandmarks& right, const PalmLandmarks& left) noexcept;

// Use only after confirming the anatomical L/R reflection is local Z.
// Reflect X in item space but Z in palm space; the pose stays proper rigid.
[[nodiscard]] std::optional<Matrix4> MakeD3D8PalmMirroredWeaponSocket(
    const Matrix4& sourceHandFromFunctional) noexcept;

using FingerChain = std::array<Matrix4, 3>;
[[nodiscard]] std::optional<std::array<FingerChain, 4>> MakeD3D8BarSupportDigitRoll(
    const std::array<FingerChain, 4>& fingers, const Matrix4& wrist,
    const Matrix4& thumbRoot, float degrees) noexcept;
enum class BarFingerGripSource { Native, Live, Capture, Held };
[[nodiscard]] BarFingerGripSource SelectBar1918FingerGripSource(
    std::string_view state, float weight, bool outgoing, std::int32_t overlayState,
    bool hasHeldPose) noexcept;
// Left thumb/index are first; right thumb/index are written only for held IK.
[[nodiscard]] constexpr std::size_t Bar1918GripFingerChainCount(bool supportIkApplied) noexcept
{
    return supportIkApplied ? 4 : 2;
}
// Mirror the measured digit-local Z convention without replacing target
// joint origins or the wrist. Returns three final matrices in wrist order.
[[nodiscard]] std::optional<FingerChain> MakeD3D8MirroredFingerFinals(
    const FingerChain& source, const FingerChain& target, const Matrix4& wrist) noexcept;
[[nodiscard]] std::optional<FingerChain> MakeD3D8BarThumbTowardsForegrip(
    const FingerChain& mirroredFinals, const Matrix4& functionalLocal) noexcept;
[[nodiscard]] std::optional<FingerChain> MakeD3D8RelaxedBarGripFingerFinals(
    const FingerChain& pose, const FingerChain& target, const Matrix4& wrist,
    float maxExtensionDegrees = 6.0F) noexcept; // Accepted range: 6..10 degrees.

struct CalibratedNativeHandWeaponPose
{
    Matrix4 handWorld = {};
    Matrix4 functionalWorld = {};
    Matrix4 attachmentLocal = {};
};

// Keep the physical wrist pivot, then solve both the functional weapon and
// the separate native attachment root through their complete frame relations.
[[nodiscard]] std::optional<CalibratedNativeHandWeaponPose>
MakeD3D8CalibratedNativeHandWeaponPose(
    const Matrix4& desiredHandWorld,
    const Matrix4& handFromFunctional,
    const Matrix4& attachmentHandFromFunctional,
    const Matrix4& soldierWorld,
    const std::array<float, 3>& calibratedWristLocal) noexcept;

inline constexpr float kBarSupportVisualForwardMetres = 0.050F;
inline constexpr float kBarSupportVisualRightMetres = 0.020F;
// Functional translation is rotated into soldier-local axes; only target XYZ
// changes. Both matrices are row-vector rigid transforms in the same world.
[[nodiscard]] std::optional<Matrix4> ApplyD3D8BarSupportVisualOffset(
    const Matrix4& supportedTargetLocal,
    const Matrix4& functionalWorld,
    const Matrix4& inverseSoldierWorld) noexcept;
[[nodiscard]] bool IsD3D8BarSupportEndpointReached(
    const Matrix4& solved, const std::array<float, 3>& target) noexcept;

} // namespace bfvr::stereo
