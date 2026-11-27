#pragma once

#include "stereo/StereoMath.h"

#include <optional>

namespace bfvr::stereo
{

// Measures aim parallax between the reticle ray and the projectile ray against
// a flat PLANE PROXY that is perpendicular to the reticle forward at the
// requested distance. It is a measurement model: NOT a wall, NOT a per-eye
// collision surface, and NOT a runtime collision claim.
//
// The crosshair reticle ray starts at the controller-gun origin and follows its
// row-2 forward (+Z). The projectile ray starts at the same origin plus the
// weapon's local barrel offset and follows the local barrel direction. Both are
// expressed in the gun's D3D8 row-vector world basis (local +X right, +Y up,
// +Z forward; translations, offsets, and distance in metres).
//
// The gun pose must be a PROPER RIGID transform (finite affine, orthonormal
// basis with positive determinant). Any zero/degenerate/scaled/skewed/reflected
// pose fails closed. Spread (game-owned) and frame delay are deliberately NOT
// modelled here; they must be measured separately.
struct CloseRangeAimParallax
{
    float lateralMeters = 0.0F;
    float verticalMeters = 0.0F;
    float basisAngularDegrees = 0.0F;
};

// Returns nullopt for: a non-proper-rigid gun pose (non-finite, non-affine,
// non-orthonormal, reflected, or scaled); non-finite scalars or vectors; a
// non-positive distance; a barrel direction that does not advance toward the
// plane (parallel/backward/near-parallel); or a plane that lies behind the
// barrel origin (t < 0; t == 0 is valid when the muzzle starts on the plane).
[[nodiscard]] std::optional<CloseRangeAimParallax> MeasureCloseRangeAimParallax(
    const Matrix4& gunWorld,
    const Vec3& barrelOffsetLocal,
    const Vec3& barrelDirectionLocal,
    float planeDistanceMeters) noexcept;

} // namespace bfvr::stereo
