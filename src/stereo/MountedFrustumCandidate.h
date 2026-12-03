#pragma once

#include "stereo/MountedCameraMath.h"
#include "stereo/StereoMath.h"

#include <array>
#include <cmath>
#include <optional>

namespace bfvr::stereo
{

// TEST-ONLY (never production): maps six native camera-local frustum planes
// into one frozen camera-to-world frame. Exact for a rigid rotation only:
// n' = n*R (row vector times the upper-left 3x3) and d' = d*dot(n',n') - dot(n',t)
// for the signed plane n*p + d = 0. No normalization is applied and the native
// equation is preserved, so a non-unit or non-finite local normal, a non-finite
// local d, a non-rigid camera, or any non-finite output returns nullopt.
//
// Unit-normal contract: each local normal must be a finite unit vector. Callers
// pass unit normals (axis or normalized basis), so an exact squared-norm of 1.0
// is expected; kMountedFrustumUnitNormalSqNormTol (~1e-4 squared-norm) tolerates
// the tiny float round-off a unit construction can leave while still rejecting a
// clearly non-unit normal. No proxy geometry, cache, layout, projection, or ABI
// is touched.
inline constexpr float kMountedFrustumUnitNormalSqNormTol = 1e-4F;

struct LocalPlane
{
    Vec3 normal = {}; // unit length, camera-local
    float d = 0.0F;
};

[[nodiscard]] inline std::optional<std::array<LocalPlane, 6>>
TransformLocalPlanesToWorld(
    const std::array<LocalPlane, 6>& localPlanes,
    const Matrix4& cameraToWorld) noexcept
{
    if (!IsD3D8MountedCameraPoseRigid(cameraToWorld))
    {
        return std::nullopt;
    }

    std::array<LocalPlane, 6> result{};
    const auto& m = cameraToWorld.values;
    const Vec3 t{m[3][0], m[3][1], m[3][2]};

    for (std::size_t i = 0; i < 6; ++i)
    {
        const Vec3 n = localPlanes[i].normal;
        const float d = localPlanes[i].d;
        if (!std::isfinite(n.x) || !std::isfinite(n.y) || !std::isfinite(n.z) ||
            !std::isfinite(d))
        {
            return std::nullopt;
        }
        const float lengthSquared = n.x * n.x + n.y * n.y + n.z * n.z;
        if (std::fabs(lengthSquared - 1.0F) > kMountedFrustumUnitNormalSqNormTol)
        {
            return std::nullopt;
        }

        // n' = n * R, R = upper-left 3x3 block (row-major storage).
        const Vec3 np{
            n.x * m[0][0] + n.y * m[1][0] + n.z * m[2][0],
            n.x * m[0][1] + n.y * m[1][1] + n.z * m[2][1],
            n.x * m[0][2] + n.y * m[1][2] + n.z * m[2][2]};
        if (!std::isfinite(np.x) || !std::isfinite(np.y) || !std::isfinite(np.z))
        {
            return std::nullopt;
        }

        const float dotNN = np.x * np.x + np.y * np.y + np.z * np.z;
        const float dotNt = np.x * t.x + np.y * t.y + np.z * t.z;
        const float dp = d * dotNN - dotNt;
        if (!std::isfinite(dp))
        {
            return std::nullopt;
        }

        result[i].normal = np;
        result[i].d = dp;
    }
    return result;
}

} // namespace bfvr::stereo
