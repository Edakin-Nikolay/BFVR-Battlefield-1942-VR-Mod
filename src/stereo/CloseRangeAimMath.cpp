#include "stereo/CloseRangeAimMath.h"

#include <cmath>

namespace bfvr::stereo
{
namespace
{
constexpr float kPi = 3.14159265358979323846F;
constexpr float kEpsilon = 0.000001F;   // forward-component / normalize floor
constexpr float kRigidTol = 0.001F;     // affine + orthonormality tolerance

bool Finite(float v) noexcept
{
    return std::isfinite(v);
}

bool FiniteVec(const Vec3& v) noexcept
{
    return Finite(v.x) && Finite(v.y) && Finite(v.z);
}

float Dot(const Vec3& a, const Vec3& b) noexcept
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 Row(const Matrix4& m, int i) noexcept
{
    return {m.values[i][0], m.values[i][1], m.values[i][2]};
}

Vec3 Cross(const Vec3& a, const Vec3& b) noexcept
{
    return {a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x};
}

float Det3(const Vec3& r0, const Vec3& r1, const Vec3& r2) noexcept
{
    return Dot(r0, Cross(r1, r2));
}

std::optional<Vec3> Normalize(const Vec3& v) noexcept
{
    const float len = std::sqrt(Dot(v, v));
    if (!Finite(len) || len < kEpsilon)
    {
        return std::nullopt;
    }
    const float inv = 1.0F / len;
    return Vec3{v.x * inv, v.y * inv, v.z * inv};
}

// A proper rigid gun pose maps local +X right / +Y up / +Z forward to world.
// Reject anything that is not a finite affine transform with an orthonormal,
// right-handed (positive-determinant) basis: zero, degenerate, scaled, skewed,
// or reflected matrices all fail closed.
bool IsProperRigid(const Matrix4& m) noexcept
{
    for (const auto& row : m.values)
    {
        for (const float v : row)
        {
            if (!Finite(v))
            {
                return false;
            }
        }
    }
    if (std::fabs(m.values[0][3]) > kRigidTol ||
        std::fabs(m.values[1][3]) > kRigidTol ||
        std::fabs(m.values[2][3]) > kRigidTol ||
        std::fabs(m.values[3][3] - 1.0F) > kRigidTol)
    {
        return false; // not an affine transform (last column must be [0,0,0,1])
    }
    const Vec3 r0 = Row(m, 0);
    const Vec3 r1 = Row(m, 1);
    const Vec3 r2 = Row(m, 2);
    const float l0 = std::sqrt(Dot(r0, r0));
    const float l1 = std::sqrt(Dot(r1, r1));
    const float l2 = std::sqrt(Dot(r2, r2));
    if (std::fabs(l0 - 1.0F) > kRigidTol ||
        std::fabs(l1 - 1.0F) > kRigidTol ||
        std::fabs(l2 - 1.0F) > kRigidTol)
    {
        return false; // non-unit (scaled / degenerate) basis
    }
    if (std::fabs(Dot(r0, r1)) > kRigidTol ||
        std::fabs(Dot(r1, r2)) > kRigidTol ||
        std::fabs(Dot(r0, r2)) > kRigidTol)
    {
        return false; // non-orthogonal (skewed) basis
    }
    if (Det3(r0, r1, r2) <= 0.0F)
    {
        return false; // reflection (det < 0) or degenerate (det ~ 0)
    }
    return true;
}
} // namespace

std::optional<CloseRangeAimParallax> MeasureCloseRangeAimParallax(
    const Matrix4& gunWorld,
    const Vec3& barrelOffsetLocal,
    const Vec3& barrelDirectionLocal,
    const float planeDistanceMeters) noexcept
{
    // Plane proxy: a flat plane perpendicular to the reticle forward at the
    // requested distance. This models aim parallax only; it is NOT a wall and
    // NOT a per-eye collision surface.
    if (!IsProperRigid(gunWorld))
    {
        return std::nullopt;
    }
    if (!Finite(planeDistanceMeters) || planeDistanceMeters <= 0.0F ||
        !FiniteVec(barrelOffsetLocal) || !FiniteVec(barrelDirectionLocal))
    {
        return std::nullopt;
    }

    const auto n = Normalize(barrelDirectionLocal);
    if (!n.has_value())
    {
        return std::nullopt;
    }

    // Longitudinal (forward) component of the normalized barrel direction in the
    // gun's local basis (+Z forward). Parallel, backward, or near-parallel rays
    // have too small a forward component to reach the plane ahead.
    const float longitudinal = n->z;
    if (longitudinal < kEpsilon)
    {
        return std::nullopt;
    }

    const Vec3& o = barrelOffsetLocal;
    // Distance travelled along the barrel direction from the muzzle to the
    // plane. t < 0 means the plane lies behind the barrel origin (reject);
    // t == 0 is valid when the muzzle starts on the plane.
    const float t = (planeDistanceMeters - o.z) / longitudinal;
    if (t < 0.0F)
    {
        return std::nullopt;
    }

    // Relative plane math in the gun-local frame. Because the gun pose is a
    // proper rigid transform, the common world rotation and translation cancel,
    // so the parallax is independent of the (possibly huge) world position and
    // we never subtract large world coordinates. The reticle impact is at local
    // (0, 0, planeDistance); the bullet impact is at (o + n*t), and both share
    // the same forward (z) coordinate on the plane, so only x/y separate them.
    CloseRangeAimParallax result = {};
    result.lateralMeters = o.x + t * n->x;
    result.verticalMeters = o.y + t * n->y;

    // Stable angular mismatch via atan2(transverse, longitudinal). The
    // transverse magnitude is the true sqrt(x^2 + y^2) (std::hypot), not
    // sqrt(1 - z^2), so the small-angle case keeps its precision instead of
    // cancelling 1 - z^2; atan2 needs no clamp since it is defined for all
    // finite inputs and longitudinal is already gated positive.
    const float transverse = std::hypot(n->x, n->y);
    result.basisAngularDegrees = std::atan2(transverse, longitudinal) * 180.0F / kPi;

    if (!Finite(result.lateralMeters) || !Finite(result.verticalMeters) ||
        !Finite(result.basisAngularDegrees))
    {
        return std::nullopt;
    }
    return result;
}

} // namespace bfvr::stereo
