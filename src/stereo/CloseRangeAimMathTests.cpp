#include "stereo/CloseRangeAimMath.h"

#include <cmath>
#include <cstdio>

namespace
{
bool Expect(bool ok, const char* message) noexcept
{
    if (!ok)
    {
        std::fprintf(stderr, "CloseRangeAimMath: %s\n", message);
    }
    return ok;
}

bool Near(float a, float b) noexcept
{
    return std::fabs(a - b) <= 0.0001F;
}

using bfvr::stereo::Matrix4;
using bfvr::stereo::Vec3;
using bfvr::stereo::MeasureCloseRangeAimParallax;

Matrix4 IdentityGun() noexcept
{
    Matrix4 m = {};
    m.values[0][0] = 1.0F;
    m.values[1][1] = 1.0F;
    m.values[2][2] = 1.0F;
    m.values[3][3] = 1.0F;
    return m;
}

// Builds a proper rigid gun matrix: a rotation about world +Y by `yaw` (D3D8
// row-vector convention) composed with a translation (tx,ty,tz). The last
// column is the affine [0,0,0,1]; rows are orthonormal with det = +1.
Matrix4 RigidGun(float yaw, float tx, float ty, float tz) noexcept
{
    const float c = std::cos(yaw);
    const float s = std::sin(yaw);
    Matrix4 m = {};
    m.values[0][0] = c;  m.values[0][1] = 0.0F; m.values[0][2] = -s; m.values[0][3] = 0.0F;
    m.values[1][0] = 0.0F; m.values[1][1] = 1.0F; m.values[1][2] = 0.0F; m.values[1][3] = 0.0F;
    m.values[2][0] = s;  m.values[2][1] = 0.0F; m.values[2][2] = c;  m.values[2][3] = 0.0F;
    m.values[3][0] = tx; m.values[3][1] = ty;   m.values[3][2] = tz; m.values[3][3] = 1.0F;
    return m;
}

// --- Baseline behaviour (unchanged numeric results on valid rigid data) ---

bool ZeroBarrelIsZeroParallax() noexcept
{
    const auto gun = IdentityGun();
    for (const float d : {2.0F, 50.0F})
    {
        const auto r = MeasureCloseRangeAimParallax(gun, {0, 0, 0}, {0, 0, 1}, d);
        if (!Expect(r.has_value() && Near(r->lateralMeters, 0) &&
                Near(r->verticalMeters, 0) && Near(r->basisAngularDegrees, 0),
                "aligned barrel produced parallax"))
        {
            return false;
        }
    }
    return true;
}

bool LateralBarrelOffsetIsConstantOriginParallax() noexcept
{
    const auto gun = IdentityGun();
    const auto near = MeasureCloseRangeAimParallax(gun, {0.1F, 0, 0}, {0, 0, 1}, 2.0F);
    const auto far = MeasureCloseRangeAimParallax(gun, {0.1F, 0, 0}, {0, 0, 1}, 50.0F);
    return Expect(near.has_value() && far.has_value() &&
            Near(near->lateralMeters, 0.1F) && Near(far->lateralMeters, 0.1F) &&
            Near(near->verticalMeters, 0) && Near(near->basisAngularDegrees, 0),
        "lateral barrel offset did not give constant origin parallax");
}

bool AngularBasisErrorGrowsWithDistance() noexcept
{
    const auto gun = IdentityGun();
    const float a = 1.0F * 3.14159265358979F / 180.0F;
    const Vec3 dir = {std::sin(a), 0, std::cos(a)};
    const auto near = MeasureCloseRangeAimParallax(gun, {0, 0, 0}, dir, 2.0F);
    const auto far = MeasureCloseRangeAimParallax(gun, {0, 0, 0}, dir, 50.0F);
    return Expect(near.has_value() && far.has_value() &&
            Near(near->basisAngularDegrees, 1.0F) &&
            far->lateralMeters > near->lateralMeters &&
            Near(near->lateralMeters, 2.0F * std::tan(a)) &&
            Near(far->lateralMeters, 50.0F * std::tan(a)),
        "angular basis error did not scale with distance");
}

bool FailClosed() noexcept
{
    const auto gun = IdentityGun();
    const float nan = std::nanf("");
    return Expect(!MeasureCloseRangeAimParallax(gun, {0, 0, 0}, {0, 0, 1}, -1).has_value(), "negative distance accepted") &&
        Expect(!MeasureCloseRangeAimParallax(gun, {0, 0, 0}, {0, 0, 0}, 2).has_value(), "zero barrel dir accepted") &&
        Expect(!MeasureCloseRangeAimParallax(gun, {0, 0, 0}, {0, 0, -1}, 2).has_value(), "backward barrel dir accepted") &&
        Expect(!MeasureCloseRangeAimParallax(gun, {nan, 0, 0}, {0, 0, 1}, 2).has_value(), "non-finite offset accepted");
}

// --- New validation / robustness coverage ---

bool NonRigidRejected() noexcept
{
    const Vec3 dir = {0, 0, 1};
    const float plane = 2.0F;

    auto scaled = RigidGun(0, 0, 0, 0);
    scaled.values[0][0] = 2.0F;
    if (!Expect(!MeasureCloseRangeAimParallax(scaled, {0, 0, 0}, dir, plane).has_value(),
            "scaled (non-unit) matrix accepted"))
        return false;

    auto skewed = RigidGun(0, 0, 0, 0);
    // Unit-length but non-orthogonal to row 1: exercises the orthogonality
    // guard specifically (the unit-length guard passes first for this row).
    skewed.values[0][0] = 0.8F;
    skewed.values[0][1] = 0.6F;
    skewed.values[0][2] = 0.0F;
    if (!Expect(!MeasureCloseRangeAimParallax(skewed, {0, 0, 0}, dir, plane).has_value(),
            "skewed (non-orthogonal) matrix accepted"))
        return false;

    auto reflected = RigidGun(0, 0, 0, 0);
    reflected.values[2][2] = -1.0F;
    if (!Expect(!MeasureCloseRangeAimParallax(reflected, {0, 0, 0}, dir, plane).has_value(),
            "reflected (det < 0) matrix accepted"))
        return false;

    auto nonAffineW = RigidGun(0, 0, 0, 0);
    nonAffineW.values[3][3] = 0.5F;
    if (!Expect(!MeasureCloseRangeAimParallax(nonAffineW, {0, 0, 0}, dir, plane).has_value(),
            "non-affine (w != 1) matrix accepted"))
        return false;

    auto nonAffineCol = RigidGun(0, 0, 0, 0);
    nonAffineCol.values[0][3] = 1.0F;
    if (!Expect(!MeasureCloseRangeAimParallax(nonAffineCol, {0, 0, 0}, dir, plane).has_value(),
            "non-affine (last column != 0) matrix accepted"))
        return false;

    auto nanEntry = RigidGun(0, 0, 0, 0);
    nanEntry.values[1][0] = std::nanf("");
    if (!Expect(!MeasureCloseRangeAimParallax(nanEntry, {0, 0, 0}, dir, plane).has_value(),
            "non-finite matrix entry accepted"))
        return false;

    return true;
}

bool BehindOriginRejectedOnPlaneValid() noexcept
{
    const auto gun = RigidGun(0, 0, 0, 0);
    // Muzzle 5 m in front of the 2 m plane: the plane lies behind the barrel
    // origin, so it must be rejected.
    if (!Expect(!MeasureCloseRangeAimParallax(gun, {0, 0, 5}, {0, 0, 1}, 2).has_value(),
            "behind-origin (muzzle past plane) accepted"))
        return false;
    // Muzzle exactly on the plane (t == 0): valid, zero parallax.
    const auto on = MeasureCloseRangeAimParallax(gun, {0, 0, 2}, {0, 0, 1}, 2);
    if (!Expect(on.has_value() && Near(on->lateralMeters, 0) &&
            Near(on->verticalMeters, 0) && Near(on->basisAngularDegrees, 0),
            "on-plane (t == 0) not valid / not zero"))
        return false;
    return true;
}

bool NearParallelRejected() noexcept
{
    const auto gun = RigidGun(0, 0, 0, 0);
    // Purely lateral barrel direction: zero forward component -> reject.
    if (!Expect(!MeasureCloseRangeAimParallax(gun, {0, 0, 0}, {1, 0, 0}, 2).has_value(),
            "lateral barrel direction accepted"))
        return false;
    // Near-parallel: normalized forward component ~1e-7 < 1e-6 -> reject.
    if (!Expect(!MeasureCloseRangeAimParallax(gun, {0, 0, 0}, {1, 0, 1e-7F}, 2).has_value(),
            "near-parallel barrel direction accepted"))
        return false;
    // Just above the epsilon floor: resolves to a finite (large) lateral value.
    const auto r = MeasureCloseRangeAimParallax(gun, {0, 0, 0}, {1, 0, 1e-5F}, 2);
    if (!Expect(r.has_value() && std::isfinite(r->lateralMeters) &&
            std::isfinite(r->verticalMeters) && std::isfinite(r->basisAngularDegrees),
            "slightly-forward direction rejected or non-finite"))
        return false;
    return true;
}

bool RotatedTranslatedLargePositionInvariant() noexcept
{
    const Vec3 off = {0.1F, 0.0F, 0.0F};
    const float a = 1.0F * 3.14159265358979F / 180.0F;
    const Vec3 dir = {std::sin(a), 0, std::cos(a)};
    const float plane = 10.0F;
    const auto atOrigin = MeasureCloseRangeAimParallax(RigidGun(0.3F, 0, 0, 0), off, dir, plane);
    const auto atFar = MeasureCloseRangeAimParallax(RigidGun(0.3F, 1e6F, 1e6F, 1e6F), off, dir, plane);
    if (!Expect(atOrigin.has_value() && atFar.has_value(),
            "rotated/translated gun rejected"))
        return false;
    if (!Expect(Near(atOrigin->lateralMeters, atFar->lateralMeters) &&
            Near(atOrigin->verticalMeters, atFar->verticalMeters) &&
            Near(atOrigin->basisAngularDegrees, atFar->basisAngularDegrees),
            "large world translation changed parallax"))
        return false;
    return true;
}

bool LongitudinalOffsetNoLateralParallax() noexcept
{
    const auto gun = RigidGun(0, 0, 0, 0);
    // Barrel pushed forward along +Z only: no lateral/vertical shift, angle 0.
    const auto r = MeasureCloseRangeAimParallax(gun, {0, 0, 0.5F}, {0, 0, 1}, 2.0F);
    return Expect(r.has_value() && Near(r->lateralMeters, 0) &&
            Near(r->verticalMeters, 0) && Near(r->basisAngularDegrees, 0),
        "longitudinal offset produced lateral/vertical parallax");
}

bool SmallAngleParallax() noexcept
{
    const auto gun = RigidGun(0, 0, 0, 0);
    // 0.01 deg: the old acos(cos) path rounds cos to 1.0 in float32 and returns
    // 0 deg, so it is deterministically wrong here; atan2(hypot(x,y), z) keeps
    // the small-angle precision.
    const float a = 0.01F * 3.14159265358979F / 180.0F;
    const Vec3 dir = {std::sin(a), 0, std::cos(a)};
    const auto r = MeasureCloseRangeAimParallax(gun, {0, 0, 0}, dir, 10.0F);
    return Expect(r.has_value() &&
            Near(r->basisAngularDegrees, 0.01F) &&
            Near(r->lateralMeters, 10.0F * std::tan(a)),
        "small-angle (0.01 deg) parallax wrong");
}
} // namespace

int main()
{
    if (!ZeroBarrelIsZeroParallax() ||
        !LateralBarrelOffsetIsConstantOriginParallax() ||
        !AngularBasisErrorGrowsWithDistance() ||
        !FailClosed() ||
        !NonRigidRejected() ||
        !BehindOriginRejectedOnPlaneValid() ||
        !NearParallelRejected() ||
        !RotatedTranslatedLargePositionInvariant() ||
        !LongitudinalOffsetNoLateralParallax() ||
        !SmallAngleParallax())
    {
        return 1;
    }
    std::printf("Close-range aim math tests passed.\n");
    return 0;
}
