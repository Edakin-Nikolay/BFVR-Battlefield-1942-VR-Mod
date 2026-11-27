#include "stereo/WorldCrosshairMath.h"

#include "stereo/InfantryItemAimPolicy.h"
#include "stereo/CrosshairColorPolicy.h"

#include <cmath>
#include <cstdio>

namespace
{

using bfvr::stereo::Matrix4;

constexpr float kTolerance = 0.0001F;

Matrix4 Identity() noexcept
{
    Matrix4 result = {};
    for (std::size_t index = 0; index < 4; ++index)
    {
        result.values[index][index] = 1.0F;
    }
    return result;
}

bool Near(float first, float second) noexcept
{
    return std::fabs(first - second) <= kTolerance;
}

bool TestStrictEligibility()
{
    using enum bfvr::stereo::WorldCrosshairAimSource;
    bfvr::stereo::WorldCrosshairEligibility input = {};
    input.localPlayerAlive = true;
    input.controlObjectsReadable = true;
    input.currentIsDefaultControlObject = true;
    input.nativeArmPoseFresh = true;
    for (int itemIndex : {1, 4, 5, 6})
    {
        input.activeItemIndex = itemIndex;
        if (bfvr::stereo::SelectWorldCrosshairAimSource(input) !=
                ControllerPointer ||
            !bfvr::stereo::IsInfantryControllerPointerItemIndex(itemIndex))
        {
            return false;
        }
    }
    for (int itemIndex : {2, 3})
    {
        input.activeItemIndex = itemIndex;
        if (bfvr::stereo::SelectWorldCrosshairAimSource(input) != HandWeapon)
        {
            return false;
        }
    }
    for (int itemIndex : {0, 11})
    {
        input.activeItemIndex = itemIndex;
        if (bfvr::stereo::SelectWorldCrosshairAimSource(input) != None ||
            bfvr::stereo::IsInfantryControllerPointerItemIndex(itemIndex))
        {
            return false;
        }
    }
    input.activeItemIndex = 4;
    input.nativeArmPoseFresh = false;
    if (bfvr::stereo::SelectWorldCrosshairAimSource(input) != None)
    {
        return false;
    }
    input.nativeArmPoseFresh = true;
    input.localPlayerAlive = false;
    if (bfvr::stereo::SelectWorldCrosshairAimSource(input) != None)
    {
        return false;
    }
    input.localPlayerAlive = true;
    input.controlObjectsReadable = false;
    if (bfvr::stereo::SelectWorldCrosshairAimSource(input) != None)
    {
        return false;
    }
    input.controlObjectsReadable = true;
    input.currentIsDefaultControlObject = false;
    input.nativeCrosshairRequested = false;
    input.mountedFirePoseReadable = true;
    if (bfvr::stereo::SelectWorldCrosshairAimSource(input) != None)
    {
        return false;
    }
    input.nativeCrosshairRequested = true;
    input.mountedFirePoseReadable = false;
    if (bfvr::stereo::SelectWorldCrosshairAimSource(input) != None)
    {
        return false;
    }
    input.mountedFirePoseReadable = true;
    return bfvr::stereo::SelectWorldCrosshairAimSource(input) == MountedWeapon;
}

bool TestFireEndpoints()
{
    Matrix4 fire = Identity();
    fire.values[3][0] = 2.0F;
    fire.values[3][1] = 3.0F;
    fire.values[3][2] = 4.0F;
    const auto fireEndpoint =
        bfvr::stereo::MakeWorldCrosshairEndpointFromFirePose(fire, 50.0F);

    Matrix4 invalid = fire;
    invalid.values[0][0] = 2.0F;
    return fireEndpoint.has_value() &&
        Near(fireEndpoint->x, 2.0F) && Near(fireEndpoint->y, 3.0F) &&
        Near(fireEndpoint->z, 54.0F) &&
        !bfvr::stereo::MakeWorldCrosshairEndpointFromFirePose(
            invalid, 50.0F).has_value() &&
        !bfvr::stereo::MakeWorldCrosshairEndpointFromFirePose(
            fire, 0.0F).has_value();
}

bool TestPerEyeProjectionAndRejection()
{
    Matrix4 projection = {};
    projection.values[0][0] = 1.0F;
    projection.values[1][1] = 1.0F;
    projection.values[2][2] = 1.001F;
    projection.values[2][3] = 1.0F;
    projection.values[3][2] = -0.1001F;

    Matrix4 left = Identity();
    Matrix4 right = Identity();
    left.values[3][0] = 0.032F;
    right.values[3][0] = -0.032F;
    const auto leftProjection = bfvr::stereo::ProjectWorldCrosshairEndpoint(
        {0.0F, 0.0F, 10.0F}, left, projection, 1000.0F, 1000.0F, 2.0F);
    const auto rightProjection = bfvr::stereo::ProjectWorldCrosshairEndpoint(
        {0.0F, 0.0F, 10.0F}, right, projection, 1000.0F, 1000.0F, 2.0F);
    const auto behind = bfvr::stereo::ProjectWorldCrosshairEndpoint(
        {0.0F, 0.0F, -10.0F}, left, projection, 1000.0F, 1000.0F, 2.0F);
    const auto invalidViewport =
        bfvr::stereo::ProjectWorldCrosshairEndpoint(
            {0.0F, 0.0F, 10.0F}, left, projection, 0.0F, 1000.0F, 2.0F);
    return leftProjection.has_value() && rightProjection.has_value() &&
        leftProjection->centerX > rightProjection->centerX &&
        Near(leftProjection->centerY, 499.5F) &&
        leftProjection->halfExtentPixels > 8.0F &&
        leftProjection->halfExtentPixels < 10.0F && !behind.has_value() &&
        !invalidViewport.has_value();
}

bool TestPerEyeParallaxSignMagnitude()
{
    // Common synthetic gun firing along +Z: endpoints at 2 m and 50 m lie on the
    // x = 0 midline. Even though both share the gun ray, each eye views them
    // from a different lateral side, so a real horizontal parallax (nonzero
    // screen-X delta between depths) still arises.
    Matrix4 fire = Identity();
    const auto nearPoint =
        bfvr::stereo::MakeWorldCrosshairEndpointFromFirePose(fire, 2.0F);
    const auto farPoint =
        bfvr::stereo::MakeWorldCrosshairEndpointFromFirePose(fire, 50.0F);
    if (!nearPoint || !farPoint)
    {
        return false;
    }

    // Pinhole projection (reuses the existing fixture's values): NDC_x =
    // viewX / viewZ, with W / 2 the NDC-to-pixel X scale.
    Matrix4 perspective = {};
    perspective.values[0][0] = 1.0F;
    perspective.values[1][1] = 1.0F;
    perspective.values[2][2] = 1.001F;
    perspective.values[2][3] = 1.0F;
    perspective.values[3][2] = -0.1001F;

    constexpr float kEyeOffset = 0.032F;
    constexpr float kViewport = 1000.0F;
    constexpr float kNear = 2.0F;
    constexpr float kFar = 50.0F;

    // Analytic per-eye signed delta (near minus far) in pixels:
    //   delta = e * sign * (1/d_near - 1/d_far) * W / 2
    // with viewX = +e (left) / -e (right); the centered eye (e = 0) gives zero.
    const float expectedMagnitude =
        kEyeOffset * (1.0F / kNear - 1.0F / kFar) * kViewport * 0.5F;

    struct EyeCase
    {
        float viewX;        // interocular offset in the view matrix [3][0]
        float expectedSign; // +1 left, -1 right, 0 center (control)
    };
    const EyeCase eyes[] = {
        {kEyeOffset, 1.0F},   // left:  view +e (world -e), +X right
        {-kEyeOffset, -1.0F}, // right: view -e (world +e)
        {0.0F, 0.0F}};        // center: no interocular offset

    for (const EyeCase& eye : eyes)
    {
        Matrix4 view = Identity();
        view.values[3][0] = eye.viewX;
        const auto nearProj = bfvr::stereo::ProjectWorldCrosshairEndpoint(
            *nearPoint, view, perspective, kViewport, kViewport, 2.0F);
        const auto farProj = bfvr::stereo::ProjectWorldCrosshairEndpoint(
            *farPoint, view, perspective, kViewport, kViewport, 2.0F);
        if (!nearProj || !farProj)
        {
            return false;
        }
        // Signed analytic comparison covers sign, magnitude, and left/right
        // symmetry; the zero-sign case is the centered control.
        if (!Near(nearProj->centerX - farProj->centerX,
                eye.expectedSign * expectedMagnitude))
        {
            return false;
        }
        // No vertical disparity: the +X-only offset leaves centerY unchanged
        // across depths.
        if (!Near(nearProj->centerY, farProj->centerY))
        {
            return false;
        }
    }

    return true;
}

bool TestCrosshairTints()
{
    using bfvr::settings::CrosshairColor;
    return bfvr::stereo::CrosshairTintArgb(CrosshairColor::White) ==
            0xFFFFFFFFU &&
        bfvr::stereo::CrosshairTintArgb(CrosshairColor::Green) ==
            0xFF06FF00U &&
        bfvr::stereo::CrosshairTintArgb(CrosshairColor::Blue) ==
            0xFF40A0FFU &&
        bfvr::stereo::CrosshairTintArgb(CrosshairColor::Purple) ==
            0xFF9A50FFU &&
        bfvr::stereo::CrosshairTintArgb(CrosshairColor::Red) ==
            0xFFFF4040U &&
        bfvr::stereo::CrosshairTintArgb(CrosshairColor::Pink) ==
            0xFFFF69B4U &&
        bfvr::stereo::CrosshairTintArgb(CrosshairColor::Orange) ==
            0xFFFF8A30U &&
        bfvr::stereo::CrosshairTintArgb(CrosshairColor::Yellow) ==
            0xFFFFFF00U &&
        bfvr::stereo::CrosshairTintArgb(CrosshairColor::Green, 35) ==
            0x59025900U &&
        bfvr::stereo::CrosshairTintArgb(CrosshairColor::White, 0) ==
            0x0D0D0D0DU;
}

} // namespace

int main()
{
    if (!TestStrictEligibility() || !TestFireEndpoints() ||
        !TestPerEyeProjectionAndRejection() ||
        !TestPerEyeParallaxSignMagnitude() || !TestCrosshairTints())
    {
        std::fprintf(stderr, "World crosshair math tests failed.\n");
        return 1;
    }
    std::printf("World crosshair math tests passed.\n");
    return 0;
}
