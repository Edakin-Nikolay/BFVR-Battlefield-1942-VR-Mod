#include "stereo/MountedCameraMath.h"
#include "stereo/MountedStickCameraPolicy.h"
#include "stereo/StereoMath.h"

#include <cmath>
#include <cstdio>
#include <cstdint>

namespace
{
using bfvr::stereo::Matrix4;
using bfvr::stereo::MountedStationVolume;
using bfvr::stereo::Vec3;
using bfvr::stereo::IsValidMountedStickCameraLimits;
using bfvr::stereo::MountedStickCameraInput;
using bfvr::stereo::MountedStickCameraLimits;
using bfvr::stereo::MountedStickCameraOutput;
using bfvr::stereo::MountedStickCameraState;
using bfvr::stereo::StepMountedStickCameraPolicy;

constexpr float kTolerance = 0.0001F;
constexpr float kHalfPi = 1.57079632679F;

Matrix4 Identity() noexcept
{
    Matrix4 result = {};
    for (std::size_t index = 0; index < 4; ++index)
    {
        result.values[index][index] = 1.0F;
    }
    return result;
}

Matrix4 Translation(float x, float y, float z) noexcept
{
    Matrix4 result = Identity();
    result.values[3][0] = x;
    result.values[3][1] = y;
    result.values[3][2] = z;
    return result;
}

Matrix4 Yaw(float radians) noexcept
{
    Matrix4 result = Identity();
    const float cosine = std::cos(radians);
    const float sine = std::sin(radians);
    result.values[0][0] = cosine;
    result.values[0][2] = -sine;
    result.values[2][0] = sine;
    result.values[2][2] = cosine;
    return result;
}

Matrix4 Multiply(const Matrix4& left, const Matrix4& right) noexcept
{
    Matrix4 result = {};
    for (std::size_t row = 0; row < 4; ++row)
    {
        for (std::size_t column = 0; column < 4; ++column)
        {
            for (std::size_t inner = 0; inner < 4; ++inner)
            {
                result.values[row][column] +=
                    left.values[row][inner] * right.values[inner][column];
            }
        }
    }
    return result;
}

bool NearlyEqual(const Matrix4& first, const Matrix4& second) noexcept
{
    for (std::size_t row = 0; row < 4; ++row)
    {
        for (std::size_t column = 0; column < 4; ++column)
        {
            if (std::fabs(
                    first.values[row][column] -
                    second.values[row][column]) > kTolerance)
            {
                return false;
            }
        }
    }
    return true;
}

bool NearlyEqual(const Vec3& first, const Vec3& second) noexcept
{
    return std::fabs(first.x - second.x) <= kTolerance &&
        std::fabs(first.y - second.y) <= kTolerance &&
        std::fabs(first.z - second.z) <= kTolerance;
}

// A rigid transform with a yaw rotation block and a translation row, in the
// D3D8 row-vector convention.
Matrix4 YawAt(float radians, float x, float y, float z) noexcept
{
    Matrix4 result = Yaw(radians);
    result.values[3][0] = x;
    result.values[3][1] = y;
    result.values[3][2] = z;
    return result;
}

Vec3 TranslationRow(const Matrix4& matrix) noexcept
{
    return {matrix.values[3][0], matrix.values[3][1], matrix.values[3][2]};
}

bool TestStationMotionSurvivesAndLaterGunAimDoesNot() noexcept
{
    const Matrix4 stationAtCapture = Translation(10.0F, 2.0F, -4.0F);
    const Matrix4 cameraInStation = Multiply(
        Translation(0.0F, 1.4F, -0.5F),
        Yaw(0.35F));
    const Matrix4 sourceAtCapture =
        Multiply(cameraInStation, stationAtCapture);
    const auto anchor = bfvr::stereo::CaptureD3D8MountedCameraAnchor(
        sourceAtCapture,
        stationAtCapture);
    if (!anchor.has_value() || !NearlyEqual(*anchor, cameraInStation))
    {
        return false;
    }

    const Matrix4 movedStation = Multiply(
        Yaw(-0.6F),
        Translation(14.0F, 2.5F, 9.0F));
    const Matrix4 expected = Multiply(cameraInStation, movedStation);
    const auto decoupled =
        bfvr::stereo::ComposeD3D8MountedCameraFromAnchor(
            *anchor,
            movedStation);

    // This is the native camera if a child turret yaws after capture. It must
    // differ from the reconstructed station-relative camera.
    const Matrix4 nativeAimed = Multiply(
        Multiply(cameraInStation, Yaw(kHalfPi)),
        movedStation);
    return decoupled.has_value() && NearlyEqual(*decoupled, expected) &&
        !NearlyEqual(*decoupled, nativeAimed);
}

bool TestGunPivotTranslationIsNotInherited() noexcept
{
    const Matrix4 station = Identity();
    const Matrix4 cameraInStation = Translation(0.0F, 1.2F, -0.8F);
    const auto anchor = bfvr::stereo::CaptureD3D8MountedCameraAnchor(
        cameraInStation,
        station);
    if (!anchor.has_value())
    {
        return false;
    }
    const Matrix4 nativeAimed = Multiply(cameraInStation, Yaw(kHalfPi));
    const auto decoupled =
        bfvr::stereo::ComposeD3D8MountedCameraFromAnchor(*anchor, station);
    return decoupled.has_value() &&
        NearlyEqual(*decoupled, cameraInStation) &&
        !NearlyEqual(*decoupled, nativeAimed);
}

bool TestInvalidTransformsFailClosed() noexcept
{
    Matrix4 invalid = Identity();
    invalid.values[0][0] = 0.0F;
    return !bfvr::stereo::CaptureD3D8MountedCameraAnchor(
                Identity(),
                invalid).has_value() &&
        !bfvr::stereo::ComposeD3D8MountedCameraFromAnchor(
                invalid,
                Identity()).has_value();
}

bool TestDefaultCoupledSeatLocalTogglePolicy() noexcept
{
    bfvr::stereo::MountedCameraControlState state = {};
    auto transition = bfvr::stereo::UpdateMountedCameraControl(
        state,
        0x1000,
        0);
    if (!transition.stationChanged || state.decoupled)
    {
        return false;
    }
    transition = bfvr::stereo::UpdateMountedCameraControl(
        state,
        0x1000,
        1);
    if (!transition.toggleApplied || !transition.decouplingChanged ||
        !state.decoupled)
    {
        return false;
    }
    transition = bfvr::stereo::UpdateMountedCameraControl(
        state,
        0x1000,
        2);
    if (!transition.toggleApplied || state.decoupled)
    {
        return false;
    }
    (void)bfvr::stereo::UpdateMountedCameraControl(state, 0x1000, 3);
    transition = bfvr::stereo::UpdateMountedCameraControl(
        state,
        0x2000,
        3);
    if (!transition.stationChanged || !transition.decouplingChanged ||
        state.decoupled)
    {
        return false;
    }
    transition = bfvr::stereo::UpdateMountedCameraControl(
        state,
        0x2000,
        4);
    if (!transition.toggleApplied || !state.decoupled)
    {
        return false;
    }
    transition = bfvr::stereo::UpdateMountedCameraControl(state, 0, 4);
    return transition.stationChanged && transition.decouplingChanged &&
        !state.decoupled;
}

bool TestToggleOutsideStationIsConsumedAndIgnored() noexcept
{
    bfvr::stereo::MountedCameraControlState state = {};
    const auto ignored = bfvr::stereo::UpdateMountedCameraControl(
        state,
        0,
        1);
    const auto entered = bfvr::stereo::UpdateMountedCameraControl(
        state,
        0x3000,
        1);
    return ignored.toggleIgnored && !state.decoupled &&
        entered.stationChanged && !entered.toggleApplied;
}

bool TestMountedVisibilityMarginIsStateLocal() noexcept
{
    return std::fabs(
               bfvr::stereo::SelectD3D8VisibilityFrustumVerticalScale(false) -
               1.50F) <= kTolerance &&
        std::fabs(
            bfvr::stereo::SelectD3D8VisibilityFrustumVerticalScale(true) -
            2.00F) <= kTolerance;
}

// Composes the runtime head path over a station anchor, exactly as the
// presentation hook does, so the tests measure the same camera the game draws.
Matrix4 ComposedHeadCamera(
    const Matrix4& cameraInStation,
    const Matrix4& stationWorld,
    const Matrix4& relativeHeadCamera) noexcept
{
    return Multiply(relativeHeadCamera, Multiply(cameraInStation, stationWorld));
}

// Inside the interior volume the clamped camera must reproduce the existing
// unclamped head composition exactly, including in a yawed station frame.
bool TestClampedHeadInsideVolumeMatchesUnclampedComposition() noexcept
{
    const Matrix4 cameraInStation = Translation(0.50F, 0.00F, 0.00F);
    const Matrix4 stationWorld = YawAt(0.30F, 7.0F, 1.0F, 3.0F);
    const Matrix4 relativeHeadCamera = YawAt(0.35F, 0.30F, 0.10F, 0.20F);
    const Matrix4 composed = ComposedHeadCamera(
        cameraInStation,
        stationWorld,
        relativeHeadCamera);
    const auto clamped = bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
        composed,
        cameraInStation,
        stationWorld,
        bfvr::stereo::kTankStationVolume);
    return clamped.has_value() && NearlyEqual(*clamped, composed);
}

// A head outside the volume is moved to the nearest boundary of the volume.
bool TestClampedHeadOutsideVolumeSnapsToNearestBoundary() noexcept
{
    const Matrix4 cameraInStation = Translation(0.00F, 1.20F, -0.80F);
    const Matrix4 relativeHeadCamera = YawAt(0.00F, 1.00F, -0.50F, 0.90F);
    const auto clamped = bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
        ComposedHeadCamera(
            cameraInStation,
            Identity(),
            relativeHeadCamera),
        cameraInStation,
        Identity(),
        bfvr::stereo::kTankStationVolume);
    if (!clamped.has_value())
    {
        return false;
    }
    const Vec3 expected{0.45F, 0.90F, -0.20F};
    return NearlyEqual(TranslationRow(*clamped), expected);
}

// Only the axes that leave the volume are reduced; an axis already inside the
// volume is untouched, so a head that fits on one axis is not moved.
bool TestClampReducesOnlyTheAxisThatLeavesTheVolume() noexcept
{
    const Matrix4 cameraInStation = Identity();
    const Matrix4 relativeHeadCamera = YawAt(0.00F, 0.10F, 1.00F, 0.20F);
    const auto clamped = bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
        ComposedHeadCamera(
            cameraInStation,
            Identity(),
            relativeHeadCamera),
        cameraInStation,
        Identity(),
        bfvr::stereo::kTankStationVolume);
    if (!clamped.has_value())
    {
        return false;
    }
    const Vec3 expected{0.10F, 0.30F, 0.20F};
    return NearlyEqual(TranslationRow(*clamped), expected);
}

// The clamped head offset never exceeds the half-extents in any axis.
bool TestClampedHeadNeverExceedsHalfExtents() noexcept
{
    const Matrix4 cameraInStation = Translation(0.60F, 0.20F, -0.30F);
    const Matrix4 relativeHeadCamera = YawAt(0.00F, 5.00F, 2.00F, 4.00F);
    const auto clamped = bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
        ComposedHeadCamera(
            cameraInStation,
            Identity(),
            relativeHeadCamera),
        cameraInStation,
        Identity(),
        bfvr::stereo::kTankStationVolume);
    if (!clamped.has_value())
    {
        return false;
    }
    const Vec3 offsetInStation{
        clamped->values[3][0] - cameraInStation.values[3][0],
        clamped->values[3][1] - cameraInStation.values[3][1],
        clamped->values[3][2] - cameraInStation.values[3][2]};
    return std::fabs(offsetInStation.x) <=
            bfvr::stereo::kTankStationVolume.halfWidth + kTolerance &&
        std::fabs(offsetInStation.y) <=
            bfvr::stereo::kTankStationVolume.halfHeight + kTolerance &&
        std::fabs(offsetInStation.z) <=
            bfvr::stereo::kTankStationVolume.halfDepth + kTolerance &&
        NearlyEqual(offsetInStation, Vec3{
            bfvr::stereo::kTankStationVolume.halfWidth,
            bfvr::stereo::kTankStationVolume.halfHeight,
            bfvr::stereo::kTankStationVolume.halfDepth});
}

// The clamp reduces position only; the head orientation is untouched, including
// when the clamp actually moves the head.
bool TestClampPreservesRotationExactly() noexcept
{
    const Matrix4 relativeHeadCamera = YawAt(0.40F, 5.00F, 2.00F, 4.00F);
    const auto clamped = bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
        ComposedHeadCamera(
            Identity(),
            Identity(),
            relativeHeadCamera),
        Identity(),
        Identity(),
        bfvr::stereo::kTankStationVolume);
    if (!clamped.has_value())
    {
        return false;
    }
    for (std::size_t row = 0; row < 3; ++row)
    {
        for (std::size_t column = 0; column < 3; ++column)
        {
            if (std::fabs(
                    clamped->values[row][column] -
                    relativeHeadCamera.values[row][column]) > kTolerance)
            {
                return false;
            }
        }
    }
    return NearlyEqual(TranslationRow(*clamped), Vec3{
        bfvr::stereo::kTankStationVolume.halfWidth,
        bfvr::stereo::kTankStationVolume.halfHeight,
        bfvr::stereo::kTankStationVolume.halfDepth});
}

// The head offset is measured in the hull's own axes, so a station-local head
// offset is clamped along the axis it actually crosses and then mapped back to
// world through the station rotation. A station yawed by pi/2 maps station-local
// +Z to world +X, so a station-local offset exceeding half depth is reduced to
// half depth and appears along world +X.
bool TestClampMapsHeadOffsetThroughStationYaw() noexcept
{
    const Matrix4 stationWorld = YawAt(kHalfPi, 10.0F, 0.0F, 5.0F);
    const Matrix4 relativeHeadCamera = YawAt(0.00F, 0.00F, 0.00F, 1.00F);
    const auto clamped = bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
        ComposedHeadCamera(
            Identity(),
            stationWorld,
            relativeHeadCamera),
        Identity(),
        stationWorld,
        bfvr::stereo::kTankStationVolume);
    if (!clamped.has_value())
    {
        return false;
    }
    // Station-local +Z is world +X for this yaw, so the clamped head sits at
    // half depth from the anchor along world +X.
    const Vec3 expected{10.00F + bfvr::stereo::kTankStationVolume.halfDepth,
        0.00F, 5.00F};
    return NearlyEqual(TranslationRow(*clamped), expected);
}

// A station-local offset already inside the volume is not affected by the
// station's yaw: the mapped position equals the unclamped composition.
bool TestInsideOffsetIsUnaffectedByStationYaw() noexcept
{
    const Matrix4 stationWorld = YawAt(kHalfPi, 10.0F, 0.0F, 5.0F);
    const Matrix4 relativeHeadCamera = YawAt(0.00F, 0.20F, 0.10F, 0.20F);
    const Matrix4 composed = ComposedHeadCamera(
        Identity(),
        stationWorld,
        relativeHeadCamera);
    const auto clamped = bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
        composed,
        Identity(),
        stationWorld,
        bfvr::stereo::kTankStationVolume);
    if (!clamped.has_value())
    {
        return false;
    }
    // Station-local +X is world -Z and station-local +Z is world +X for this
    // yaw, so the world position is the anchor plus the unchanged offset.
    const Vec3 expected{10.20F, 0.10F, 4.80F};
    return NearlyEqual(TranslationRow(*clamped), expected) &&
        NearlyEqual(*clamped, composed);
}

// Invalid offsets, degenerate volumes, and non-rigid inputs fail closed.
bool TestClampFailClosedOnInvalidInputs() noexcept
{
    const float nan = std::nanf("");
    if (bfvr::stereo::ClampStationLocalOffset(
            Vec3{nan, 0.0F, 0.0F},
            bfvr::stereo::kTankStationVolume).has_value())
    {
        return false;
    }
    const auto insideVolume = bfvr::stereo::ClampStationLocalOffset(
        Vec3{0.10F, 0.10F, 0.10F},
        bfvr::stereo::kTankStationVolume);
    if (!insideVolume.has_value() ||
        !NearlyEqual(*insideVolume, Vec3{0.10F, 0.10F, 0.10F}))
    {
        return false;
    }
    if (bfvr::stereo::ClampStationLocalOffset(
            Vec3{0.10F, 0.10F, 0.10F},
            {0.00F, 0.30F, 0.60F}).has_value())
    {
        return false;
    }
    if (bfvr::stereo::ClampStationLocalOffset(
            Vec3{0.10F, 0.10F, 0.10F},
            {0.45F, -0.30F, 0.60F}).has_value())
    {
        return false;
    }
    Matrix4 invalid = Identity();
    invalid.values[0][0] = 0.0F;
    if (bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
            invalid,
            Identity(),
            Identity(),
            bfvr::stereo::kTankStationVolume).has_value())
    {
        return false;
    }
    Matrix4 nonFinite = Identity();
    nonFinite.values[3][1] = nan;
    if (bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
            nonFinite,
            Identity(),
            Identity(),
            bfvr::stereo::kTankStationVolume).has_value())
    {
        return false;
    }
    Matrix4 nonRigidStation = Identity();
    nonRigidStation.values[2][2] = 0.0F;
    if (bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
            Identity(),
            Identity(),
            nonRigidStation,
            bfvr::stereo::kTankStationVolume).has_value())
    {
        return false;
    }
    return !bfvr::stereo::ClampD3D8HeadOffsetToStationVolume(
        Identity(),
        Identity(),
        Identity(),
        {0.45F, 0.30F, -0.60F}).has_value();
}

// The volume policy resolves to the documented envelopes, and an unavailable
// vehicle class keeps the default (larger) envelope rather than a tighter one,
// so an unknown station clamps the least.
bool TestVolumePolicySelectsDocumentedVolumes() noexcept
{
    const MountedStationVolume& air = bfvr::stereo::SelectMountedStationVolume(
        bfvr::stereo::MountedStationClass::Air);
    const MountedStationVolume& land = bfvr::stereo::SelectMountedStationVolume(
        bfvr::stereo::MountedStationClass::Land);
    const MountedStationVolume& unknown = bfvr::stereo::SelectMountedStationVolume(
        bfvr::stereo::MountedStationClass::Unknown);
    if (air.halfWidth != bfvr::stereo::kAircraftStationVolume.halfWidth ||
        air.halfHeight != bfvr::stereo::kAircraftStationVolume.halfHeight ||
        air.halfDepth != bfvr::stereo::kAircraftStationVolume.halfDepth)
    {
        return false;
    }
    if (land.halfWidth != bfvr::stereo::kTankStationVolume.halfWidth ||
        land.halfHeight != bfvr::stereo::kTankStationVolume.halfHeight ||
        land.halfDepth != bfvr::stereo::kTankStationVolume.halfDepth)
    {
        return false;
    }
    if (unknown.halfWidth != bfvr::stereo::kDefaultMountedStationVolume.halfWidth ||
        unknown.halfHeight != bfvr::stereo::kDefaultMountedStationVolume.halfHeight ||
        unknown.halfDepth != bfvr::stereo::kDefaultMountedStationVolume.halfDepth)
    {
        return false;
    }
    // The default envelope is the larger one, so an unknown class clamps less
    // than either documented class.
    return &unknown == &bfvr::stereo::kDefaultMountedStationVolume &&
        unknown.halfWidth >= air.halfWidth &&
        unknown.halfHeight >= air.halfHeight &&
        unknown.halfDepth >= air.halfDepth &&
        &land == &bfvr::stereo::kTankStationVolume;
}
// Reuses the production anchor inverse to convert a rigid camera-world matrix to
// its world-to-camera view, validating the round trip back to identity.
std::optional<Matrix4> CameraWorldToView(const Matrix4& cameraWorld) noexcept
{
    const auto view =
        bfvr::stereo::CaptureD3D8MountedCameraAnchor(Identity(), cameraWorld);
    if (!view.has_value())
    {
        return std::nullopt;
    }
    const auto roundTrip =
        bfvr::stereo::ComposeD3D8MountedCameraFromAnchor(*view, cameraWorld);
    return roundTrip.has_value() && NearlyEqual(*roundTrip, Identity())
        ? std::optional<Matrix4>(*view)
        : std::nullopt;
}

// P12.3 regression (final): the anchored (gun-decoupled) mounted camera is
// composed with the OpenXR runtime head as the presentation hook does, then the
// runtime eye-relative stereo math is exercised against the same synthetic OpenXR
// poses. A neutral head reproduces the original native pre-HMD camera (no jump),
// the moved anchor tracks the independent base, the anchored path diverges from a
// native gun-following camera, and the eye math agrees between direct and staged
// references while rejecting an extra or missing head, for both eyes.
bool TestAnchoredMountedHeadActivationAndEyeContrast() noexcept
{
    // Synthetic independent rigid base B at its reference pose B0.
    const Matrix4 baseAtCapture = Translation(10.0F, 2.0F, -4.0F);
    const Matrix4 cameraInBase = Multiply(
        Translation(0.0F, 1.4F, -0.5F),
        Yaw(0.35F));
    const Matrix4 nativePreHmd = Multiply(cameraInBase, baseAtCapture);
    const auto anchor = bfvr::stereo::CaptureD3D8MountedCameraAnchor(
        nativePreHmd, baseAtCapture);
    if (!anchor.has_value() || !NearlyEqual(*anchor, cameraInBase))
    {
        return false;
    }

    const bfvr::stereo::Pose referenceHead{
        {0.0F, 1.6F, 0.0F}, {0.0F, 0.0F, 0.0F, 1.0F}};

    // Neutral head activation must reproduce the original native pre-HMD camera
    // exactly: route the captured anchor through the same production path
    // (anchor -> camera-world) and then the head compose with the neutral head,
    // then compare the final matrix to the original native pre-HMD camera. This
    // exercises the code under test rather than bypassing the anchor step.
    const auto anchoredAtCapture =
        bfvr::stereo::ComposeD3D8MountedCameraFromAnchor(*anchor, baseAtCapture);
    if (!anchoredAtCapture.has_value())
    {
        return false;
    }
    const auto neutral = bfvr::stereo::ComposeRuntimeHeadWithD3D8Camera(
        *anchoredAtCapture, referenceHead, referenceHead, 1.0F);
    if (!neutral.has_value() || !NearlyEqual(*neutral, nativePreHmd))
    {
        return false;
    }

    // Independent base B moves with a noncommuting yaw then translation.
    const Matrix4 movedBase = Multiply(
        Yaw(-0.6F),
        Translation(14.0F, 2.5F, 9.0F));
    const auto anchoredMoved =
        bfvr::stereo::ComposeD3D8MountedCameraFromAnchor(*anchor, movedBase);
    if (!anchoredMoved.has_value())
    {
        return false;
    }
    // The moved anchor must track the base: catch a silently ignored base move.
    if (!NearlyEqual(*anchoredMoved, Multiply(cameraInBase, movedBase)))
    {
        return false;
    }

    // Head with independent pitch/roll so its orientation does not commute with
    // the base yaw; combined with the base translation/rotation the two rigid
    // transforms are genuinely noncommuting.
    const bfvr::stereo::Pose currentHead{
        {0.0F, 1.6F, -0.25F},
        {0.183013F, 0.683013F, -0.183013F, 0.683013F}};
    const auto composed = bfvr::stereo::ComposeRuntimeHeadWithD3D8Camera(
        *anchoredMoved, referenceHead, currentHead, 1.0F);
    if (!composed.has_value())
    {
        return false;
    }

    // A native gun-following camera inherits the gun yaw; the anchor decouples
    // from it, so the two composed paths must differ.
    const Matrix4 nativeAimed = Multiply(
        Multiply(cameraInBase, Yaw(kHalfPi)),
        movedBase);
    const auto nativeComposed = bfvr::stereo::ComposeRuntimeHeadWithD3D8Camera(
        nativeAimed, referenceHead, currentHead, 1.0F);
    if (!nativeComposed.has_value() ||
        NearlyEqual(*composed, *nativeComposed))
    {
        return false;
    }

    // The runtime eye-relative stereo math takes a world-to-camera VIEW, not the
    // camera-world matrix. Convert each rigid camera with the production inverse
    // and validate the round trip back to identity.
    const auto anchoredView = CameraWorldToView(*anchoredMoved);
    const auto composedView = CameraWorldToView(*composed);
    if (!anchoredView.has_value() || !composedView.has_value())
    {
        return false;
    }

    const bfvr::stereo::FovTangents fov{-1.0F, 1.0F, 1.0F, -1.0F};
    const auto projection =
        bfvr::stereo::MakeD3D8ProjectionFromFovTangents(fov, 0.1F, 100.0F);
    const auto eyes = bfvr::stereo::ComputeEyePoses(currentHead, 0.064F);
    if (!projection.has_value() || !eyes.has_value())
    {
        return false;
    }

    // Direct path: anchored base view + reference head -> current eye poses.
    const auto directPair = bfvr::stereo::MakeRuntimePoseD3D8StereoPair(
        *anchoredView, *projection, referenceHead,
        eyes->left, eyes->right, fov, fov, 1.0F);
    // Staged path: HMD-composed view + current head -> current eye poses. Both
    // eyes must agree with the direct path (the head is applied consistently).
    const auto stagedPair = bfvr::stereo::MakeRuntimePoseD3D8StereoPair(
        *composedView, *projection, currentHead,
        eyes->left, eyes->right, fov, fov, 1.0F);
    if (!directPair.has_value() || !stagedPair.has_value())
    {
        return false;
    }
    if (!NearlyEqual(directPair->leftView, stagedPair->leftView) ||
        !NearlyEqual(directPair->rightView, stagedPair->rightView))
    {
        return false;
    }

    // Incorrect extra-head: the composed view already holds the head, yet the
    // math is told the old reference, so the re-applied head must change each eye.
    const auto extraPair = bfvr::stereo::MakeRuntimePoseD3D8StereoPair(
        *composedView, *projection, referenceHead,
        eyes->left, eyes->right, fov, fov, 1.0F);
    // Missing-head: an uncomposed view with the current head as reference drops
    // the head entirely, so each eye must differ from the correct pair.
    const auto missingPair = bfvr::stereo::MakeRuntimePoseD3D8StereoPair(
        *anchoredView, *projection, currentHead,
        eyes->left, eyes->right, fov, fov, 1.0F);
    if (!extraPair.has_value() || !missingPair.has_value())
    {
        return false;
    }
    // Direct and staged must agree per eye (the head is applied consistently
    // across both valid constructions), while the incorrect extra-head and
    // missing-head variants must differ from the correct pair for each eye.
    return NearlyEqual(directPair->leftView, stagedPair->leftView) &&
        NearlyEqual(directPair->rightView, stagedPair->rightView) &&
        !NearlyEqual(directPair->leftView, directPair->rightView) &&
        !NearlyEqual(directPair->leftView, extraPair->leftView) &&
        !NearlyEqual(directPair->rightView, extraPair->rightView) &&
        !NearlyEqual(directPair->leftView, missingPair->leftView) &&
        !NearlyEqual(directPair->rightView, missingPair->rightView);
}

// --- MountedStickCameraPolicy deterministic harness -------------------------
// Pure right-stick heading integrator: no runtime, no allocations, caller owns
// all timing/monotonicity. Values below are unit-test fixtures, not product
// constants.

MountedStickCameraLimits ValidStickLimits(
    float deadzone = 0.0F,
    float rate = 0.3F,
    float limit = 1.0F,
    std::int64_t maxIntervalNs = 1000000000LL) noexcept
{
    MountedStickCameraLimits limits{};
    limits.deadzone = deadzone;
    limits.yawRateRadPerSec = rate;
    limits.pitchRateRadPerSec = rate;
    limits.yawLimitRad = limit;
    limits.pitchLimitRad = limit;
    limits.maxIntegrationIntervalNs = maxIntervalNs;
    return limits;
}

MountedStickCameraInput StickInput(
    std::uint64_t counter,
    std::uint64_t gen,
    std::uint64_t seq,
    std::int64_t tNs,
    float x = 0.0F,
    float y = 0.0F,
    bool tracking = true,
    bool stickValid = true,
    bool anchorValid = true) noexcept
{
    MountedStickCameraInput in{};
    in.operatorToggleCounter = counter;
    in.seatGeneration = gen;
    in.anchorValid = anchorValid;
    in.tracking = tracking;
    in.stickValid = stickValid;
    in.requestSequence = seq;
    in.predictedTimeNs = tNs;
    in.stickX = x;
    in.stickY = y;
    return in;
}

// First-seat edge is consumed with no enable; a later same-seat edge activates.
MountedStickCameraOutput ActivateStick(
    MountedStickCameraState& state,
    const MountedStickCameraLimits& limits,
    std::uint64_t gen) noexcept
{
    static_cast<void>(StepMountedStickCameraPolicy(
        state, StickInput(1, gen, 1, 1000000000LL), limits));
    return StepMountedStickCameraPolicy(
        state, StickInput(2, gen, 2, 2000000000LL), limits);
}

// Edge/lifecycle: no enable on first seat or a simultaneous seat change;
// inactive without a fresh edge; activation is zero-offset; explicit off persists
// across a repeated counter but a later edge re-enables; seat-missing then
// same-gen reentry needs a later edge.
bool TestStickActivationLifecycle() noexcept
{
    const auto L = ValidStickLimits();
    MountedStickCameraState s{};
    // First seat (gen 7), fresh edge: consumed, never enables.
    auto o = StepMountedStickCameraPolicy(s, StickInput(1, 7, 1, 1000000000LL), L);
    if (o.active || !o.operatorEdgeConsumed || o.yawOffsetRad != 0.0F)
        return false;
    // No fresh edge keeps it inactive even with a valid seat.
    o = StepMountedStickCameraPolicy(s, StickInput(1, 7, 2, 2000000000LL), L);
    if (o.active)
        return false;
    // Fresh edge coinciding with a seat change (7 -> 8) deactivates, never enables.
    o = StepMountedStickCameraPolicy(s, StickInput(2, 8, 3, 3000000000LL), L);
    if (o.active || o.yawOffsetRad != 0.0F)
        return false;

    // Activation -> explicit off -> repeated counter stays off -> later edge
    // re-enables -> seat missing -> same-gen reentry needs a later edge.
    MountedStickCameraState a{};
    o = ActivateStick(a, L, 5);
    if (!o.active || o.yawOffsetRad != 0.0F)
        return false; // zero offset on activation
    o = StepMountedStickCameraPolicy(a, StickInput(3, 5, 3, 3000000000LL), L);
    if (o.active || a.active)
        return false; // explicit off
    o = StepMountedStickCameraPolicy(a, StickInput(3, 5, 4, 4000000000LL), L);
    if (o.active || o.operatorEdgeConsumed)
        return false; // repeated counter ignored
    o = StepMountedStickCameraPolicy(a, StickInput(4, 5, 5, 5000000000LL), L);
    if (!o.active || !a.active)
        return false; // later edge re-enables
    o = StepMountedStickCameraPolicy(a, StickInput(5, 0, 6, 6000000000LL), L);
    if (o.active)
        return false; // seat missing disables
    o = StepMountedStickCameraPolicy(a, StickInput(6, 5, 7, 7000000000LL), L);
    if (o.active || !o.operatorEdgeConsumed)
        return false; // reentry edge consumed, no enable
    o = StepMountedStickCameraPolicy(a, StickInput(7, 5, 8, 8000000000LL), L);
    return o.active && a.active; // later edge enables
}

// Disable gates: invalid limits (rate <= 0) fail validation and never activate;
// once active, an invalid-limits step disables; loss of the stationary anchor
// disables.
bool TestStickDisableGates() noexcept
{
    MountedStickCameraState s{};
    auto bad = ValidStickLimits();
    bad.yawRateRadPerSec = 0.0F;
    if (IsValidMountedStickCameraLimits(bad))
        return false;
    if (ActivateStick(s, bad, 5).active || s.active)
        return false;
    MountedStickCameraState active{};
    ActivateStick(active, ValidStickLimits(), 5);
    auto badNow = ValidStickLimits();
    badNow.pitchRateRadPerSec = 0.0F;
    auto o = StepMountedStickCameraPolicy(active, StickInput(3, 5, 3, 3000000000LL), badNow);
    if (o.active || active.active || active.yawOffsetRad != 0.0F)
        return false;
    MountedStickCameraState s2{};
    ActivateStick(s2, ValidStickLimits(), 5);
    o = StepMountedStickCameraPolicy(
        s2, StickInput(3, 5, 3, 3000000000LL, 0.0F, 0.0F, true, true, false),
        ValidStickLimits());
    return !o.active && !s2.active && s2.yawOffsetRad == 0.0F;
}

// Reviewer repro 1: fresh toggle over observed same seat, valid tracking/time/
// axis but stickValid=false (stale focus) must NOT activate and must consume edge.
bool TestStickActivationRefusesStaleFocus() noexcept
{
    MountedStickCameraState s{};
    const auto L = ValidStickLimits();
    static_cast<void>(StepMountedStickCameraPolicy(s, StickInput(1, 5, 1, 1000000000LL), L));
    const auto o = StepMountedStickCameraPolicy(
        s, StickInput(2, 5, 2, 2000000000LL, 0.0F, 0.0F, true, false), L);
    return !o.active && !s.active && o.operatorEdgeConsumed && s.lastOperatorToggle == 2;
}

// Reviewer repro 2: valid activation at t0 is exactly zero, and the next fresh
// valid full-stick sample at t0+10ms integrates that first interval (rate*10ms).
bool TestStickActivatesThenIntegratesFirstInterval() noexcept
{
    MountedStickCameraState s{};
    const auto L = ValidStickLimits(0.0F, 0.3F, 1.0F, 1000000000LL);
    static_cast<void>(StepMountedStickCameraPolicy(s, StickInput(1, 5, 1, 1000000000LL), L));
    const auto act = StepMountedStickCameraPolicy(
        s, StickInput(2, 5, 2, 2000000000LL, 0.0F, 0.0F), L);
    if (!act.active || act.yawOffsetRad != 0.0F)
        return false;
    const std::int64_t t1 = 2000000000LL + 10000000LL; // t0 + 10 ms
    const auto first = StepMountedStickCameraPolicy(
        s, StickInput(2, 5, 3, t1, 1.0F, 0.0F), L);
    return first.sampleIntegrated && std::fabs(first.yawOffsetRad - 0.3F * 0.01F) <= kTolerance;
}

// Sign/unit integration over known 1 s deltas at 0.3 rad/s, then absolute clamp.
bool TestStickIntegrationUnitsAndClamp() noexcept
{
    MountedStickCameraState s{};
    const auto L = ValidStickLimits(0.0F, 0.3F, 0.5F, 1000000000LL);
    ActivateStick(s, L, 5);
    const auto at = [&](std::uint64_t seq, std::int64_t t, float x, float y)
    {
        return StepMountedStickCameraPolicy(s, StickInput(2, 5, seq, t, x, y), L);
    };
    if (!at(3, 3000000000LL, 1.0F, 0.0F).sampleIntegrated ||
        std::fabs(s.yawOffsetRad - 0.3F) > kTolerance)
        return false;
    if (at(4, 4000000000LL, -1.0F, 0.0F).yawOffsetRad != 0.0F)
        return false;
    if (std::fabs(at(5, 5000000000LL, 0.0F, 1.0F).pitchOffsetRad - 0.3F) > kTolerance)
        return false;
    if (at(6, 6000000000LL, 0.0F, -1.0F).pitchOffsetRad != 0.0F)
        return false;
    float expected = 0.0F;
    for (int i = 0; i < 5; ++i)
    {
        const std::uint64_t seq = 7u + static_cast<std::uint64_t>(i);
        const std::int64_t t = 7000000000LL + static_cast<std::int64_t>(i) * 1000000000LL;
        at(seq, t, 1.0F, 0.0F);
        expected = std::min(expected + 0.3F, 0.5F);
        if (std::fabs(s.yawOffsetRad - expected) > kTolerance)
            return false;
    }
    return s.yawOffsetRad <= 0.5F + kTolerance && std::fabs(s.yawOffsetRad - 0.5F) <= kTolerance;
}

// Rejections hold the heading and never double-integrate. Each row runs on a
// fresh active integrator at a known 0.3 rad yaw. Then: a long gap rebaselines
// (no catch-up) while a following short gap integrates; tracking loss holds,
// first valid sample only rebaselines, next resumes.
bool TestStickRejectionHoldsHeading() noexcept
{
    const float nan = std::nanf("");
    // Each row: a fresh active integrator at 0.3 rad yaw, then one rejection that
    // must not integrate and must hold the heading.
    const MountedStickCameraInput rej[] = {
        StickInput(2, 5, 3, 4000000000LL, 1.0F, 0.0F),             // duplicate sequence
        StickInput(2, 5, 4, 3000000000LL, 1.0F, 0.0F),             // non-increasing time
        StickInput(2, 5, 4, 4000000000LL, nan, 0.0F),              // non-finite stick
        StickInput(2, 5, 4, 4000000000LL, 2.0F, 0.0F),             // out-of-range stick
        StickInput(2, 5, 4, 4000000000LL, 1.0F, 0.0F, false, true), // tracking loss
        StickInput(2, 5, 4, 4000000000LL, 1.0F, 0.0F, true, false), // stale focus
    };
    for (const auto& in : rej)
    {
        MountedStickCameraState s{};
        const auto L = ValidStickLimits();
        ActivateStick(s, L, 5);
        static_cast<void>(StepMountedStickCameraPolicy(s, StickInput(2, 5, 3, 3000000000LL, 1.0F, 0.0F), L));
        const float held = s.yawOffsetRad; // 0.3
        const auto o = StepMountedStickCameraPolicy(s, in, L);
        if (o.sampleIntegrated || std::fabs(s.yawOffsetRad - held) > kTolerance)
            return false;
    }

    MountedStickCameraState s{};
    const auto L = ValidStickLimits(0.0F, 0.3F, 1.0F, 1000000000LL);
    ActivateStick(s, L, 5);
    auto o = StepMountedStickCameraPolicy(s, StickInput(2, 5, 3, 5000000000LL, 1.0F, 0.0F), L); // dt 3s > 1s
    if (o.sampleIntegrated || std::fabs(s.yawOffsetRad) > kTolerance)
        return false; // long gap: no catch-up
    o = StepMountedStickCameraPolicy(s, StickInput(2, 5, 4, 6000000000LL, 1.0F, 0.0F), L); // dt 1s
    if (!o.sampleIntegrated || std::fabs(s.yawOffsetRad - 0.3F) > kTolerance)
        return false;

    MountedStickCameraState s2{};
    ActivateStick(s2, ValidStickLimits(), 5);
    static_cast<void>(StepMountedStickCameraPolicy(s2, StickInput(2, 5, 3, 3000000000LL, 1.0F, 0.0F), ValidStickLimits()));
    const float h = s2.yawOffsetRad;
    if (!StepMountedStickCameraPolicy(s2, StickInput(2, 5, 4, 4000000000LL, 1.0F, 0.0F, false, true), ValidStickLimits()).trackingSuspended)
        return false; // tracking loss suspends
    if (std::fabs(s2.yawOffsetRad - h) > kTolerance)
        return false; // heading held
    if (StepMountedStickCameraPolicy(s2, StickInput(2, 5, 5, 5000000000LL, 1.0F, 0.0F), ValidStickLimits()).sampleIntegrated)
        return false; // first valid only rebaselines
    o = StepMountedStickCameraPolicy(s2, StickInput(2, 5, 6, 6000000000LL, 1.0F, 0.0F), ValidStickLimits());
    return o.sampleIntegrated && std::fabs(o.yawOffsetRad - (h + 0.3F)) <= kTolerance;
}

// Deadzone + release: stick inside the deadzone (and a released neutral stick)
// holds the heading rather than recentering; only outside-deadzone motion integrates
// proportionally to the (non-full) axis. Expected is computed independently:
// 0.3 axis * 0.3 rad/s * 1 s = 0.09 rad.
bool TestStickDeadzoneAndReleaseHold() noexcept
{
    MountedStickCameraState s{};
    const auto L = ValidStickLimits(0.2F, 0.3F, 1.0F, 1000000000LL);
    ActivateStick(s, L, 5);
    const float expected = 0.3F * 0.3F * 1.0F; // 0.09 rad for non-full stick over 1 s
    if (StepMountedStickCameraPolicy(s, StickInput(2, 5, 3, 3000000000LL, 0.1F, 0.0F), L).yawOffsetRad != 0.0F)
        return false; // inside deadzone: holds at zero
    if (std::fabs(StepMountedStickCameraPolicy(s, StickInput(2, 5, 4, 4000000000LL, 0.3F, 0.0F), L).yawOffsetRad - expected) > kTolerance)
        return false; // outside deadzone integrates proportionally
    return std::fabs(StepMountedStickCameraPolicy(s, StickInput(2, 5, 5, 5000000000LL, 0.0F, 0.0F), L).yawOffsetRad - expected) <= kTolerance; // release holds
}

struct NamedTest
{
    const char* name;
    bool (*check)() noexcept;
};
} // namespace

int main()
{
    const NamedTest tests[] = {
        {"StationMotionSurvivesAndLaterGunAimDoesNot",
            TestStationMotionSurvivesAndLaterGunAimDoesNot},
        {"GunPivotTranslationIsNotInherited",
            TestGunPivotTranslationIsNotInherited},
        {"InvalidTransformsFailClosed", TestInvalidTransformsFailClosed},
        {"DefaultCoupledSeatLocalTogglePolicy",
            TestDefaultCoupledSeatLocalTogglePolicy},
        {"ToggleOutsideStationIsConsumedAndIgnored",
            TestToggleOutsideStationIsConsumedAndIgnored},
        {"MountedVisibilityMarginIsStateLocal",
            TestMountedVisibilityMarginIsStateLocal},
        {"ClampedHeadInsideVolumeMatchesUnclampedComposition",
            TestClampedHeadInsideVolumeMatchesUnclampedComposition},
        {"ClampedHeadOutsideVolumeSnapsToNearestBoundary",
            TestClampedHeadOutsideVolumeSnapsToNearestBoundary},
        {"ClampReducesOnlyTheAxisThatLeavesTheVolume",
            TestClampReducesOnlyTheAxisThatLeavesTheVolume},
        {"ClampedHeadNeverExceedsHalfExtents",
            TestClampedHeadNeverExceedsHalfExtents},
        {"ClampPreservesRotationExactly", TestClampPreservesRotationExactly},
        {"ClampMapsHeadOffsetThroughStationYaw",
            TestClampMapsHeadOffsetThroughStationYaw},
        {"InsideOffsetIsUnaffectedByStationYaw",
            TestInsideOffsetIsUnaffectedByStationYaw},
        {"VolumePolicySelectsDocumentedVolumes",
            TestVolumePolicySelectsDocumentedVolumes},
        {"ClampFailClosedOnInvalidInputs", TestClampFailClosedOnInvalidInputs},
        {"AnchoredMountedHeadActivationAndEyeContrast",
            TestAnchoredMountedHeadActivationAndEyeContrast},
        {"StickActivationLifecycle", TestStickActivationLifecycle},
        {"StickDisableGates", TestStickDisableGates},
        {"StickActivationRefusesStaleFocus", TestStickActivationRefusesStaleFocus},
        {"StickActivatesThenIntegratesFirstInterval",
            TestStickActivatesThenIntegratesFirstInterval},
        {"StickIntegrationUnitsAndClamp", TestStickIntegrationUnitsAndClamp},
        {"StickRejectionHoldsHeading", TestStickRejectionHoldsHeading},
        {"StickDeadzoneAndReleaseHold", TestStickDeadzoneAndReleaseHold},
    };

    bool failed = false;
    for (const NamedTest& test : tests)
    {
        if (!test.check())
        {
            std::fprintf(stderr, "FAIL: %s\n", test.name);
            failed = true;
        }
    }
    if (failed)
    {
        std::fprintf(stderr, "Mounted-camera math tests failed.\n");
        return 1;
    }
    std::printf("Mounted-camera math tests passed.\n");
    return 0;
}
