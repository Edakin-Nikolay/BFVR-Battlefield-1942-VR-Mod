#include "stereo/MountedCameraMath.h"
#include "client/internal/D3D8MountedShadowEpoch.h"
#include "client/internal/D3D8MountedPhaseShadow.h"
#include "stereo/MountedStickCameraPolicy.h"
#include "stereo/MountedStickFrameGate.h"
#include "stereo/MountedStickRequestCoordinator.h"
#include "stereo/StereoMath.h"
#include "stereo/MountedPoseCandidate.h"
#include "stereo/VehicleMotionAimMath.h"
#include "stereo/MountedFrustumCandidate.h"

#include <cmath>
#include <cstdio>
#include <cstdint>
#include <limits>
#include <thread>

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
using bfvr::stereo::MountedStickFrameDecision;
using bfvr::stereo::MountedStickFrameEvidence;
using bfvr::stereo::MountedStickFrameGateState;
using bfvr::stereo::BeginMountedStickFrame;
using bfvr::stereo::CheckMountedStickFrame;
using bfvr::stereo::VetoMountedStickFrame;
using bfvr::stereo::FinalizeMountedStickFrame;
using bfvr::stereo::ClearMountedStickFrame;
using bfvr::stereo::MountedStickRequestCoordinator;
using bfvr::stereo::MountedStickRequestEvidence;
using bfvr::stereo::MountedStickRequestPhase;
using bfvr::stereo::D3D8MountedPriorMeasurement;
using bfvr::stereo::D3D8MountedCurrentRequest;
using bfvr::stereo::MountedPoseCandidate;
using bfvr::stereo::BuildD3D8MountedPoseCandidate;
using bfvr::stereo::ConfirmD3D8MountedSetterAgainstCandidate;
using bfvr::stereo::VehicleMotionAimTracker;
using bfvr::stereo::VehicleMotionAimOutput;
using bfvr::stereo::UpdateVehicleMotionAim;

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

// --- Fixed (pre-HMD) stick camera and reference-drift deterministic tests ---

// Pitch about the camera's local +X (D3D8 row-vector): positive turns +Z toward
// +Y, matching the production RotationPitchAboutCameraX basis.
Matrix4 Pitch(float radians) noexcept
{
    Matrix4 result = Identity();
    const float cosine = std::cos(radians);
    const float sine = std::sin(radians);
    result.values[1][1] = cosine;
    result.values[1][2] = -sine;
    result.values[2][1] = sine;
    result.values[2][2] = cosine;
    return result;
}

// Documented stick composition (pitch * captured * yaw) with the captured
// station-local translation preserved, derived independently of the function
// under test so an order or translation mistake is not simply echoed.
Matrix4 ExpectedStickPose(
    const Matrix4& cameraInStation,
    const Matrix4& capturedStationWorld,
    double yawRadians,
    double pitchRadians) noexcept
{
    Matrix4 capturedRot = cameraInStation;
    for (std::size_t column = 0; column < 4; ++column)
    {
        capturedRot.values[3][column] = column == 3 ? 1.0F : 0.0F;
    }
    Matrix4 orientation = Multiply(
        Multiply(Pitch(static_cast<float>(pitchRadians)), capturedRot),
        Yaw(static_cast<float>(yawRadians)));
    for (std::size_t column = 0; column < 4; ++column)
    {
        orientation.values[3][column] = cameraInStation.values[3][column];
    }
    return Multiply(orientation, capturedStationWorld);
}

// Zero stick angles reproduce the legacy anchored (gun-decoupled) pose, so a
// deactivated stick yields exactly the anchored camera.
bool TestFixedStickZeroAnglesEqualsLegacyAnchoredPose() noexcept
{
    const Matrix4 cameraInStation =
        Multiply(Translation(0.20F, 1.40F, -0.50F), Yaw(0.30F));
    const Matrix4 station = Translation(10.0F, 2.0F, -4.0F);
    const auto legacy =
        bfvr::stereo::ComposeD3D8MountedCameraFromAnchor(cameraInStation, station);
    const auto stick = bfvr::stereo::ComposeD3D8FixedMountedStickCamera(
        cameraInStation, station, 0.0, 0.0);
    return legacy.has_value() && stick.has_value() &&
        NearlyEqual(*stick, *legacy);
}

// With an identity basis, +90deg yaw turns forward (+Z) toward +X and +90deg
// pitch turns forward (+Z) toward +Y.
bool TestFixedStickIdentityBasisYawPitchAxes() noexcept
{
    const Matrix4 camera = Identity();
    const Matrix4 station = Identity();
    const auto yaw =
        bfvr::stereo::ComposeD3D8FixedMountedStickCamera(camera, station, kHalfPi, 0.0);
    const auto pitch =
        bfvr::stereo::ComposeD3D8FixedMountedStickCamera(camera, station, 0.0, kHalfPi);
    if (!yaw.has_value() || !pitch.has_value())
    {
        return false;
    }
    const Vec3 fwdYaw{yaw->values[2][0], yaw->values[2][1], yaw->values[2][2]};
    const Vec3 fwdPitch{pitch->values[2][0], pitch->values[2][1], pitch->values[2][2]};
    return NearlyEqual(fwdYaw, Vec3{1.0F, 0.0F, 0.0F}) &&
        NearlyEqual(fwdPitch, Vec3{0.0F, 1.0F, 0.0F});
}

// A nonaligned anchor plus a rotated/translated station must follow the documented
// pitch * captured * yaw order and keep the station-local translation (no orbit).
bool TestFixedStickMixedOrderPreservesTranslation() noexcept
{
    const Matrix4 cameraInStation =
        Multiply(Translation(0.30F, 0.90F, -0.40F), Yaw(0.25F));
    const Matrix4 station = YawAt(0.60F, 7.0F, 2.0F, -3.0F);
    const double yaw = 0.40, pitch = -0.30;
    const auto result = bfvr::stereo::ComposeD3D8FixedMountedStickCamera(
        cameraInStation, station, yaw, pitch);
    if (!result.has_value() ||
        !NearlyEqual(*result, ExpectedStickPose(cameraInStation, station, yaw, pitch)))
    {
        return false;
    }
    // The translation row is the captured camera offset carried by the station
    // rotation plus the station translation: not rotated by the stick yaw.
    const Matrix4 cameraTranslation = Translation(
        cameraInStation.values[3][0],
        cameraInStation.values[3][1],
        cameraInStation.values[3][2]);
    const Vec3 expected = TranslationRow(Multiply(cameraTranslation, station));
    return NearlyEqual(TranslationRow(*result), expected);
}

// Non-finite angles, a scaled (non-rigid) camera/station, and a reflected
// (negative-determinant) station all fail closed rather than yielding a pose.
bool TestFixedStickRejectsNonfiniteReflectedAndScale() noexcept
{
    const Matrix4 camera =
        Multiply(Translation(0.20F, 1.40F, -0.50F), Yaw(0.30F));
    const Matrix4 station = Translation(10.0F, 2.0F, -4.0F);
    const float nan = std::nanf("");
    if (bfvr::stereo::ComposeD3D8FixedMountedStickCamera(camera, station, nan, 0.0).has_value())
        return false;
    if (bfvr::stereo::ComposeD3D8FixedMountedStickCamera(
            camera, station, 0.0, std::numeric_limits<double>::infinity()).has_value())
        return false;
    Matrix4 scaledCam = camera; scaledCam.values[0][0] *= 2.0F;
    if (bfvr::stereo::ComposeD3D8FixedMountedStickCamera(scaledCam, station, 0.0, 0.0).has_value())
        return false;
    Matrix4 scaledStation = station; scaledStation.values[1][1] = 2.0F;
    if (bfvr::stereo::ComposeD3D8FixedMountedStickCamera(camera, scaledStation, 0.0, 0.0).has_value())
        return false;
    Matrix4 reflected = station; reflected.values[0][0] = -reflected.values[0][0];
    return !bfvr::stereo::ComposeD3D8FixedMountedStickCamera(
        camera, reflected, 0.0, 0.0).has_value();
}

// The gate compares against the original capture (never a prior frame), so each
// step within tolerance of the previous still rejects once the cumulative
// translation from capture exceeds the tolerance.
bool TestReferenceDriftCumulativeExceedsTolerance() noexcept
{
    const Matrix4 capture = Identity();
    const double tolerance = 0.10;
    const Matrix4 step1 = Translation(0.06F, 0.0F, 0.0F);
    const Matrix4 step2 = Translation(0.12F, 0.0F, 0.0F);
    return bfvr::stereo::IsD3D8MountedStationWithinReference(capture, step1, tolerance, 1.0) &&
        !bfvr::stereo::IsD3D8MountedStationWithinReference(capture, step2, tolerance, 1.0);
}

// A modest translation tolerance is met exactly at an inclusive, binary-exact
// boundary (0.0625F promoted to double equals 0.0625) and rejected just outside
// (next representable float). A tiny principal rotation is measured without acos
// edge loss (stable atan2).
bool TestReferenceDriftThresholdAndTinyAngle() noexcept
{
    const Matrix4 capture = Identity();
    if (!bfvr::stereo::IsD3D8MountedStationWithinReference(
            capture, Translation(0.0625F, 0.0F, 0.0F), 0.0625, 1.0))
        return false;
    if (bfvr::stereo::IsD3D8MountedStationWithinReference(
            capture, Translation(std::nextafter(0.0625F, 1.0F), 0.0F, 0.0F), 0.0625, 1.0))
        return false;
    // Tiny angle (1e-3 rad) is within a 0.01 rad tolerance; a slightly larger one is not.
    if (!bfvr::stereo::IsD3D8MountedStationWithinReference(
            capture, YawAt(1e-3F, 0.0F, 0.0F, 0.0F), 1.0, 0.01))
        return false;
    return !bfvr::stereo::IsD3D8MountedStationWithinReference(
        capture, YawAt(0.02F, 0.0F, 0.0F, 0.0F), 1.0, 0.01);
}

// A principal rotation near pi is measured stably (the acos failure mode), accepted
// just under its tolerance and rejected just over; reflected inputs and invalid
// tolerances fail closed.
bool TestReferenceDriftNearPiAndInvalidInputs() noexcept
{
    const Matrix4 capture = Identity();
    const double pi = 3.141592653589793;
    const Matrix4 halfTurn = YawAt(static_cast<float>(pi), 0.0F, 0.0F, 0.0F);
    if (bfvr::stereo::IsD3D8MountedStationWithinReference(capture, halfTurn, 1.0, pi - 0.01))
        return false;
    if (!bfvr::stereo::IsD3D8MountedStationWithinReference(capture, halfTurn, 1.0, pi + 0.01))
        return false;
    const double near = pi - 1e-5;
    const Matrix4 nearTurn = YawAt(static_cast<float>(near), 0.0F, 0.0F, 0.0F);
    if (!bfvr::stereo::IsD3D8MountedStationWithinReference(capture, nearTurn, 1.0, near + 1e-4))
        return false;
    if (bfvr::stereo::IsD3D8MountedStationWithinReference(capture, nearTurn, 1.0, near - 1e-4))
        return false;
    // Reflected (negative-determinant) inputs are not proper rigid.
    Matrix4 reflected = YawAt(0.30F, 0.0F, 0.0F, 0.0F);
    reflected.values[0][0] = -reflected.values[0][0];
    if (bfvr::stereo::IsD3D8MountedStationWithinReference(capture, reflected, 1.0, 1.0))
        return false;
    if (bfvr::stereo::IsD3D8MountedStationWithinReference(reflected, capture, 1.0, 1.0))
        return false;
    // Invalid tolerances (negative or non-finite) fail closed even for identical inputs.
    const float nan = std::nanf("");
    return !bfvr::stereo::IsD3D8MountedStationWithinReference(capture, capture, -0.1, 1.0) &&
        !bfvr::stereo::IsD3D8MountedStationWithinReference(capture, capture, 1.0, -0.1) &&
        !bfvr::stereo::IsD3D8MountedStationWithinReference(
            capture, capture, static_cast<double>(nan), 1.0) &&
        !bfvr::stereo::IsD3D8MountedStationWithinReference(
            capture, capture, 1.0, static_cast<double>(nan));
}

// Builds a 3x3 rotation block as a rigid Matrix4 (identity translation).
Matrix4 RotationFromRows(
    float r00, float r01, float r02,
    float r10, float r11, float r12,
    float r20, float r21, float r22) noexcept
{
    Matrix4 result = Identity();
    result.values[0][0] = r00; result.values[0][1] = r01; result.values[0][2] = r02;
    result.values[1][0] = r10; result.values[1][1] = r11; result.values[1][2] = r12;
    result.values[2][0] = r20; result.values[2][1] = r21; result.values[2][2] = r22;
    return result;
}

// Reviewer regression: a captured frame N with rows [c,s,0],[s,c,0],[0,0,1]
// (c^2+s^2=1, 2cs=0.009) conjugated with a +90deg world rotation R about
// (1,1,0)/sqrt2 yields observed = N*R. Conjugation preserves the rotation angle,
// so the relative drift is exactly 90deg. The stable atan2 path must measure it
// as 90deg (an old row-normalized code underread to ~89.741deg, falsely passing a
// 89.9deg tolerance). Expect rejection just below 90deg and acceptance just above,
// never a blanket answer.
bool TestReferenceDriftConjugatedFrameMeasuresNinetyDegrees() noexcept
{
    const double theta = 0.5 * std::asin(0.009);
    const float c = static_cast<float>(std::cos(theta));
    const float s = static_cast<float>(std::sin(theta));
    const float invSqrt2 = static_cast<float>(1.0 / std::sqrt(2.0));
    const Matrix4 captured = RotationFromRows(
        c, s, 0.0F,
        s, c, 0.0F,
        0.0F, 0.0F, 1.0F);
    const Matrix4 worldRot = RotationFromRows(
        0.5F, 0.5F, invSqrt2,
        0.5F, 0.5F, -invSqrt2,
        -invSqrt2, invSqrt2, 0.0F);
    const Matrix4 observed = Multiply(captured, worldRot);
    const double pi = 3.141592653589793;
    const double deg90 = pi / 2.0;
    const double below = (89.9 / 90.0) * deg90;
    const double above = (90.1 / 90.0) * deg90;
    // True relative angle is 90deg: reject just under, accept just over.
    if (bfvr::stereo::IsD3D8MountedStationWithinReference(captured, observed, 1.0, below))
        return false;
    return bfvr::stereo::IsD3D8MountedStationWithinReference(captured, observed, 1.0, above);
}

// --- Mounted stick frame gate deterministic tests -------------------------
// Pure, single-owner no-runtime gate for ONE XR frame request. Only the public
// functions and the decision enum are observed; no internal state is read and no
// GPU/UI publish, pose coherence, or comfort is modeled or claimed.

MountedStickFrameEvidence FrameEvidence(std::uint64_t gen, bool complete) noexcept
{
    MountedStickFrameEvidence evidence{};
    evidence.seatGeneration = gen;
    evidence.poseComplete = complete;
    return evidence;
}

// Observed first query then repeated/alternating queries and vetoes choose the
// same decision Begin selected; Native never upgrades to Experimental even when a
// veto later supplies eligible proof.
bool TestMountedStickFrameQueriesRepeatAndAlternateSameDecision() noexcept
{
    // Native: no seat-valid complete pose; stays Native across Check and Veto.
    MountedStickFrameGateState native{};
    if (BeginMountedStickFrame(native, 3, FrameEvidence(5, false)) !=
        MountedStickFrameDecision::Native)
        return false;
    for (int i = 0; i < 3; ++i)
    {
        if (CheckMountedStickFrame(native, 3) !=
            MountedStickFrameDecision::Native)
            return false;
        // A veto with now-eligible proof must NOT upgrade a Native request.
        if (VetoMountedStickFrame(native, 3, FrameEvidence(5, true)) !=
            MountedStickFrameDecision::Native)
            return false;
    }
    // Experimental: complete pose on a real seat stays Experimental while proof holds.
    MountedStickFrameGateState experimental{};
    if (BeginMountedStickFrame(experimental, 3, FrameEvidence(7, true)) !=
        MountedStickFrameDecision::Experimental)
        return false;
    for (int i = 0; i < 3; ++i)
    {
        if (CheckMountedStickFrame(experimental, 3) !=
            MountedStickFrameDecision::Experimental)
            return false;
        if (VetoMountedStickFrame(experimental, 3, FrameEvidence(7, true)) !=
            MountedStickFrameDecision::Experimental)
            return false;
    }
    return true;
}

// Loss of same-seat validity (seat generation 0) after the first experimental
// cull latches Discard; the latch persists even when the proof recovers, and
// Check and Finalize observe the latched Discard (a non-publish decision).
bool TestMountedStickFrameExperimentalSeatLossLatchesDiscard() noexcept
{
    MountedStickFrameGateState s{};
    if (BeginMountedStickFrame(s, 4, FrameEvidence(7, true)) !=
        MountedStickFrameDecision::Experimental)
        return false;
    // Seat lost: veto latches Discard.
    if (VetoMountedStickFrame(s, 4, FrameEvidence(0, true)) !=
        MountedStickFrameDecision::Discard)
        return false;
    // Proof recovers (same seat, complete) but the latch holds.
    if (VetoMountedStickFrame(s, 4, FrameEvidence(7, true)) !=
        MountedStickFrameDecision::Discard)
        return false;
    if (CheckMountedStickFrame(s, 4) != MountedStickFrameDecision::Discard)
        return false;
    // Finalize returns the latched Discard and one-shots the request.
    if (FinalizeMountedStickFrame(s, 4, FrameEvidence(7, true)) !=
        MountedStickFrameDecision::Discard)
        return false;
    return CheckMountedStickFrame(s, 4) == MountedStickFrameDecision::Inactive;
}

// Strict final fresh proof: even with no prior explicit veto, Finalize re-checks
// proof and discards an experimental request for any lost-proof variant.
bool TestMountedStickFrameFinalRejectsLostProofWithoutPriorVeto() noexcept
{
    // Seat-zeroed is already latched by the veto path; the distinct missing rechecks
    // are a replaced (different nonzero) seat and same-seat-incomplete.
    const MountedStickFrameEvidence lost[] = {
        FrameEvidence(0, true),   // seat zeroed
        FrameEvidence(11, true),  // seat replaced (different nonzero)
        FrameEvidence(7, false),  // same seat, pose incomplete
    };
    for (const auto& proof : lost)
    {
        MountedStickFrameGateState s{};
        if (BeginMountedStickFrame(s, 9, FrameEvidence(7, true)) !=
            MountedStickFrameDecision::Experimental)
            return false;
        if (FinalizeMountedStickFrame(s, 9, proof) !=
            MountedStickFrameDecision::Discard)
            return false;
    }
    // Inactive state authorizes nothing: Check and Finalize return Inactive.
    MountedStickFrameGateState idle{};
    if (CheckMountedStickFrame(idle, 1) != MountedStickFrameDecision::Inactive)
        return false;
    if (FinalizeMountedStickFrame(idle, 1, FrameEvidence(7, true)) !=
        MountedStickFrameDecision::Inactive)
        return false;
    return true;
}

// Mismatched sequence (stale/duplicate check/veto/finalize) never authorizes:
// only a matching Finalize of an active Native/Experimental returns a publish
// decision; mismatched or inactive calls return Inactive, and finalize is one-shot.
bool TestMountedStickFrameMismatchedSequenceDoesNotAuthorize() noexcept
{
    MountedStickFrameGateState s{};
    if (BeginMountedStickFrame(s, 5, FrameEvidence(0, false)) !=
        MountedStickFrameDecision::Native)
        return false;
    // Mismatched (wrong/older/newer) sequences never authorize publication.
    if (CheckMountedStickFrame(s, 6) != MountedStickFrameDecision::Inactive)
        return false;
    if (VetoMountedStickFrame(s, 4, FrameEvidence(0, false)) !=
        MountedStickFrameDecision::Inactive)
        return false;
    if (FinalizeMountedStickFrame(s, 6, FrameEvidence(0, false)) !=
        MountedStickFrameDecision::Inactive)
        return false;
    // Matching finalize authorizes publication exactly once.
    if (FinalizeMountedStickFrame(s, 5, FrameEvidence(0, false)) !=
        MountedStickFrameDecision::Native)
        return false;
    // One-shot: after finalize the active request is gone.
    return CheckMountedStickFrame(s, 5) == MountedStickFrameDecision::Inactive &&
        FinalizeMountedStickFrame(s, 5, FrameEvidence(0, false)) ==
            MountedStickFrameDecision::Inactive;
}

// Higher sequence reopens after an explicit Clear; the preserved high water prevents
// reopening with the same or older sequence; a clean newer request with fresh
// independent evidence works; an early Begin while still active is rejected and
// does not mutate the live request.
bool TestMountedStickFrameHigherSequenceReopensAndNoReopen() noexcept
{
    MountedStickFrameGateState s{};
    if (BeginMountedStickFrame(s, 2, FrameEvidence(0, false)) !=
        MountedStickFrameDecision::Native)
        return false;
    // Exercise Clear explicitly on the active request (does not reset high water).
    ClearMountedStickFrame(s);
    if (CheckMountedStickFrame(s, 2) != MountedStickFrameDecision::Inactive)
        return false;
    // High water preserved: same or prior sequence cannot reopen.
    if (BeginMountedStickFrame(s, 2, FrameEvidence(0, false)) !=
        MountedStickFrameDecision::Inactive)
        return false;
    if (BeginMountedStickFrame(s, 1, FrameEvidence(0, false)) !=
        MountedStickFrameDecision::Inactive)
        return false;
    // Higher sequence starts a clean, independent experimental request.
    if (BeginMountedStickFrame(s, 4, FrameEvidence(9, true)) !=
        MountedStickFrameDecision::Experimental)
        return false;
    // Early Begin while still active is rejected and does not mutate the live one.
    if (BeginMountedStickFrame(s, 7, FrameEvidence(0, false)) !=
        MountedStickFrameDecision::Inactive)
        return false;
    // Stale veto/finalize on the wrong (prior) sequence do not mutate it.
    if (VetoMountedStickFrame(s, 2, FrameEvidence(0, false)) !=
        MountedStickFrameDecision::Inactive)
        return false;
    if (FinalizeMountedStickFrame(s, 2, FrameEvidence(0, false)) !=
        MountedStickFrameDecision::Inactive)
        return false;
    if (CheckMountedStickFrame(s, 4) !=
        MountedStickFrameDecision::Experimental)
        return false;
    // Fresh finalize on the matching sequence authorizes once, then the request is gone.
    if (FinalizeMountedStickFrame(s, 4, FrameEvidence(9, true)) !=
        MountedStickFrameDecision::Experimental)
        return false;
    return CheckMountedStickFrame(s, 4) == MountedStickFrameDecision::Inactive &&
        FinalizeMountedStickFrame(s, 4, FrameEvidence(9, true)) ==
            MountedStickFrameDecision::Inactive;
}

bool TestMountedShadowEpochResetFence() noexcept
{
    bfvr::D3D8MountedShadowEpoch fence;
    const auto first = fence.OpenEpoch();
    if (first != 1 || !fence.IsOpen(first) || fence.IsOpen(0))
        return false;
    fence.BeginReset();
    if (fence.OpenEpoch() != 0 || fence.IsOpen(first))
        return false;
    fence.BeginReset();
    fence.EndReset();
    if (fence.OpenEpoch() != 0)
        return false;
    fence.EndReset();
    const auto reopened = fence.OpenEpoch();
    if (reopened <= first || !fence.IsOpen(reopened) || fence.IsOpen(first))
        return false;

    // Deterministic foreign Begin/End interleaving: an owner snapshot cannot
    // commit after invalidation, and overlapping reset count keeps it closed.
    std::uint64_t ownerEpoch = reopened;
    std::thread foreign([&] { fence.BeginReset(); });
    foreign.join();
    if (fence.IsOpen(ownerEpoch))
        return false;
    fence.BeginReset();
    fence.EndReset();
    if (fence.OpenEpoch() != 0)
        return false;
    fence.EndReset();
    if (fence.OpenEpoch() == 0)
        return false;

    fence.BeginReset();
    fence.Retire();
    fence.EndReset();
    return fence.OpenEpoch() == 0 && !fence.IsOpen(ownerEpoch);
}

bool TestMountedPhaseShadow() noexcept
{
    using Shadow = bfvr::D3D8MountedPhaseShadow;
    constexpr Shadow::ThreadId owner = 11;
    constexpr Shadow::ThreadId foreign = 12;
    Shadow shadow;
    Shadow::Summary summary = {};

    // Default-off and unregistered paths ignore every call.
    shadow.Open(1, 10, owner);
    shadow.NoteCull(1, 10, true, owner);
    shadow.NoteSetter(1, 10, true, owner);
    if (shadow.Armed() || shadow.TakeSummary(1, 10, owner, summary))
        return false;

    shadow.Arm(true, owner);
    if (!shadow.Armed())
        return false;

    // Unknown epoch and foreign opens/observations never commit.
    shadow.Open(0, 10, owner);
    shadow.Open(1, 10, foreign);
    shadow.NoteCull(1, 10, true, foreign);
    shadow.NoteSetter(1, 10, true, foreign);
    if (shadow.TakeSummary(1, 10, owner, summary) ||
        shadow.TakeSummary(1, 10, foreign, summary))
        return false;

    // Owner request: expected cull-then-setter order, duplicates drop.
    shadow.Open(1, 10, owner);
    shadow.NoteCull(1, 10, true, owner);
    shadow.NoteCull(1, 10, true, owner);
    shadow.NoteSetter(1, 10, true, owner);
    shadow.NoteSetter(1, 10, true, owner);
    if (!shadow.TakeSummary(1, 10, owner, summary))
        return false;
    const std::uint16_t expectedOrder = static_cast<std::uint16_t>(
        Shadow::kCullSeen | Shadow::kCullValid |
        Shadow::kSetterSeen | Shadow::kSetterValid | Shadow::kOccupiedSeen);
    if (summary.ordinal != 1 ||
        summary.cullOrdinal != 1 ||
        summary.setterOrdinal != 2 ||
        summary.flags != expectedOrder ||
        shadow.TakeSummary(1, 10, owner, summary))
        return false;

    // Dedicated first-invalid/later-valid cases: the first observation keeps its
    // order/validity; any later occupied setter supplies relevance only.
    shadow.Open(1, 11, owner);
    shadow.NoteSetter(1, 11, false, owner);
    shadow.NoteSetter(1, 11, true, owner);
    if (!shadow.TakeSummary(1, 11, owner, summary))
        return false;
    const std::uint16_t invalidFirstSetter = static_cast<std::uint16_t>(
        Shadow::kSetterSeen | Shadow::kOccupiedSeen |
        Shadow::kSetterBeforeCull | Shadow::kCullMissing);
    if (summary.ordinal != 2 ||
        summary.cullOrdinal != 0 ||
        summary.setterOrdinal != 3 ||
        summary.flags != invalidFirstSetter)
        return false;

    shadow.Open(1, 12, owner);
    shadow.NoteCull(1, 12, false, owner);
    shadow.NoteCull(1, 12, true, owner);
    shadow.NoteSetter(1, 12, true, owner);
    if (!shadow.TakeSummary(1, 12, owner, summary))
        return false;
    const std::uint16_t invalidFirstCull = static_cast<std::uint16_t>(
        Shadow::kCullSeen | Shadow::kSetterSeen |
        Shadow::kSetterValid | Shadow::kOccupiedSeen);
    if (summary.ordinal != 3 ||
        summary.cullOrdinal != 4 ||
        summary.setterOrdinal != 5 ||
        summary.flags != invalidFirstCull)
        return false;

    // Setter-first order remains explicit.
    shadow.Open(1, 13, owner);
    shadow.NoteSetter(1, 13, true, owner);
    shadow.NoteCull(1, 13, true, owner);
    if (!shadow.TakeSummary(1, 13, owner, summary))
        return false;
    const std::uint16_t setterFirst = static_cast<std::uint16_t>(
        Shadow::kCullSeen | Shadow::kCullValid |
        Shadow::kSetterSeen | Shadow::kSetterValid |
        Shadow::kOccupiedSeen | Shadow::kSetterBeforeCull);
    if (summary.ordinal != 4 || summary.flags != setterFirst)
        return false;

    // Summary is bound to the exact presentation request sequence.
    shadow.Open(1, 14, owner);
    shadow.NoteCull(1, 14, true, owner);
    shadow.NoteSetter(1, 14, true, owner);
    if (shadow.TakeSummary(1, 13, owner, summary) ||
        shadow.TakeSummary(1, 15, owner, summary) ||
        !shadow.TakeSummary(1, 14, owner, summary) ||
        summary.ordinal != 5)
        return false;

    // Duplicate/stale opens in the same epoch are rejected.
    shadow.Open(1, 15, owner);
    shadow.NoteSetter(1, 15, true, owner);
    shadow.Open(1, 15, owner);
    shadow.Open(1, 14, owner);
    shadow.NoteCull(1, 15, true, owner);
    if (!shadow.TakeSummary(1, 15, owner, summary))
        return false;
    if (summary.ordinal != 6 ||
        summary.cullOrdinal != 11 ||
        summary.setterOrdinal != 10 ||
        summary.flags != setterFirst)
        return false;

    // A new epoch may reuse the same request sequence.
    shadow.Open(2, 15, owner);
    shadow.NoteSetter(2, 15, true, owner);
    if (!shadow.TakeSummary(2, 15, owner, summary) ||
        summary.ordinal != 7)
        return false;

    // Reset invalidation/overlap vetoes old observations but not the frame.
    shadow.Open(2, 16, owner);
    shadow.NoteCull(2, 16, true, owner);
    shadow.NoteSetter(2, 16, true, owner);
    if (shadow.TakeSummary(3, 16, owner, summary) ||
        shadow.TakeSummary(0, 16, owner, summary))
        return false;
    shadow.Open(3, 17, owner);
    shadow.NoteSetter(3, 17, true, owner);
    if (!shadow.TakeSummary(3, 17, owner, summary) ||
        summary.ordinal != 8)
        return false;

    // A newer open cancels an undrained request; its late setter is stale.
    shadow.Open(3, 18, owner);
    shadow.NoteSetter(3, 18, true, owner);
    shadow.Open(3, 19, owner);
    shadow.NoteSetter(3, 18, true, owner);
    if (shadow.TakeSummary(3, 18, owner, summary) ||
        shadow.TakeSummary(3, 19, owner, summary))
        return false;

    // Bounded drain: exactly 32 summaries per process.
    for (std::uint32_t ordinal = 9; ordinal <= Shadow::kMaxSummaries; ++ordinal)
    {
        const long request = 100 + static_cast<long>(ordinal);
        shadow.Open(3, request, owner);
        shadow.NoteSetter(3, request, true, owner);
        if (!shadow.TakeSummary(3, request, owner, summary) ||
            summary.ordinal != ordinal)
            return false;
    }
    shadow.Open(3, 200, owner);
    shadow.NoteSetter(3, 200, true, owner);
    if (shadow.TakeSummary(3, 200, owner, summary))
        return false;

    // Retire is terminal for one process.
    shadow.Retire();
    shadow.Arm(true, owner);
    shadow.Open(4, 18, owner);
    shadow.NoteCull(4, 18, true, owner);
    shadow.NoteSetter(4, 18, true, owner);
    return !shadow.Armed() &&
        !shadow.TakeSummary(4, 18, owner, summary);
}

MountedStickRequestEvidence RequestEvidence(
    std::uint64_t seat, bool complete, const Matrix4& pose = Identity()) noexcept
{
    MountedStickRequestEvidence e{};
    e.proof = FrameEvidence(seat, complete);
    e.snapshotComplete = complete;
    e.cameraWorld = pose;
    return e;
}

bool TestMountedRequestNativeAndExperimentalPhases() noexcept
{
    MountedStickRequestCoordinator c;
    auto native = RequestEvidence(4, false);
    if (c.Check(10) != MountedStickFrameDecision::Inactive ||
        c.Finalize(10, native) != MountedStickFrameDecision::Inactive ||
        c.Begin(1, native) != MountedStickFrameDecision::Native ||
        c.Finalize(1, native) != MountedStickFrameDecision::Native ||
        c.Finalize(1, native) != MountedStickFrameDecision::Discard)
        return false;

    const auto pose = Translation(1.0F, 2.0F, 3.0F);
    auto experimental = RequestEvidence(9, true, pose);
    if (c.Begin(2, experimental) != MountedStickFrameDecision::Experimental)
        return false;
    Matrix4 captured{};
    if (!c.Snapshot(2, captured) || !NearlyEqual(captured, pose) ||
        c.Snapshot(1, captured))
        return false;
    const auto token = c.CapturedFaultToken(2);
    if (token == 0 ||
        c.Acknowledge(2, MountedStickRequestPhase::Cull, experimental) !=
            MountedStickFrameDecision::Experimental ||
        c.Acknowledge(2, MountedStickRequestPhase::Setter, experimental) !=
            MountedStickFrameDecision::Experimental ||
        c.Finalize(2, experimental) != MountedStickFrameDecision::Experimental ||
        c.Abort(token))
        return false;
    return true;
}

bool TestMountedRequestRejectsBadPhasePoseAndMissingEvidence() noexcept
{
    MountedStickRequestCoordinator c;
    auto e = RequestEvidence(3, true);
    if (c.Begin(1, e) != MountedStickFrameDecision::Experimental) return false;
    auto changed = e;
    changed.cameraWorld = Translation(1.0F, 0.0F, 0.0F);
    if (c.Acknowledge(1, MountedStickRequestPhase::Cull, e) !=
            MountedStickFrameDecision::Experimental ||
        c.Acknowledge(1, MountedStickRequestPhase::Setter, changed) !=
            MountedStickFrameDecision::Discard ||
        c.Finalize(1, e) != MountedStickFrameDecision::Discard)
        return false;

    if (c.Begin(2, RequestEvidence(0, true)) != MountedStickFrameDecision::Native ||
        c.Finalize(2, RequestEvidence(0, true)) != MountedStickFrameDecision::Native)
        return false; // observer-only evidence stays Native; phases are irrelevant
    auto invalid = e;
    invalid.snapshotComplete = false;
    if (c.Begin(3, invalid) != MountedStickFrameDecision::Native ||
        c.Finalize(3, invalid) != MountedStickFrameDecision::Native)
        return false; // missing snapshot cannot enter Experimental
    invalid = e;
    invalid.cameraWorld.values[0][0] = std::numeric_limits<float>::quiet_NaN();
    if (c.Begin(4, invalid) != MountedStickFrameDecision::Native ||
        c.Finalize(4, invalid) != MountedStickFrameDecision::Native ||
        c.Begin(5, e) != MountedStickFrameDecision::Experimental)
        return false;
    if (c.Acknowledge(5, MountedStickRequestPhase::Setter, e) !=
            MountedStickFrameDecision::Discard ||
        c.Finalize(5, e) != MountedStickFrameDecision::Discard ||
        c.Begin(6, e) != MountedStickFrameDecision::Experimental ||
        c.Finalize(6, e) != MountedStickFrameDecision::Discard)
        return false;
    if (c.Begin(7, e) != MountedStickFrameDecision::Experimental)
        return false;
    return c.Acknowledge(7, static_cast<MountedStickRequestPhase>(9), e) ==
            MountedStickFrameDecision::Discard &&
        c.Finalize(7, e) == MountedStickFrameDecision::Discard;
}

bool TestMountedRequestLateLossDuplicateAndStaleIsolation() noexcept
{
    MountedStickRequestCoordinator c;
    auto e = RequestEvidence(7, true);
    if (c.Begin(5, e) != MountedStickFrameDecision::Experimental) return false;
    const auto oldToken = c.CapturedFaultToken(5);
    if (c.Acknowledge(5, MountedStickRequestPhase::Cull, e) !=
            MountedStickFrameDecision::Experimental ||
        c.Acknowledge(5, MountedStickRequestPhase::Setter, e) !=
            MountedStickFrameDecision::Experimental ||
        c.Acknowledge(5, MountedStickRequestPhase::Setter, RequestEvidence(8, true)) !=
            MountedStickFrameDecision::Discard ||
        c.Finalize(5, e) != MountedStickFrameDecision::Discard ||
        c.Finalize(5, e) != MountedStickFrameDecision::Discard ||
        c.Begin(5, e) != MountedStickFrameDecision::Inactive ||
        c.Begin(4, e) != MountedStickFrameDecision::Inactive ||
        c.Begin(6, e) != MountedStickFrameDecision::Experimental)
        return false;
    const auto freshToken = c.CapturedFaultToken(6);
    return freshToken != 0 && freshToken != oldToken && !c.Abort(oldToken) &&
        c.Acknowledge(6, MountedStickRequestPhase::Cull, e) ==
            MountedStickFrameDecision::Experimental &&
        c.Acknowledge(6, MountedStickRequestPhase::Setter, e) ==
            MountedStickFrameDecision::Experimental &&
        c.Finalize(6, e) == MountedStickFrameDecision::Experimental;
}

bool TestMountedRequestMismatchPreservesLiveRequest() noexcept
{
    MountedStickRequestCoordinator c;
    const auto e = RequestEvidence(6, true);
    if (c.Begin(10, e) != MountedStickFrameDecision::Experimental ||
        c.Finalize(11, e) != MountedStickFrameDecision::Discard ||
        c.Check(10) != MountedStickFrameDecision::Experimental ||
        c.Acknowledge(10, MountedStickRequestPhase::Cull, e) !=
            MountedStickFrameDecision::Experimental ||
        c.Acknowledge(10, MountedStickRequestPhase::Setter, e) !=
            MountedStickFrameDecision::Experimental ||
        c.Finalize(10, e) != MountedStickFrameDecision::Experimental ||
        c.Finalize(10, e) != MountedStickFrameDecision::Discard ||
        c.Finalize(9, e) != MountedStickFrameDecision::Discard ||
        c.Finalize(0, e) != MountedStickFrameDecision::Discard)
        return false;
    MountedStickRequestCoordinator zero;
    return zero.Finalize(0, e) == MountedStickFrameDecision::Inactive &&
        zero.Begin(1, e) == MountedStickFrameDecision::Experimental &&
        zero.Finalize(0, e) == MountedStickFrameDecision::Discard;
}

bool TestMountedRequestCancelNativeAndDormant() noexcept
{
    MountedStickRequestCoordinator c;
    const auto native = RequestEvidence(0, false);
    if (c.Cancel() ||
        c.Begin(1, native) != MountedStickFrameDecision::Native ||
        c.Cancel() ||
        c.Begin(2, native) != MountedStickFrameDecision::Native ||
        c.Finalize(2, native) != MountedStickFrameDecision::Native ||
        c.Cancel())
        return false;
    const auto experimental = RequestEvidence(4, true);
    return c.Begin(3, experimental) == MountedStickFrameDecision::Experimental &&
        c.Cancel() &&
        c.Begin(4, native) == MountedStickFrameDecision::Native;
}

bool TestMountedRequestRejectsReflectionAsNative() noexcept
{
    MountedStickRequestCoordinator c;
    auto reflected = RequestEvidence(8, true);
    reflected.cameraWorld.values[0][0] = -1.0F;
    return c.Begin(1, reflected) == MountedStickFrameDecision::Native &&
        c.Finalize(1, reflected) == MountedStickFrameDecision::Native;
}

bool TestMountedRequestFaultAndCloseOrderingsAndResets() noexcept
{
    MountedStickRequestCoordinator c;
    auto e = RequestEvidence(2, true);
    if (c.Begin(1, e) != MountedStickFrameDecision::Experimental) return false;
    auto token = c.CapturedFaultToken(1);
    static_cast<void>(c.Acknowledge(1, MountedStickRequestPhase::Cull, e));
    static_cast<void>(c.Acknowledge(1, MountedStickRequestPhase::Setter, e));
    if (!c.Abort(token) || c.Finalize(1, e) != MountedStickFrameDecision::Discard)
        return false;
    if (c.Begin(2, e) != MountedStickFrameDecision::Experimental) return false;
    token = c.CapturedFaultToken(2);
    static_cast<void>(c.Acknowledge(2, MountedStickRequestPhase::Cull, e));
    static_cast<void>(c.Acknowledge(2, MountedStickRequestPhase::Setter, e));
    if (c.Finalize(2, e) != MountedStickFrameDecision::Experimental || c.Abort(token))
        return false;
    if (c.Begin(3, e) != MountedStickFrameDecision::Experimental) return false;
    token = c.CapturedFaultToken(3);
    if (!c.Cancel()) return false;
    if (c.Abort(token) || c.Begin(3, e) != MountedStickFrameDecision::Inactive ||
        c.Begin(4, e) != MountedStickFrameDecision::Experimental)
        return false;
    token = c.CapturedFaultToken(4);
    c.ResetEpoch();
    if (c.Abort(token) || c.Begin(1, e) != MountedStickFrameDecision::Experimental)
        return false;
    const auto afterEpoch = c.CapturedFaultToken(1);
    return afterEpoch != token && !c.Abort(token);
}

// --- Mounted pose candidate (test-only) -----------------------------------
// Numerical-consistency harness only: from the pre-HMD native camera/station
// input it builds a post-HMD pose candidate and confirms later setters. It never
// authorizes publishing and cannot rule out ABA (a reused observed tag over a
// different underlying station is indistinguishable). See stereo/MountedPoseCandidate.h.

bfvr::stereo::Quaternion QuatYaw(float radians) noexcept
{
    const float h = 0.5F * radians;
    return {0.0F, std::sin(h), 0.0F, std::cos(h)};
}

D3D8MountedPriorMeasurement MakePrior(
    std::uint64_t seq, std::uint64_t epoch, std::uint64_t tag,
    const Matrix4& camera, const Matrix4& station) noexcept
{
    D3D8MountedPriorMeasurement p{};
    p.sequence = seq; p.epoch = epoch; p.observedSeatTag = tag;
    p.sourceCameraWorld = camera; p.stationWorld = station;
    return p;
}

D3D8MountedCurrentRequest MakeCurrent(
    std::uint64_t seq, std::uint64_t epoch, std::uint64_t tag,
    const bfvr::stereo::Pose& ref, const bfvr::stereo::Pose& cur,
    double yaw, double pitch) noexcept
{
    D3D8MountedCurrentRequest c{};
    c.sequence = seq; c.epoch = epoch; c.observedSeatTag = tag;
    c.referenceHead = ref; c.currentHead = cur;
    c.headTracked = true; c.stickValid = true;
    c.stickYawRadians = yaw; c.stickPitchRadians = pitch;
    c.worldUnitsPerMeter = 1.0F;
    return c;
}

// OpenXR +pi/2 head is a -pi/2 D3D8 camera pose; the +X head offset turns to
// -Z with the +pi/2 stick, so the combined candidate is the literal
// Translation(7,2,2). A missing head or a twice-applied head yields a different
// result and is rejected by the exact equality below.
bool TestMountedPoseCandidateKnownBasisHeadOnceAndStickNotOrbit() noexcept
{
    const Matrix4 station = Translation(7.0F, 2.0F, 3.0F);     // translated identity
    const Matrix4 priorCamera = Translation(7.0F, 2.0F, 3.0F); // native == station -> anchor Identity
    const auto prior = MakePrior(1, 5, 9, priorCamera, station);

    const bfvr::stereo::Pose ref{{0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F, 1.0F}}; // identity reference
    const bfvr::stereo::Pose cur{{1.0F, 0.0F, 0.0F}, QuatYaw(kHalfPi)};          // +pi/2 yaw, +1 along X
    const auto candidate = BuildD3D8MountedPoseCandidate(
        prior, MakeCurrent(2, 5, 9, ref, cur, kHalfPi, 0.0));
    if (!candidate.has_value()) return false;
    if (candidate->epoch != 5 || candidate->currentSequence != 2 ||
        candidate->observedSeatTag != 9) return false;
    if (!NearlyEqual(candidate->capturedStationWorld, station)) return false;

    // Combined candidate equals the literal closed form; the neutral head below
    // asserts unchanged stick translation / no orbit.
    const Matrix4 expectedStickOnly = YawAt(kHalfPi, 7.0F, 2.0F, 3.0F);
    const Matrix4 expectedCombined = Translation(7.0F, 2.0F, 2.0F);
    if (!NearlyEqual(candidate->pose, expectedCombined)) return false;

    // Neutral head (current == reference) must reproduce the stick-only pose exactly.
    const auto neutral = BuildD3D8MountedPoseCandidate(
        prior, MakeCurrent(2, 5, 9, ref, ref, kHalfPi, 0.0));
    if (!neutral.has_value() || !NearlyEqual(neutral->pose, expectedStickOnly))
        return false;

    return true;
}

// Host must attest a valid tracked head and a valid stick; missing either (or
// both) yields no candidate, while valid proof builds.
bool TestMountedPoseCandidateRejectsUntrackedAndMissingProof() noexcept
{
    const Matrix4 station = YawAt(0.30F, 7.0F, 1.0F, 3.0F);
    const Matrix4 cameraInStation = Multiply(Translation(0.0F, 1.4F, -0.5F), Yaw(0.35F));
    const Matrix4 priorCamera = Multiply(cameraInStation, station);
    const auto prior = MakePrior(1, 5, 9, priorCamera, station);
    const bfvr::stereo::Pose ref{{0.0F, 1.6F, 0.0F}, {0.0F, 0.0F, 0.0F, 1.0F}};
    const bfvr::stereo::Pose cur{{0.3F, 1.6F, 0.2F}, QuatYaw(0.4F)};

    auto noHead = MakeCurrent(2, 5, 9, ref, cur, 0.25, 0.10);
    noHead.headTracked = false;
    if (BuildD3D8MountedPoseCandidate(prior, noHead).has_value())
        return false;

    auto noStick = MakeCurrent(2, 5, 9, ref, cur, 0.25, 0.10);
    noStick.stickValid = false;
    if (BuildD3D8MountedPoseCandidate(prior, noStick).has_value())
        return false;

    auto none = MakeCurrent(2, 5, 9, ref, cur, 0.25, 0.10);
    none.headTracked = false; none.stickValid = false;
    if (BuildD3D8MountedPoseCandidate(prior, none).has_value())
        return false;

    return BuildD3D8MountedPoseCandidate(
        prior, MakeCurrent(2, 5, 9, ref, cur, 0.25, 0.10)).has_value();
}

// Strict ordering and identity gates: positive prior seq strictly before positive
// current; same nonzero epoch; same nonzero observed seat tag. Equal/stale/zero
// variants all reject.
bool TestMountedPoseCandidateRejectsStaleEqualSeqEpochTag() noexcept
{
    const Matrix4 station = YawAt(0.30F, 7.0F, 1.0F, 3.0F);
    const Matrix4 cameraInStation = Multiply(Translation(0.0F, 1.4F, -0.5F), Yaw(0.35F));
    const Matrix4 priorCamera = Multiply(cameraInStation, station);
    const bfvr::stereo::Pose ref{{0.0F, 1.6F, 0.0F}, {0.0F, 0.0F, 0.0F, 1.0F}};
    const bfvr::stereo::Pose cur{{0.3F, 1.6F, 0.2F}, QuatYaw(0.4F)};
    const auto good = MakePrior(1, 5, 9, priorCamera, station);

    if (BuildD3D8MountedPoseCandidate(
            good, MakeCurrent(1, 5, 9, ref, cur, 0.0, 0.0)).has_value())
        return false; // equal sequences
    if (BuildD3D8MountedPoseCandidate(
            good, MakeCurrent(0, 5, 9, ref, cur, 0.0, 0.0)).has_value())
        return false; // prior after current (stale ordering)
    if (BuildD3D8MountedPoseCandidate(
            MakePrior(0, 5, 9, priorCamera, station),
            MakeCurrent(2, 5, 9, ref, cur, 0.0, 0.0)).has_value())
        return false; // zero prior sequence
    if (BuildD3D8MountedPoseCandidate(
            good, MakeCurrent(2, 6, 9, ref, cur, 0.0, 0.0)).has_value())
        return false; // epoch mismatch
    if (BuildD3D8MountedPoseCandidate(
            MakePrior(1, 0, 9, priorCamera, station),
            MakeCurrent(2, 0, 9, ref, cur, 0.0, 0.0)).has_value())
        return false; // zero epoch
    if (BuildD3D8MountedPoseCandidate(
            good, MakeCurrent(2, 5, 8, ref, cur, 0.0, 0.0)).has_value())
        return false; // observed tag mismatch
    if (BuildD3D8MountedPoseCandidate(
            MakePrior(1, 5, 0, priorCamera, station),
            MakeCurrent(2, 5, 0, ref, cur, 0.0, 0.0)).has_value())
        return false; // zero observed tag
    return BuildD3D8MountedPoseCandidate(
        good, MakeCurrent(2, 5, 9, ref, cur, 0.0, 0.0)).has_value();
}

// Non-rigid/reflected/non-finite inputs fail closed. A reflected prior station
// breaks the proper-rigid stick composition; a non-finite stick heading (even if
// the host wrongly marked it valid) is rejected by the finite contract guard.
bool TestMountedPoseCandidateRejectsNonfiniteNonrigidReflected() noexcept
{
    const Matrix4 station = YawAt(0.30F, 7.0F, 1.0F, 3.0F);
    const Matrix4 cameraInStation = Multiply(Translation(0.0F, 1.4F, -0.5F), Yaw(0.35F));
    const Matrix4 priorCamera = Multiply(cameraInStation, station);
    const bfvr::stereo::Pose ref{{0.0F, 1.6F, 0.0F}, {0.0F, 0.0F, 0.0F, 1.0F}};
    const bfvr::stereo::Pose cur{{0.3F, 1.6F, 0.2F}, QuatYaw(0.4F)};

    Matrix4 badCam = priorCamera; badCam.values[0][0] = 0.0F;
    if (BuildD3D8MountedPoseCandidate(
            MakePrior(1, 5, 9, badCam, station),
            MakeCurrent(2, 5, 9, ref, cur, 0.0, 0.0)).has_value())
        return false;

    Matrix4 reflected = station; reflected.values[0][0] = -reflected.values[0][0];
    if (BuildD3D8MountedPoseCandidate(
            MakePrior(1, 5, 9, priorCamera, reflected),
            MakeCurrent(2, 5, 9, ref, cur, 0.0, 0.0)).has_value())
        return false;

    auto nanStick = MakeCurrent(2, 5, 9, ref, cur,
        std::numeric_limits<double>::quiet_NaN(), 0.0);
    if (BuildD3D8MountedPoseCandidate(
            MakePrior(1, 5, 9, priorCamera, station), nanStick).has_value())
        return false;

    return BuildD3D8MountedPoseCandidate(
        MakePrior(1, 5, 9, priorCamera, station),
        MakeCurrent(2, 5, 9, ref, cur, 0.0, 0.0)).has_value();
}

// Confirmation is identity-bound: only the exact epoch/current-seq/observed-tag
// of the candidate is accepted. An expired setter (newer sequence, different epoch
// or tag) is rejected even with a matching station.
bool TestMountedPoseCandidateConfirmRejectsExpiredSetter() noexcept
{
    const Matrix4 station = YawAt(0.30F, 7.0F, 1.0F, 3.0F);
    const Matrix4 cameraInStation = Multiply(Translation(0.0F, 1.4F, -0.5F), Yaw(0.35F));
    const Matrix4 priorCamera = Multiply(cameraInStation, station);
    const bfvr::stereo::Pose ref{{0.0F, 1.6F, 0.0F}, {0.0F, 0.0F, 0.0F, 1.0F}};
    const bfvr::stereo::Pose cur{{0.3F, 1.6F, 0.2F}, QuatYaw(0.4F)};
    const auto candidate = BuildD3D8MountedPoseCandidate(
        MakePrior(1, 5, 9, priorCamera, station),
        MakeCurrent(2, 5, 9, ref, cur, 0.0, 0.0));
    if (!candidate.has_value()) return false;

    if (!ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 2, 9, station, 1.0, 1.0))
        return false;
    if (ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 3, 9, station, 1.0, 1.0))
        return false; // newer sequence (expired request)
    if (ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 6, 2, 9, station, 1.0, 1.0))
        return false; // different epoch
    if (ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 2, 8, station, 1.0, 1.0))
        return false; // different observed tag
    return true;
}

// Confirmation tolerances are caller input; invalid (negative/non-finite)
// tolerances reject even an exact station match.
bool TestMountedPoseCandidateConfirmToleranceHandling() noexcept
{
    const Matrix4 station = YawAt(0.30F, 7.0F, 1.0F, 3.0F);
    const Matrix4 cameraInStation = Multiply(Translation(0.0F, 1.4F, -0.5F), Yaw(0.35F));
    const Matrix4 priorCamera = Multiply(cameraInStation, station);
    const bfvr::stereo::Pose ref{{0.0F, 1.6F, 0.0F}, {0.0F, 0.0F, 0.0F, 1.0F}};
    const bfvr::stereo::Pose cur{{0.3F, 1.6F, 0.2F}, QuatYaw(0.4F)};
    const auto candidate = BuildD3D8MountedPoseCandidate(
        MakePrior(1, 5, 9, priorCamera, station),
        MakeCurrent(2, 5, 9, ref, cur, 0.0, 0.0));
    if (!candidate.has_value()) return false;

    if (!ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 2, 9, station, 0.01, 0.01))
        return false;
    if (ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 2, 9, station, -0.1, 1.0))
        return false; // negative translation tolerance invalid
    if (ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 2, 9, station, 1.0,
            std::numeric_limits<double>::quiet_NaN()))
        return false; // non-finite rotation tolerance invalid
    return true;
}

// Original-reference motion drift: a station within tolerance confirms; a drifted
// station rejects. A synthetic setter series must not let a later match cure an
// earlier mismatch (strict AND of provided observations); an omitted observation
// yields no evidence and cannot flip a mismatch.
bool TestMountedPoseCandidateDriftMultipleSettersMismatchThenMatch() noexcept
{
    const Matrix4 station = YawAt(0.30F, 7.0F, 1.0F, 3.0F);
    const Matrix4 cameraInStation = Multiply(Translation(0.0F, 1.4F, -0.5F), Yaw(0.35F));
    const Matrix4 priorCamera = Multiply(cameraInStation, station);
    const bfvr::stereo::Pose ref{{0.0F, 1.6F, 0.0F}, {0.0F, 0.0F, 0.0F, 1.0F}};
    const bfvr::stereo::Pose cur{{0.3F, 1.6F, 0.2F}, QuatYaw(0.4F)};
    const auto candidate = BuildD3D8MountedPoseCandidate(
        MakePrior(1, 5, 9, priorCamera, station),
        MakeCurrent(2, 5, 9, ref, cur, 0.0, 0.0));
    if (!candidate.has_value()) return false;

    if (!ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 2, 9, station, 1.0, 1.0))
        return false; // within-tolerance station confirms
    const Matrix4 drifted = Multiply(Yaw(0.5F), Translation(20.0F, 5.0F, 12.0F));
    if (ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 2, 9, drifted, 1.0, 1.0))
        return false; // drifted station rejects

    bool allMatch = true;
    bool sawMatch = false;
    bool sawMismatch = false;
    const bool r0 = ConfirmD3D8MountedSetterAgainstCandidate(*candidate, 5, 2, 9, station, 1.0, 1.0);
    const bool r1 = ConfirmD3D8MountedSetterAgainstCandidate(*candidate, 5, 2, 9, drifted, 1.0, 1.0);
    const bool r2 = ConfirmD3D8MountedSetterAgainstCandidate(*candidate, 5, 2, 9, station, 1.0, 1.0);
    allMatch = allMatch && r0 && r1 && r2; // r1 false -> overall false
    sawMatch = r0 || r2;
    sawMismatch = !r1;
    if (!sawMatch || !sawMismatch || allMatch)
        return false; // mismatch must not be cured by a later match
    return true;
}

// The observed seat tag is equality-checked only, NOT a generation claim. A reused
// tag over a distinct underlying station that shares the same world transform
// within tolerance is indistinguishable: the confirm returns true. This documents
// the ABA limitation; it does not detect it.
bool TestMountedPoseCandidateSameTagCannotRuleOutABA() noexcept
{
    const Matrix4 stationA = YawAt(0.30F, 7.0F, 1.0F, 3.0F);
    const Matrix4 cameraInStation = Multiply(Translation(0.0F, 1.4F, -0.5F), Yaw(0.35F));
    const Matrix4 priorCamera = Multiply(cameraInStation, stationA);
    const bfvr::stereo::Pose ref{{0.0F, 1.6F, 0.0F}, {0.0F, 0.0F, 0.0F, 1.0F}};
    const bfvr::stereo::Pose cur{{0.3F, 1.6F, 0.2F}, QuatYaw(0.4F)};
    const auto candidate = BuildD3D8MountedPoseCandidate(
        MakePrior(1, 5, 9, priorCamera, stationA),
        MakeCurrent(2, 5, 9, ref, cur, 0.0, 0.0));
    if (!candidate.has_value()) return false;

    // Distinct underlying station B sharing stationA's transform within tolerance
    // (reused tag): both confirm, so the helper cannot tell them apart.
    Matrix4 stationB = stationA;
    stationB.values[3][0] += 0.001F; // different entity, within tolerance
    if (!ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 2, 9, stationB, 1.0, 1.0))
        return false;
    return true;
}

// Confirm rejects zero epoch/sequence/observed-tag inputs outright: those are never
// valid identities for a matching setter, so the public guard fails them before any
// tolerance comparison (a "zero aggregate" must not confirm).
bool TestMountedPoseCandidateConfirmRejectsZeroEpochSeqTag() noexcept
{
    const Matrix4 station = YawAt(0.30F, 7.0F, 1.0F, 3.0F);
    const Matrix4 cameraInStation = Multiply(Translation(0.0F, 1.4F, -0.5F), Yaw(0.35F));
    const Matrix4 priorCamera = Multiply(cameraInStation, station);
    const bfvr::stereo::Pose ref{{0.0F, 1.6F, 0.0F}, {0.0F, 0.0F, 0.0F, 1.0F}};
    const bfvr::stereo::Pose cur{{0.3F, 1.6F, 0.2F}, QuatYaw(0.4F)};
    const auto candidate = BuildD3D8MountedPoseCandidate(
        MakePrior(1, 5, 9, priorCamera, station),
        MakeCurrent(2, 5, 9, ref, cur, 0.0, 0.0));
    if (!candidate.has_value()) return false;

    if (ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 0, 2, 9, station, 1.0, 1.0)) return false; // zero epoch
    if (ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 0, 9, station, 1.0, 1.0)) return false; // zero sequence
    if (ConfirmD3D8MountedSetterAgainstCandidate(
            *candidate, 5, 2, 0, station, 1.0, 1.0)) return false; // zero tag
    // Nonzero identity and within-tolerance station confirms.
    return ConfirmD3D8MountedSetterAgainstCandidate(
        *candidate, 5, 2, 9, station, 1.0, 1.0);
}

// CPU-only synthetic replay: manual activation consumes an explicit edge, the
// pilot's station world is frozen before request N, and the candidate begins
// only on the fresh request after N. This composes existing policies/helpers;
// it does not model engine setter/gun authority, seat lifetime/ABA, or headset.
bool TestMountedWorldLockSyntheticReplay() noexcept
{
    const auto limits = ValidStickLimits();
    MountedStickCameraState policy{};
    static_cast<void>(StepMountedStickCameraPolicy(
        policy, StickInput(0, 9, 1, 1000000000LL), limits));
    auto input = StickInput(1, 9, 2, 2000000000LL);
    auto out = StepMountedStickCameraPolicy(policy, input, limits);
    if (!out.operatorEdgeConsumed || !out.active || out.sampleIntegrated)
        return false;

    const Matrix4 frozenWorld = YawAt(0.0F, 4.0F, 2.0F, -3.0F);
    const Matrix4 priorCamera = frozenWorld; // N camera == the explicitly frozen capture.
    const auto station = frozenWorld;
    const auto prior = MakePrior(2, 5, 9, priorCamera, station);
    constexpr std::uint64_t kNeutralSequence = 5;
    constexpr std::uint64_t kHmdSequence = 6;
    constexpr std::uint64_t kFailureSequence = 7;
    const bfvr::stereo::Pose head0{{0.0F, 1.6F, 0.0F},
        {0.0F, 0.0F, 0.0F, 1.0F}};

    // N has the same sequence as activation/prior and remains native; its camera
    // matrix is the actual world frozen into every subsequent synthetic candidate.
    MountedStickRequestCoordinator coordinator;
    const auto native = RequestEvidence(0, true, priorCamera);
    if (coordinator.Begin(2, native) != MountedStickFrameDecision::Native ||
        coordinator.Finalize(2, native) != MountedStickFrameDecision::Native)
        return false;

    const auto makeCandidate = [&](std::uint64_t seq, const bfvr::stereo::Pose& head,
                                   float yaw, float pitch) noexcept {
        return BuildD3D8MountedPoseCandidate(
            prior, MakeCurrent(seq, 5, 9, head0, head, yaw, pitch));
    };
    const auto runRequest = [&](std::uint64_t seq, const Matrix4& pose,
                                Matrix4& callback) noexcept {
        auto evidence = RequestEvidence(9, true, pose);
        if (coordinator.Begin(seq, evidence) != MountedStickFrameDecision::Experimental)
            return false;
        Matrix4 snapshot{};
        if (!coordinator.Snapshot(seq, snapshot) || !NearlyEqual(snapshot, pose))
            return false;
        evidence.cameraWorld = snapshot;
        callback = snapshot;
        return coordinator.Acknowledge(seq, MountedStickRequestPhase::Cull, evidence) ==
                MountedStickFrameDecision::Experimental &&
            coordinator.Acknowledge(seq, MountedStickRequestPhase::Setter, evidence) ==
                MountedStickFrameDecision::Experimental &&
            NearlyEqual(callback, pose) &&
            coordinator.Finalize(seq, evidence) == MountedStickFrameDecision::Experimental;
    };

    // Grip-only request: hold stick and head neutral, then apply an actual
    // synthetic grip delta to the native aim math. Live turret/camera changes;
    // replaying the candidate from the original capture leaves its center fixed.
    input = StickInput(1, 9, 3, 3000000000LL);
    out = StepMountedStickCameraPolicy(policy, input, limits);
    if (!out.sampleIntegrated || out.yawOffsetRad != 0.0F) return false;
    VehicleMotionAimTracker grip{};
    const auto signs = bfvr::stereo::CalibratedVehicleAimInputSigns(false, false);
    const auto grip0 = UpdateVehicleMotionAim(grip, true, true, {0, 0, 0}, 1);
    const auto grip1 = UpdateVehicleMotionAim(grip, true, true, {-0.01F, 0, 0}, 2);
    const float gripNativeYaw = grip1.mouseLookX * signs.motionYaw;
    const auto gripCandidate = makeCandidate(3, head0, 0.0F, 0.0F);
    const Matrix4 liveGripCamera = Multiply(Yaw(gripNativeYaw), frozenWorld);
    Matrix4 gripCenter{};
    if (grip0.mouseLookX != 0.0F || std::fabs(gripNativeYaw + 0.7F) > kTolerance ||
        !gripCandidate || !NearlyEqual(gripCandidate->capturedStationWorld, frozenWorld) ||
        !runRequest(3, gripCandidate->pose, gripCenter) ||
        !NearlyEqual(gripCenter, frozenWorld) || NearlyEqual(liveGripCamera, gripCenter))
        return false;

    // Stick-only request: grip is stationary, head unchanged. The known 0.15 rad
    // yaw changes camera heading around the frozen station, not its translation.
    input = StickInput(1, 9, 4, 4000000000LL, 0.5F, 0.0F);
    out = StepMountedStickCameraPolicy(policy, input, limits);
    if (!out.sampleIntegrated || std::fabs(out.yawOffsetRad - 0.15F) > kTolerance)
        return false;
    const auto gripStill = UpdateVehicleMotionAim(grip, true, true, {-0.01F, 0, 0}, 3);
    const float stickNativeYaw = input.stickX * signs.stickYaw +
        gripStill.mouseLookX * signs.motionYaw;
    const auto stickCandidate = makeCandidate(4, head0, out.yawOffsetRad, out.pitchOffsetRad);
    const auto expectedStickCamera = YawAt(0.15F, 4.0F, 2.0F, -3.0F);
    Matrix4 stickCenter{};
    if (gripStill.mouseLookX != 0.0F || std::fabs(stickNativeYaw - 0.5F) > kTolerance ||
        !stickCandidate || !NearlyEqual(stickCandidate->pose, expectedStickCamera) ||
        !NearlyEqual(stickCandidate->capturedStationWorld, frozenWorld) ||
        !runRequest(4, stickCandidate->pose, stickCenter) ||
        std::fabs(stickCenter.values[3][0] - 4.0F) > kTolerance ||
        std::fabs(stickCenter.values[3][1] - 2.0F) > kTolerance ||
        std::fabs(stickCenter.values[3][2] + 3.0F) > kTolerance)
        return false;

    // Neutral releases hold accumulated heading; duplicate sequence cannot
    // integrate. These are policy semantics only (loss suspends; it does not arm/disarm).
    input.predictedTimeNs = 5000000000LL;
    if (StepMountedStickCameraPolicy(policy, input, limits).sampleIntegrated)
        return false;
    input.stickX = 0.0F;
    input.requestSequence = 5;
    input.predictedTimeNs = 6000000000LL;
    out = StepMountedStickCameraPolicy(policy, input, limits);
    if (std::fabs(out.yawOffsetRad - 0.15F) > kTolerance)
        return false;

    // Neutral head/neutral stick request holds the integrated heading.
    const float neutralNativeYaw = input.stickX * signs.stickYaw +
        gripStill.mouseLookX * signs.motionYaw;
    const auto neutralCandidate = makeCandidate(
        kNeutralSequence, head0, out.yawOffsetRad, out.pitchOffsetRad);
    Matrix4 neutralCenter{};
    if (std::fabs(neutralNativeYaw) > kTolerance || !neutralCandidate ||
        !NearlyEqual(neutralCandidate->pose, stickCenter) ||
        !runRequest(kNeutralSequence, neutralCandidate->pose, neutralCenter))
        return false;

    // HMD-only request keeps that same native command and frozen stick camera.
    const bfvr::stereo::Pose movedHead{{0.2F, 1.6F, 0.0F}, head0.orientation};
    const float hmdOnlyNativeYaw = input.stickX * signs.stickYaw +
        gripStill.mouseLookX * signs.motionYaw;
    const auto hmdCandidate = makeCandidate(
        kHmdSequence, movedHead, out.yawOffsetRad, out.pitchOffsetRad);
    const auto expectedHmdPose = bfvr::stereo::ComposeRuntimeHeadWithD3D8Camera(
        neutralCenter, head0, movedHead, 1.0F);
    const auto missingHead = makeCandidate(
        kHmdSequence, head0, out.yawOffsetRad, out.pitchOffsetRad);
    const auto doubleHead = expectedHmdPose
        ? bfvr::stereo::ComposeRuntimeHeadWithD3D8Camera(
            *expectedHmdPose, head0, movedHead, 1.0F)
        : std::nullopt;
    Matrix4 hmdCenter{};
    if (std::fabs(hmdOnlyNativeYaw) > kTolerance || !hmdCandidate || !expectedHmdPose ||
        !missingHead || !doubleHead ||
        !NearlyEqual(hmdCandidate->pose, *expectedHmdPose) ||
        NearlyEqual(hmdCandidate->pose, stickCenter) ||
        NearlyEqual(hmdCandidate->pose, missingHead->pose) ||
        NearlyEqual(hmdCandidate->pose, *doubleHead) ||
        !runRequest(kHmdSequence, hmdCandidate->pose, hmdCenter) ||
        !NearlyEqual(hmdCenter, hmdCandidate->pose))
        return false;

    // Both stereo eyes come from the callback's final camera center. Compare the
    // production pose-pair path with the same frozen center converted to VIEW.
    const auto hmdView = CameraWorldToView(hmdCenter);
    const auto projection = bfvr::stereo::MakeD3D8ProjectionFromFovTangents(
        {-1.0F, 1.0F, 1.0F, -1.0F}, 0.1F, 100.0F);
    const auto movedEyes = bfvr::stereo::ComputeEyePoses(movedHead, 0.064F);
    const bfvr::stereo::FovTangents fov{-1.0F, 1.0F, 1.0F, -1.0F};
    if (!hmdView || !projection || !movedEyes ||
        std::fabs(movedEyes->left.position.x - (movedHead.position.x - 0.032F)) > kTolerance ||
        std::fabs(movedEyes->right.position.x - (movedHead.position.x + 0.032F)) > kTolerance)
        return false;
    const auto eyePair = bfvr::stereo::MakeRuntimePoseD3D8StereoPair(
        *hmdView, *projection, movedHead, movedEyes->left, movedEyes->right,
        fov, fov, 1.0F);
    const auto directView = CameraWorldToView(stickCenter);
    if (!directView) return false;
    const auto independentPair = bfvr::stereo::MakeRuntimePoseD3D8StereoPair(
        *directView, *projection, head0,
        movedEyes->left, movedEyes->right, fov, fov, 1.0F);
    if (!eyePair || !independentPair ||
        !NearlyEqual(eyePair->leftView, independentPair->leftView) ||
        !NearlyEqual(eyePair->rightView, independentPair->rightView))
        return false;

    // Pre-cull evidence loss keeps the request Native.
    MountedStickRequestCoordinator missing;
    auto noProof = RequestEvidence(9, false, frozenWorld);
    if (missing.Begin(1, noProof) != MountedStickFrameDecision::Native ||
        missing.Finalize(1, noProof) != MountedStickFrameDecision::Native)
        return false;

    // A real candidate/station confirmation mismatch is translated to missing
    // proof. Later match cannot cure coordinator Discard. Host maps Discard to
    // retained-UI clearing; this pure test does not assert host/UI execution.
    MountedStickRequestCoordinator mismatch;
    const auto mismatchCandidate = makeCandidate(kFailureSequence, movedHead, out.yawOffsetRad, out.pitchOffsetRad);
    if (!mismatchCandidate ||
        mismatch.Begin(kFailureSequence,
            RequestEvidence(9, true, mismatchCandidate->pose)) !=
            MountedStickFrameDecision::Experimental ||
        mismatch.Acknowledge(kFailureSequence, MountedStickRequestPhase::Cull,
            RequestEvidence(9, true, mismatchCandidate->pose)) !=
            MountedStickFrameDecision::Experimental)
        return false;
    const Matrix4 changedStation = Multiply(Yaw(0.5F), Translation(20.0F, 5.0F, 12.0F));
    const bool setterConfirmed = ConfirmD3D8MountedSetterAgainstCandidate(
        *mismatchCandidate, 5, kFailureSequence, 9, changedStation, 0.01, 0.01);
    auto changedEvidence = RequestEvidence(9, true, mismatchCandidate->pose);
    changedEvidence.proof.poseComplete = setterConfirmed;
    auto matchingEvidence = RequestEvidence(9, true, mismatchCandidate->pose);
    if (setterConfirmed ||
        mismatch.Acknowledge(kFailureSequence, MountedStickRequestPhase::Setter, changedEvidence) !=
            MountedStickFrameDecision::Discard ||
        !ConfirmD3D8MountedSetterAgainstCandidate(
            *mismatchCandidate, 5, kFailureSequence, 9, frozenWorld, 0.01, 0.01) ||
        mismatch.Acknowledge(kFailureSequence, MountedStickRequestPhase::Setter, matchingEvidence) !=
            MountedStickFrameDecision::Discard ||
        mismatch.Finalize(kFailureSequence, matchingEvidence) != MountedStickFrameDecision::Discard)
        return false;

    // Simulated anchor invalidation disables policy; same consumed edge cannot
    // re-arm. Tracking/stick loss alone only suspends integration, not disarm.
    input = StickInput(1, 9, 8, 8000000000LL, 0, 0, true, true, false);
    out = StepMountedStickCameraPolicy(policy, input, limits);
    if (out.active) return false;
    input = StickInput(1, 9, 9, 9000000000LL);
    out = StepMountedStickCameraPolicy(policy, input, limits);
    if (out.active || out.operatorEdgeConsumed) return false;
    MountedStickRequestCoordinator cancelled;
    const auto cancelEvidence = RequestEvidence(9, true, frozenWorld);
    return cancelled.Begin(10, cancelEvidence) == MountedStickFrameDecision::Experimental &&
        cancelled.Cancel() &&
        cancelled.Begin(10, cancelEvidence) == MountedStickFrameDecision::Inactive;
}

#include "stereo/MountedFrustumCandidateTests.inl"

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
        {"FixedStickZeroAnglesEqualsLegacyAnchoredPose",
            TestFixedStickZeroAnglesEqualsLegacyAnchoredPose},
        {"FixedStickIdentityBasisYawPitchAxes",
            TestFixedStickIdentityBasisYawPitchAxes},
        {"FixedStickMixedOrderPreservesTranslation",
            TestFixedStickMixedOrderPreservesTranslation},
        {"FixedStickRejectsNonfiniteReflectedAndScale",
            TestFixedStickRejectsNonfiniteReflectedAndScale},
        {"ReferenceDriftCumulativeExceedsTolerance",
            TestReferenceDriftCumulativeExceedsTolerance},
        {"ReferenceDriftThresholdAndTinyAngle",
            TestReferenceDriftThresholdAndTinyAngle},
        {"ReferenceDriftNearPiAndInvalidInputs",
            TestReferenceDriftNearPiAndInvalidInputs},
        {"ReferenceDriftConjugatedFrameMeasuresNinetyDegrees",
            TestReferenceDriftConjugatedFrameMeasuresNinetyDegrees},
        {"MountedShadowEpochResetFence", TestMountedShadowEpochResetFence},
        {"MountedPhaseShadow", TestMountedPhaseShadow},
        {"StickActivationLifecycle", TestStickActivationLifecycle},
        {"StickDisableGates", TestStickDisableGates},
        {"StickActivationRefusesStaleFocus", TestStickActivationRefusesStaleFocus},
        {"StickActivatesThenIntegratesFirstInterval",
            TestStickActivatesThenIntegratesFirstInterval},
        {"StickIntegrationUnitsAndClamp", TestStickIntegrationUnitsAndClamp},
        {"StickRejectionHoldsHeading", TestStickRejectionHoldsHeading},
        {"StickDeadzoneAndReleaseHold", TestStickDeadzoneAndReleaseHold},
        {"MountedStickFrameQueriesRepeatAndAlternateSameDecision",
            TestMountedStickFrameQueriesRepeatAndAlternateSameDecision},
        {"MountedStickFrameExperimentalSeatLossLatchesDiscard",
            TestMountedStickFrameExperimentalSeatLossLatchesDiscard},
        {"MountedStickFrameFinalRejectsLostProofWithoutPriorVeto",
            TestMountedStickFrameFinalRejectsLostProofWithoutPriorVeto},
        {"MountedStickFrameMismatchedSequenceDoesNotAuthorize",
            TestMountedStickFrameMismatchedSequenceDoesNotAuthorize},
        {"MountedStickFrameHigherSequenceReopensAndNoReopen",
            TestMountedStickFrameHigherSequenceReopensAndNoReopen},
        {"MountedRequestNativeAndExperimentalPhases",
            TestMountedRequestNativeAndExperimentalPhases},
        {"MountedRequestRejectsBadPhasePoseAndMissingEvidence",
            TestMountedRequestRejectsBadPhasePoseAndMissingEvidence},
        {"MountedRequestLateLossDuplicateAndStaleIsolation",
            TestMountedRequestLateLossDuplicateAndStaleIsolation},
        {"MountedRequestMismatchPreservesLiveRequest",
            TestMountedRequestMismatchPreservesLiveRequest},
        {"MountedRequestCancelNativeAndDormant",
            TestMountedRequestCancelNativeAndDormant},
        {"MountedRequestRejectsReflectionAsNative",
            TestMountedRequestRejectsReflectionAsNative},
        {"MountedRequestFaultAndCloseOrderingsAndResets",
            TestMountedRequestFaultAndCloseOrderingsAndResets},
        {"MountedPoseCandidateKnownBasisHeadOnceAndStickNotOrbit",
            TestMountedPoseCandidateKnownBasisHeadOnceAndStickNotOrbit},
        {"MountedPoseCandidateRejectsUntrackedAndMissingProof",
            TestMountedPoseCandidateRejectsUntrackedAndMissingProof},
        {"MountedPoseCandidateRejectsStaleEqualSeqEpochTag",
            TestMountedPoseCandidateRejectsStaleEqualSeqEpochTag},
        {"MountedPoseCandidateRejectsNonfiniteNonrigidReflected",
            TestMountedPoseCandidateRejectsNonfiniteNonrigidReflected},
        {"MountedPoseCandidateConfirmRejectsExpiredSetter",
            TestMountedPoseCandidateConfirmRejectsExpiredSetter},
        {"MountedPoseCandidateConfirmToleranceHandling",
            TestMountedPoseCandidateConfirmToleranceHandling},
        {"MountedPoseCandidateDriftMultipleSettersMismatchThenMatch",
            TestMountedPoseCandidateDriftMultipleSettersMismatchThenMatch},
        {"MountedPoseCandidateSameTagCannotRuleOutABA",
            TestMountedPoseCandidateSameTagCannotRuleOutABA},
        {"MountedPoseCandidateConfirmRejectsZeroEpochSeqTag",
            TestMountedPoseCandidateConfirmRejectsZeroEpochSeqTag},
        {"MountedWorldLockSyntheticReplay", TestMountedWorldLockSyntheticReplay},
        {"MountedFrustumCandidateAnalyticalYawPlusPiOver2", TestMountedFrustumCandidateAnalyticalYawPlusPiOver2},
        {"MountedFrustumCandidateIdentityUnchanged", TestMountedFrustumCandidateIdentityUnchanged},
        {"MountedFrustumCandidateDifferentFrozenCameraChangesWorld", TestMountedFrustumCandidateDifferentFrozenCameraChangesWorld},
        {"MountedFrustumCandidateInputUnchanged", TestMountedFrustumCandidateInputUnchanged},
        {"MountedFrustumCandidatePriorWorldReuseDiffers", TestMountedFrustumCandidatePriorWorldReuseDiffers},
        {"MountedFrustumCandidateRejectsBadPlaneLateInArray", TestMountedFrustumCandidateRejectsBadPlaneLateInArray},
        {"MountedFrustumCandidateRejectsZeroNormal", TestMountedFrustumCandidateRejectsZeroNormal},
        {"MountedFrustumCandidateRejectsNonfiniteCamera", TestMountedFrustumCandidateRejectsNonfiniteCamera},
        {"MountedFrustumCandidateRejectsReflectedAndScaledCamera", TestMountedFrustumCandidateRejectsReflectedAndScaledCamera},
        {"MountedFrustumCandidateRejectsNonunitNormal", TestMountedFrustumCandidateRejectsNonunitNormal},
        {"MountedFrustumCandidateRejectsNonfiniteOffset", TestMountedFrustumCandidateRejectsNonfiniteOffset},
        {"MountedFrustumCandidateFiniteInputOverflowRejected", TestMountedFrustumCandidateFiniteInputOverflowRejected},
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
    std::fputs(failed ? "Mounted-camera math tests failed.\n"
                      : "Mounted-camera math tests passed.\n",
              failed ? stderr : stdout);
    return failed ? 1 : 0;
}
