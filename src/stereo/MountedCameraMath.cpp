#include "stereo/MountedCameraMath.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace
{
using bfvr::stereo::Matrix4;
using bfvr::stereo::Vec3;
using bfvr::stereo::Vec4;

bool IsFinite(const Matrix4& matrix) noexcept
{
    for (const auto& row : matrix.values)
    {
        for (const float value : row)
        {
            if (!std::isfinite(value))
            {
                return false;
            }
        }
    }
    return true;
}

bool IsFinite(const Vec3& value) noexcept
{
    return std::isfinite(value.x) &&
        std::isfinite(value.y) &&
        std::isfinite(value.z);
}

// Copy of a rigid transform with its translation row cleared, so a row-vector
// product applies only its orientation.
Matrix4 RotationOnly(const Matrix4& matrix) noexcept
{
    Matrix4 result = matrix;
    for (std::size_t column = 0; column < 4; ++column)
    {
        result.values[3][column] = column == 3 ? 1.0F : 0.0F;
    }
    return result;
}

bool IsRigidAffine(const Matrix4& matrix) noexcept
{
    constexpr float kAffineTolerance = 0.001F;
    constexpr float kOrthonormalTolerance = 0.01F;
    if (!IsFinite(matrix) ||
        std::fabs(matrix.values[0][3]) > kAffineTolerance ||
        std::fabs(matrix.values[1][3]) > kAffineTolerance ||
        std::fabs(matrix.values[2][3]) > kAffineTolerance ||
        std::fabs(matrix.values[3][3] - 1.0F) > kAffineTolerance)
    {
        return false;
    }

    for (std::size_t row = 0; row < 3; ++row)
    {
        float lengthSquared = 0.0F;
        for (std::size_t column = 0; column < 3; ++column)
        {
            lengthSquared +=
                matrix.values[row][column] * matrix.values[row][column];
        }
        if (std::fabs(lengthSquared - 1.0F) > kOrthonormalTolerance)
        {
            return false;
        }
        for (std::size_t other = row + 1; other < 3; ++other)
        {
            float dot = 0.0F;
            for (std::size_t column = 0; column < 3; ++column)
            {
                dot += matrix.values[row][column] *
                    matrix.values[other][column];
            }
            if (std::fabs(dot) > kOrthonormalTolerance)
            {
                return false;
            }
        }
    }
    return true;
}

// Determinant of the upper-left 3x3 rotation block. For an affine transform
// [R 0; t 1] this equals the full 4x4 determinant, so a positive value marks a
// proper rotation (right-handed) rather than a reflection.
double Determinant3x3(const Matrix4& matrix) noexcept
{
    const auto& m = matrix.values;
    const double a = static_cast<double>(m[0][0]) *
        (static_cast<double>(m[1][1]) * static_cast<double>(m[2][2]) -
            static_cast<double>(m[1][2]) * static_cast<double>(m[2][1]));
    const double b = static_cast<double>(m[0][1]) *
        (static_cast<double>(m[1][0]) * static_cast<double>(m[2][2]) -
            static_cast<double>(m[1][2]) * static_cast<double>(m[2][0]));
    const double c = static_cast<double>(m[0][2]) *
        (static_cast<double>(m[1][0]) * static_cast<double>(m[2][1]) -
            static_cast<double>(m[1][1]) * static_cast<double>(m[2][0]));
    return a - b + c;
}

// Existing IsRigidAffine covers orthonormality and the affine row, but it also
// admits reflections (negative determinant). A proper mounted station basis is
// right-handed, so this adds the positive-determinant requirement without
// changing the shared runtime check.
bool IsProperRigidAffine(const Matrix4& matrix) noexcept
{
    return IsRigidAffine(matrix) && Determinant3x3(matrix) > 0.0;
}

// Transpose of the upper-left 3x3 rotation block, as a row-vector matrix with a
// cleared translation row.
Matrix4 TransposeRotation(const Matrix4& matrix) noexcept
{
    Matrix4 result = {};
    for (std::size_t row = 0; row < 3; ++row)
    {
        for (std::size_t column = 0; column < 3; ++column)
        {
            result.values[row][column] = matrix.values[column][row];
        }
    }
    result.values[3][3] = 1.0F;
    return result;
}

// Nearest proper orthonormal basis of the upper-left 3x3 block, estimated by
// Gram-Schmidt. The guard (IsProperRigidAffine) already accepts only near-rigid,
// right-handed bases, so a small re-orthogonalization suffices: normalize row 0,
// subtract its projection from row 1 then normalize, and complete with the
// normalized cross product row2 = row0 x row1. This removes shear that row-wise
// normalization would preserve, so the relative rotation used by the stable
// atan2 is a true rotation and its angle does not underread. The basis is an
// estimate of the mounted station orientation from the accepted game transform,
// not a physical proof of rigidity; arithmetic is double, narrowed to float only
// for storage.
Matrix4 NormalizedRotation(const Matrix4& matrix) noexcept
{
    Matrix4 result = {};

    double row0[3] = {
        static_cast<double>(matrix.values[0][0]),
        static_cast<double>(matrix.values[0][1]),
        static_cast<double>(matrix.values[0][2])};
    double length0 =
        std::sqrt(row0[0] * row0[0] + row0[1] * row0[1] + row0[2] * row0[2]);
    if (length0 > 0.0)
    {
        row0[0] /= length0;
        row0[1] /= length0;
        row0[2] /= length0;
    }

    double row1[3] = {
        static_cast<double>(matrix.values[1][0]),
        static_cast<double>(matrix.values[1][1]),
        static_cast<double>(matrix.values[1][2])};
    const double projection01 =
        row1[0] * row0[0] + row1[1] * row0[1] + row1[2] * row0[2];
    row1[0] -= projection01 * row0[0];
    row1[1] -= projection01 * row0[1];
    row1[2] -= projection01 * row0[2];
    double length1 =
        std::sqrt(row1[0] * row1[0] + row1[1] * row1[1] + row1[2] * row1[2]);
    if (length1 > 0.0)
    {
        row1[0] /= length1;
        row1[1] /= length1;
        row1[2] /= length1;
    }

    const double row2[3] = {
        row0[1] * row1[2] - row0[2] * row1[1],
        row0[2] * row1[0] - row0[0] * row1[2],
        row0[0] * row1[1] - row0[1] * row1[0]};

    for (std::size_t column = 0; column < 3; ++column)
    {
        result.values[0][column] = static_cast<float>(row0[column]);
        result.values[1][column] = static_cast<float>(row1[column]);
        result.values[2][column] = static_cast<float>(row2[column]);
    }
    result.values[3][3] = 1.0F;
    return result;
}

// Rotation about the station's local +Y, in the D3D8 row-vector convention:
// positive angle turns +Z toward +X. Matches the project's Yaw() test basis.
Matrix4 RotationYawAboutStationY(double radians) noexcept
{
    Matrix4 result = {};
    const double cosine = std::cos(radians);
    const double sine = std::sin(radians);
    result.values[0][0] = static_cast<float>(cosine);
    result.values[0][2] = static_cast<float>(-sine);
    result.values[2][0] = static_cast<float>(sine);
    result.values[2][2] = static_cast<float>(cosine);
    result.values[1][1] = 1.0F;
    result.values[3][3] = 1.0F;
    return result;
}

// Rotation about the camera's own local +X, in the D3D8 row-vector convention:
// positive angle turns +Z toward +Y. Applied in the camera's local frame.
Matrix4 RotationPitchAboutCameraX(double radians) noexcept
{
    Matrix4 result = {};
    const double cosine = std::cos(radians);
    const double sine = std::sin(radians);
    result.values[0][0] = 1.0F;
    result.values[1][1] = static_cast<float>(cosine);
    result.values[1][2] = static_cast<float>(-sine);
    result.values[2][1] = static_cast<float>(sine);
    result.values[2][2] = static_cast<float>(cosine);
    result.values[3][3] = 1.0F;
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

std::optional<Matrix4> Invert(const Matrix4& matrix) noexcept
{
    if (!IsRigidAffine(matrix))
    {
        return std::nullopt;
    }

    // For a rigid row-vector transform [R 0; t 1], the inverse is
    // [transpose(R) 0; -t*transpose(R) 1].
    Matrix4 inverse = {};
    for (std::size_t row = 0; row < 3; ++row)
    {
        for (std::size_t column = 0; column < 3; ++column)
        {
            inverse.values[row][column] = matrix.values[column][row];
        }
    }
    for (std::size_t column = 0; column < 3; ++column)
    {
        for (std::size_t inner = 0; inner < 3; ++inner)
        {
            inverse.values[3][column] -=
                matrix.values[3][inner] * inverse.values[inner][column];
        }
    }
    inverse.values[3][3] = 1.0F;
    return IsRigidAffine(inverse)
        ? std::optional<Matrix4>(inverse)
        : std::nullopt;
}
} // namespace

namespace bfvr::stereo
{

bool IsD3D8MountedCameraPoseRigid(const Matrix4& cameraWorld) noexcept
{
    return IsProperRigidAffine(cameraWorld);
}
std::optional<Matrix4> CaptureD3D8MountedCameraAnchor(
    const Matrix4& sourceCameraWorld,
    const Matrix4& stationWorld) noexcept
{
    if (!IsRigidAffine(sourceCameraWorld))
    {
        return std::nullopt;
    }
    const auto inverseStation = Invert(stationWorld);
    if (!inverseStation.has_value())
    {
        return std::nullopt;
    }
    const Matrix4 cameraInStation =
        Multiply(sourceCameraWorld, *inverseStation);
    return IsRigidAffine(cameraInStation)
        ? std::optional<Matrix4>(cameraInStation)
        : std::nullopt;
}

std::optional<Matrix4> ComposeD3D8MountedCameraFromAnchor(
    const Matrix4& cameraInStation,
    const Matrix4& stationWorld) noexcept
{
    if (!IsRigidAffine(cameraInStation) || !IsRigidAffine(stationWorld))
    {
        return std::nullopt;
    }
    const Matrix4 cameraWorld = Multiply(cameraInStation, stationWorld);
    return IsRigidAffine(cameraWorld)
        ? std::optional<Matrix4>(cameraWorld)
        : std::nullopt;
}

std::optional<Matrix4> ComposeD3D8FixedMountedStickCamera(
    const Matrix4& cameraInStation,
    const Matrix4& capturedStationWorld,
    double yawRadians,
    double pitchRadians) noexcept
{
    if (!IsProperRigidAffine(cameraInStation) ||
        !IsProperRigidAffine(capturedStationWorld) ||
        !std::isfinite(yawRadians) ||
        !std::isfinite(pitchRadians))
    {
        return std::nullopt;
    }

    // Orientation is pitch (camera local +X) applied to the captured anchor
    // rotation, then a station-space yaw about station +Y: pitch * captured *
    // yaw. This preserves the captured station-local camera translation below,
    // so the stick heading turns the camera in place rather than orbiting it.
    const Matrix4 stickOrientation = Multiply(
        Multiply(
            RotationPitchAboutCameraX(pitchRadians),
            RotationOnly(cameraInStation)),
        RotationYawAboutStationY(yawRadians));
    if (!IsProperRigidAffine(stickOrientation))
    {
        return std::nullopt;
    }

    Matrix4 cameraInStationStick = stickOrientation;
    for (std::size_t column = 0; column < 4; ++column)
    {
        cameraInStationStick.values[3][column] =
            cameraInStation.values[3][column];
    }
    const auto cameraWorld = ComposeD3D8MountedCameraFromAnchor(
        cameraInStationStick,
        capturedStationWorld);
    return (cameraWorld.has_value() && IsProperRigidAffine(*cameraWorld))
        ? cameraWorld
        : std::nullopt;
}

bool IsD3D8MountedStationWithinReference(
    const Matrix4& capturedStationWorld,
    const Matrix4& observedStationWorld,
    double translationTolerance,
    double rotationToleranceRadians) noexcept
{
    if (!std::isfinite(translationTolerance) ||
        translationTolerance < 0.0 ||
        !std::isfinite(rotationToleranceRadians) ||
        rotationToleranceRadians < 0.0)
    {
        return false;
    }
    if (!IsProperRigidAffine(capturedStationWorld) ||
        !IsProperRigidAffine(observedStationWorld))
    {
        return false;
    }

    // Translation delta in world units, compared with a double norm-squared so
    // no square root is needed and no runtime constant is introduced; the
    // comparison is always against the original capture, never a prior frame.
    const double deltaX = static_cast<double>(observedStationWorld.values[3][0]) -
        static_cast<double>(capturedStationWorld.values[3][0]);
    const double deltaY = static_cast<double>(observedStationWorld.values[3][1]) -
        static_cast<double>(capturedStationWorld.values[3][1]);
    const double deltaZ = static_cast<double>(observedStationWorld.values[3][2]) -
        static_cast<double>(capturedStationWorld.values[3][2]);
    const double translationSquared =
        deltaX * deltaX + deltaY * deltaY + deltaZ * deltaZ;
    if (translationSquared > translationTolerance * translationTolerance)
    {
        return false;
    }

    // Principal rotation angle between the two proper bases, from row-normalized
    // rotation blocks via a stable atan2 of the antisymmetric part and the
    // trace. relative = observed * transpose(captured); for a proper rotation,
    // cos = (trace - 1) / 2 and sin = 0.5 * ||(R10-R01, R20-R02, R21-R12)||,
    // the three independent skew entries (the full Frobenius norm
    // ||relative - relative^T||_F would instead require 1 / (2 * sqrt(2))). The
    // clamp-free atan2 yields the angle in [0, pi] without acos edge loss.
    const Matrix4 captured = NormalizedRotation(capturedStationWorld);
    const Matrix4 observed = NormalizedRotation(observedStationWorld);
    const Matrix4 relative = Multiply(observed, TransposeRotation(captured));
    const double trace = static_cast<double>(relative.values[0][0]) +
        static_cast<double>(relative.values[1][1]) +
        static_cast<double>(relative.values[2][2]);
    const double cosine = (trace - 1.0) * 0.5;
    const double d01 = static_cast<double>(relative.values[1][0]) -
        static_cast<double>(relative.values[0][1]);
    const double d02 = static_cast<double>(relative.values[2][0]) -
        static_cast<double>(relative.values[0][2]);
    const double d12 = static_cast<double>(relative.values[2][1]) -
        static_cast<double>(relative.values[1][2]);
    const double sine =
        0.5 * std::sqrt(d01 * d01 + d02 * d02 + d12 * d12);
    const double angle = std::atan2(sine, cosine);
    return angle <= rotationToleranceRadians;
}

std::optional<Vec3> ClampStationLocalOffset(
    const Vec3& offsetInStation,
    const MountedStationVolume& volume) noexcept
{
    if (!IsFinite(offsetInStation) ||
        !std::isfinite(volume.halfWidth) ||
        !std::isfinite(volume.halfHeight) ||
        !std::isfinite(volume.halfDepth) ||
        volume.halfWidth <= 0.0F ||
        volume.halfHeight <= 0.0F ||
        volume.halfDepth <= 0.0F)
    {
        return std::nullopt;
    }

    return Vec3{
        std::clamp(offsetInStation.x, -volume.halfWidth, volume.halfWidth),
        std::clamp(offsetInStation.y, -volume.halfHeight, volume.halfHeight),
        std::clamp(offsetInStation.z, -volume.halfDepth, volume.halfDepth)};
}

const MountedStationVolume& SelectMountedStationVolume(
    MountedStationClass stationClass) noexcept
{
    switch (stationClass)
    {
        case MountedStationClass::Air:
            return kAircraftStationVolume;
        case MountedStationClass::Land:
            return kTankStationVolume;
        case MountedStationClass::Unknown:
        default:
            return kDefaultMountedStationVolume;
    }
}

std::optional<Matrix4> ClampD3D8HeadOffsetToStationVolume(
    const Matrix4& composedCameraWorld,
    const Matrix4& cameraInStation,
    const Matrix4& stationWorld,
    const MountedStationVolume& volume) noexcept
{
    if (!IsRigidAffine(composedCameraWorld) ||
        !IsRigidAffine(cameraInStation) ||
        !IsRigidAffine(stationWorld))
    {
        return std::nullopt;
    }

    // Row-vector convention maps a world-space point through the object
    // transform, so a world-space direction enters the station's own axes
    // through the transpose of the station rotation.
    const auto inverseStation = Invert(stationWorld);
    if (!inverseStation.has_value())
    {
        return std::nullopt;
    }

    const Matrix4 anchorWorld = Multiply(cameraInStation, stationWorld);
    if (!IsFinite(anchorWorld))
    {
        return std::nullopt;
    }

    const Vec4 headOffsetWorld{
        composedCameraWorld.values[3][0] - anchorWorld.values[3][0],
        composedCameraWorld.values[3][1] - anchorWorld.values[3][1],
        composedCameraWorld.values[3][2] - anchorWorld.values[3][2],
        0.0F};
    const Vec4 offsetInStation = bfvr::stereo::TransformRowVector(
        headOffsetWorld,
        RotationOnly(*inverseStation));

    const auto clamped = ClampStationLocalOffset(
        {offsetInStation.x, offsetInStation.y, offsetInStation.z},
        volume);
    if (!clamped.has_value())
    {
        return std::nullopt;
    }

    const Vec4 clampedOffsetWorld = bfvr::stereo::TransformRowVector(
        {clamped->x, clamped->y, clamped->z, 0.0F},
        RotationOnly(stationWorld));

    Matrix4 result = composedCameraWorld;
    result.values[3][0] = anchorWorld.values[3][0] + clampedOffsetWorld.x;
    result.values[3][1] = anchorWorld.values[3][1] + clampedOffsetWorld.y;
    result.values[3][2] = anchorWorld.values[3][2] + clampedOffsetWorld.z;
    return IsRigidAffine(result)
        ? std::optional<Matrix4>(result)
        : std::nullopt;
}

float SelectD3D8VisibilityFrustumVerticalScale(
    bool mountedCameraDecoupled) noexcept
{
    // 1.50 is the owner-accepted ordinary/scoped VR margin. Decoupled mounted
    // cameras can sit appreciably above nearby soldier object origins, whose
    // body and attached weapon are admitted through separate culling nodes.
    // 2.00 expands only top/bottom coverage for that state; callers preserve
    // the horizontal half-angle by scaling aspect by the same factor.
    return mountedCameraDecoupled ? 2.00F : 1.50F;
}

MountedCameraControlTransition UpdateMountedCameraControl(
    MountedCameraControlState& state,
    std::uintptr_t stationIdentity,
    std::uint32_t toggleSequence) noexcept
{
    MountedCameraControlTransition result = {};
    std::uint32_t newEdges = 0;
    if (toggleSequence >= state.lastToggleSequence)
    {
        newEdges = toggleSequence - state.lastToggleSequence;
        state.lastToggleSequence = toggleSequence;
    }

    if (state.stationIdentity != stationIdentity)
    {
        result.stationChanged = true;
        state.stationIdentity = stationIdentity;
        if (state.decoupled)
        {
            state.decoupled = false;
            result.decouplingChanged = true;
        }
    }

    if (stationIdentity == 0)
    {
        result.toggleIgnored = newEdges != 0;
        return result;
    }
    if ((newEdges & 1U) != 0)
    {
        state.decoupled = !state.decoupled;
        result.decouplingChanged = true;
        result.toggleApplied = true;
    }
    return result;
}
} // namespace bfvr::stereo
