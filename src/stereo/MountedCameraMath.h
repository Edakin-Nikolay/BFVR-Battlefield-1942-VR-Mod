#pragma once

#include "stereo/StereoMath.h"

#include <cstdint>
#include <optional>

namespace bfvr::stereo
{

[[nodiscard]] bool IsD3D8MountedCameraPoseRigid(const Matrix4& cameraWorld) noexcept;

// Captures the game's native camera in the occupied weapon station's local
// coordinate frame. Both inputs are rigid camera/object-to-world transforms
// in BF1942's D3D8 row-vector convention.
[[nodiscard]] std::optional<Matrix4> CaptureD3D8MountedCameraAnchor(
    const Matrix4& sourceCameraWorld,
    const Matrix4& stationWorld) noexcept;

// Reconstructs a camera-to-world transform from one captured station-local
// anchor and the occupied station's current world transform. Turret children
// may continue to rotate independently without carrying this camera, while
// movement and rotation inherited by the station itself remain intact.
[[nodiscard]] std::optional<Matrix4> ComposeD3D8MountedCameraFromAnchor(
    const Matrix4& cameraInStation,
    const Matrix4& stationWorld) noexcept;

// Pure pre-HMD fixed-anchor stick heading composition. Builds a camera-to-world
// pose for a mounted station whose heading is driven by the stick rather than
// the game's live turret. The captured station-local camera translation is
// preserved (the camera does not orbit); only the orientation is offset by the
// stick. No runtime/HMD/calibration state is read and no clamp or culling is
// applied, so the result is a pure pre-HMD pose a caller may gate or present.
//
// Conventions (D3D8 row-vector, +X right, +Y up, +Z forward):
//   * yawRadians turns the camera forward (+Z) toward +X about the station's
//     local +Y (station-space yaw), matching the project's Yaw() basis.
//   * pitchRadians turns the camera forward (+Z) toward +Y about the camera's
//     own local +X, applied to the captured orientation before the station yaw.
//   * The orientation is composed as pitch * capturedOrientation * yaw; with
//     both angles zero the result equals ComposeD3D8MountedCameraFromAnchor for
//     a proper rigid anchor, so a deactivated stick reproduces the anchor.
// Tolerances and timing are the caller's; non-finite angles or non-rigid inputs
// return no value rather than an unvalidated pose.
[[nodiscard]] std::optional<Matrix4> ComposeD3D8FixedMountedStickCamera(
    const Matrix4& cameraInStation,
    const Matrix4& capturedStationWorld,
    double yawRadians,
    double pitchRadians) noexcept;

// Stationary drift gate for a mounted station: true while the station's current
// world transform stays within caller-supplied tolerances of the original
// capture, false once it has moved or rotated beyond them (or when the inputs
// or tolerances are not valid). Comparison is always against the original
// capture (capturedStationWorld), never a previous frame, so the gate is
// stateless and safe to call every frame.
//
// Rigidity: both transforms must be rigid-affine (existing IsRigidAffine) and
// have a positive determinant (proper rotations, not reflections). Non-finite
// or negative tolerances are invalid and return false.
//
// Translation is compared in world units using a double norm-squared of the
// translation-row delta against translationTolerance squared. Rotation is the
// principal angle between the two proper bases, computed from row-normalized
// rotation blocks via a stable atan2 of the antisymmetric part and the trace,
// then compared against rotationToleranceRadians. No runtime constants are
// introduced; both tolerances are caller input.
[[nodiscard]] bool IsD3D8MountedStationWithinReference(
    const Matrix4& capturedStationWorld,
    const Matrix4& observedStationWorld,
    double translationTolerance,
    double rotationToleranceRadians) noexcept;

// Interior volume available to the head inside an occupied mounted station,
// measured in the station's local frame from the captured camera anchor. BFVR
// has no per-vehicle hull geometry source, so these half-extents are named
// defaults in game world units (kWorldUnitsPerMeter is 1.0).
struct MountedStationVolume
{
    float halfWidth = 0.0F;   // station-local right
    float halfHeight = 0.0F;  // station-local up
    float halfDepth = 0.0F;   // station-local forward
};

inline constexpr MountedStationVolume kTankStationVolume = {0.45F, 0.30F, 0.60F};
inline constexpr MountedStationVolume kAircraftStationVolume = {0.30F, 0.25F, 0.55F};

// Volume used while the occupied station's vehicle class is not available from
// BF1942's read-only station query. It is the larger documented envelope, so it
// clamps the least; per-class hull data would tighten it without changing the
// invariant.
inline constexpr MountedStationVolume kDefaultMountedStationVolume =
    kTankStationVolume;

// Vehicle classes an occupied mounted station can belong to. BF1942's read-only
// station query does not expose the class, so callers pass Unknown until a
// signature-backed class source exists; Unknown resolves to the default volume.
enum class MountedStationClass
{
    Unknown,
    Land,
    Air
};

// Deterministic volume policy for the head clamp. Unknown keeps the default
// envelope so no caller receives a tighter limit than the documented one.
[[nodiscard]] const MountedStationVolume& SelectMountedStationVolume(
    MountedStationClass stationClass) noexcept;

// Clamps a station-local offset measured from the camera anchor inside the
// interior volume. Fail-closed: a non-finite offset, a non-positive extent, or
// an invalid volume returns no value rather than an unclamped offset.
[[nodiscard]] std::optional<Vec3> ClampStationLocalOffset(
    const Vec3& offsetInStation,
    const MountedStationVolume& volume) noexcept;

// Limits the head contribution of an already composed presentation camera to
// the occupied station's interior volume. The captured anchor origin and the
// camera orientation are preserved; only the head offset that would leave the
// hull is reduced. A camera already inside the volume is returned unchanged, so
// the existing decoupled-mount behavior is not otherwise modified.
[[nodiscard]] std::optional<Matrix4> ClampD3D8HeadOffsetToStationVolume(
    const Matrix4& composedCameraWorld,
    const Matrix4& cameraInStation,
    const Matrix4& stationWorld,
    const MountedStationVolume& volume) noexcept;

// Selects the temporary vertical-FOV multiplier used only while BF1942 builds
// its cached visibility frustum. Ordinary VR retains the headset-accepted
// margin. A decoupled mounted camera receives a larger vertical envelope so
// nearby dynamic-object roots below an elevated turret camera are not rejected
// while their separately culled weapon children remain visible. The renderer's
// real projection is restored before either eye is drawn.
[[nodiscard]] float SelectD3D8VisibilityFrustumVerticalScale(
    bool mountedCameraDecoupled) noexcept;

struct MountedCameraControlState
{
    std::uintptr_t stationIdentity = 0;
    std::uint32_t lastToggleSequence = 0;
    bool decoupled = false;
};

struct MountedCameraControlTransition
{
    bool stationChanged = false;
    bool decouplingChanged = false;
    bool toggleApplied = false;
    bool toggleIgnored = false;
};

// Applies monotonic UI toggle edges to exactly one occupied station. A null
// station, death/exit, or any station identity change always restores native
// coupling before a later explicit edge may enable the new station.
[[nodiscard]] MountedCameraControlTransition UpdateMountedCameraControl(
    MountedCameraControlState& state,
    std::uintptr_t stationIdentity,
    std::uint32_t toggleSequence) noexcept;

} // namespace bfvr::stereo
