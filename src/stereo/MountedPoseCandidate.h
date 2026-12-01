#pragma once
#include "stereo/MountedCameraMath.h"
#include "stereo/StereoMath.h"
#include <cstdint>
#include <cmath>
#include <optional>
namespace bfvr::stereo
{
// TEST-ONLY (never production): builds/confirms a mounted pose candidate. The input
// is the native pre-HMD camera/station measured before the head; the output pose
// includes the tracked HMD head applied exactly once. Numerical consistency only;
// nothing authorizes publishing. The observed seat tag is equality-checked only (no
// generation claim) and cannot rule out ABA (a reused tag over a different station is
// indistinguishable). The current request carries no station: the station is supplied
// later, per setter, to Confirm.
struct D3D8MountedPriorMeasurement
{
    std::uint64_t sequence = 0;        // positive, strictly before current
    std::uint64_t epoch = 0;           // nonzero; equals current epoch
    std::uint64_t observedSeatTag = 0; // nonzero; equals current tag
    Matrix4 sourceCameraWorld{};        // prior native pre-HMD camera-to-world
    Matrix4 stationWorld{};             // prior station-to-world (frozen original)
};
struct D3D8MountedCurrentRequest
{
    std::uint64_t sequence = 0;        // positive, strictly after prior
    std::uint64_t epoch = 0;           // nonzero; equals prior epoch
    std::uint64_t observedSeatTag = 0; // nonzero; equals prior tag
    Pose referenceHead{};               // host-attested tracked neutral head
    Pose currentHead{};                 // host-attested tracked current head
    bool headTracked = false;           // host attests a valid tracked head
    double stickYawRadians = 0.0;       // caller-validated finite/bounded heading
    double stickPitchRadians = 0.0;     // caller-validated finite/bounded heading
    bool stickValid = false;            // host attests a valid stick heading
    float worldUnitsPerMeter = 1.0F;
};
struct MountedPoseCandidate
{
    Matrix4 pose{};                // composed anchor+stick+head-once pose
    Matrix4 capturedStationWorld{};// frozen original station (confirm baseline)
    std::uint64_t epoch = 0;
    std::uint64_t currentSequence = 0;
    std::uint64_t observedSeatTag = 0;
};
// Immutable candidate from a prior native pre-HMD measurement and the current request
// (which carries no station). Gates: positive prior seq strictly before positive
// current; same nonzero epoch; same nonzero observed seat tag (equality only, no ABA
// defense); host-attested valid tracked head and valid stick; caller-validated finite
// stick heading (no magic constants). Composition uses the frozen original station:
// CaptureD3D8MountedCameraAnchor, then ComposeD3D8FixedMountedStickCamera with it,
// then ComposeRuntimeHeadWithD3D8Camera once (HMD applied exactly once); the result
// must be rigid. Returns nullopt on failure. Never authorizes publishing.
[[nodiscard]] inline std::optional<MountedPoseCandidate>
BuildD3D8MountedPoseCandidate(
    const D3D8MountedPriorMeasurement& prior,
    const D3D8MountedCurrentRequest& current) noexcept
{
    if (prior.sequence == 0 || current.sequence == 0 ||
        !(prior.sequence < current.sequence))
        return std::nullopt;
    if (prior.epoch == 0 || prior.epoch != current.epoch)
        return std::nullopt;
    if (prior.observedSeatTag == 0 ||
        prior.observedSeatTag != current.observedSeatTag)
        return std::nullopt;
    if (!current.headTracked || !current.stickValid)
        return std::nullopt;
    if (!std::isfinite(current.stickYawRadians) ||
        !std::isfinite(current.stickPitchRadians))
        return std::nullopt;
    const auto anchor = CaptureD3D8MountedCameraAnchor(
        prior.sourceCameraWorld, prior.stationWorld);
    if (!anchor.has_value())
        return std::nullopt;
    const auto stickCamera = ComposeD3D8FixedMountedStickCamera(
        *anchor, prior.stationWorld,
        current.stickYawRadians, current.stickPitchRadians);
    if (!stickCamera.has_value())
        return std::nullopt;
    const auto pose = ComposeRuntimeHeadWithD3D8Camera(
        *stickCamera, current.referenceHead, current.currentHead,
        current.worldUnitsPerMeter);
    if (!pose.has_value() || !IsD3D8MountedCameraPoseRigid(*pose))
        return std::nullopt;
    MountedPoseCandidate candidate{};
    candidate.pose = *pose;
    candidate.capturedStationWorld = prior.stationWorld;
    candidate.epoch = current.epoch;
    candidate.currentSequence = current.sequence;
    candidate.observedSeatTag = current.observedSeatTag;
    return candidate;
}
// Stateless per-setter confirmation: epoch, current sequence, and observed tag must
// match EXACTLY (zero values are rejected); the supplied station is compared to the
// frozen original station via IsD3D8MountedStationWithinReference with caller
// tolerances. This helper confirms ONE setter only; it does NOT accumulate a mismatch
// across setters. The caller must require at least one matching observed setter and
// AND the result over every observed setter (a mismatch is not cured by a later
// match; a missing observation yields no evidence either way). Numerical consistency
// only; does not authorize publishing and cannot detect ABA.
[[nodiscard]] inline bool ConfirmD3D8MountedSetterAgainstCandidate(
    const MountedPoseCandidate& candidate,
    std::uint64_t epoch,
    std::uint64_t sequence,
    std::uint64_t observedSeatTag,
    const Matrix4& currentStationWorld,
    double translationTolerance,
    double rotationToleranceRadians) noexcept
{
    if (epoch == 0 || sequence == 0 || observedSeatTag == 0)
        return false;
    if (epoch != candidate.epoch ||
        sequence != candidate.currentSequence ||
        observedSeatTag != candidate.observedSeatTag)
        return false;
    return IsD3D8MountedStationWithinReference(
        candidate.capturedStationWorld, currentStationWorld,
        translationTolerance, rotationToleranceRadians);
}
} // namespace bfvr::stereo
