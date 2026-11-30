#include "stereo/OffHandWeaponSteeringMath.h"

#include <algorithm>
#include <cmath>

namespace bfvr::stereo
{

namespace
{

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

Matrix4 Multiply(
    const Matrix4& left,
    const Matrix4& right) noexcept
{
    Matrix4 result = {};
    for (std::size_t row = 0; row < 4; ++row)
    {
        for (std::size_t column = 0; column < 4; ++column)
        {
            for (std::size_t inner = 0; inner < 4; ++inner)
            {
                result.values[row][column] +=
                    left.values[row][inner] *
                    right.values[inner][column];
            }
        }
    }
    return result;
}

struct Direction
{
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
};

float Dot(
    const Direction& left,
    const Direction& right) noexcept
{
    return left.x * right.x +
        left.y * right.y +
        left.z * right.z;
}

float Length(const Direction& value) noexcept
{
    return std::sqrt(Dot(value, value));
}

Direction Cross(
    const Direction& left,
    const Direction& right) noexcept
{
    return {
        left.y * right.z - left.z * right.y,
        left.z * right.x - left.x * right.z,
        left.x * right.y - left.y * right.x};
}

bool Normalize(
    Direction& direction,
    const float minimumLength) noexcept
{
    const float lengthSquared = Dot(direction, direction);
    if (!std::isfinite(lengthSquared) ||
        lengthSquared < minimumLength * minimumLength)
    {
        return false;
    }
    const float inverseLength =
        1.0F / std::sqrt(lengthSquared);
    direction.x *= inverseLength;
    direction.y *= inverseLength;
    direction.z *= inverseLength;
    return std::isfinite(direction.x) &&
        std::isfinite(direction.y) &&
        std::isfinite(direction.z);
}

Matrix4 MakeRowVectorAxisRotation(
    const Direction& axis,
    const float angleRadians) noexcept
{
    const float sine = std::sin(angleRadians);
    const float cosine = std::cos(angleRadians);
    const float oneMinusCosine = 1.0F - cosine;
    const float x = axis.x;
    const float y = axis.y;
    const float z = axis.z;

    Matrix4 result = {};
    result.values[0][0] = cosine + x * x * oneMinusCosine;
    result.values[0][1] = x * y * oneMinusCosine + z * sine;
    result.values[0][2] = x * z * oneMinusCosine - y * sine;
    result.values[1][0] = y * x * oneMinusCosine - z * sine;
    result.values[1][1] = cosine + y * y * oneMinusCosine;
    result.values[1][2] = y * z * oneMinusCosine + x * sine;
    result.values[2][0] = z * x * oneMinusCosine + y * sine;
    result.values[2][1] = z * y * oneMinusCosine - x * sine;
    result.values[2][2] = cosine + z * z * oneMinusCosine;
    result.values[3][3] = 1.0F;
    return result;
}

std::array<float, 3> PointInGunFrame(const Matrix4& point, const Matrix4& gun) noexcept
{
    const Direction delta = {point.values[3][0] - gun.values[3][0],
        point.values[3][1] - gun.values[3][1], point.values[3][2] - gun.values[3][2]};
    std::array<float, 3> local = {};
    for (std::size_t i = 0; i < local.size(); ++i)
        local[i] = Dot(delta, {gun.values[i][0], gun.values[i][1], gun.values[i][2]});
    return local;
}

Matrix4 SupportPointWorld(const std::array<float, 3>& local, const Matrix4& gun) noexcept
{
    Matrix4 point = gun;
    for (std::size_t i = 0; i < local.size(); ++i)
        for (std::size_t j = 0; j < local.size(); ++j)
            point.values[3][i] += local[j] * gun.values[j][i];
    return point;
}

} // namespace

std::optional<OffHandWeaponSteeringResult>
ComputeBoundedOffHandWeaponSteering(
    const Matrix4& controllerGunWorld,
    const Matrix4& predictedSupportWorld,
    const Matrix4& trackedLeftHandWorld,
    const float maximumSwingRadians,
    const float worldUnitsPerMetre) noexcept
{
    constexpr float kPi = 3.14159265358979323846F;
    constexpr float kMinimumSupportSpanMetres = 0.05F;
    constexpr float kFullSteeringSpanMetres = 0.18F;
    constexpr float kDirectionEpsilon = 0.000001F;
    // A support hand almost opposite the authored support direction makes the
    // minimal rotation axis numerically unstable and can flip the weapon up or
    // down. Fade steering out in this band and reject the far side entirely.
    constexpr float kFadeStartRadians = 2.0943951023931953F; // 120 deg
    constexpr float kRejectRadians = 2.6179938779914944F;    // 150 deg
    if (!IsFinite(controllerGunWorld) ||
        !IsFinite(predictedSupportWorld) ||
        !IsFinite(trackedLeftHandWorld) ||
        !std::isfinite(maximumSwingRadians) ||
        maximumSwingRadians < 0.0F ||
        maximumSwingRadians > kPi ||
        !std::isfinite(worldUnitsPerMetre) ||
        worldUnitsPerMetre <= 0.0F)
    {
        return std::nullopt;
    }

    const float pivotX = controllerGunWorld.values[3][0];
    const float pivotY = controllerGunWorld.values[3][1];
    const float pivotZ = controllerGunWorld.values[3][2];
    Direction authored = {
        predictedSupportWorld.values[3][0] - pivotX,
        predictedSupportWorld.values[3][1] - pivotY,
        predictedSupportWorld.values[3][2] - pivotZ};
    Direction tracked = {
        trackedLeftHandWorld.values[3][0] - pivotX,
        trackedLeftHandWorld.values[3][1] - pivotY,
        trackedLeftHandWorld.values[3][2] - pivotZ};
    const float minimumSpan =
        kMinimumSupportSpanMetres * worldUnitsPerMetre;
    const float authoredSpan = Length(authored);
    const float trackedSpan = Length(tracked);
    if (authoredSpan < minimumSpan || trackedSpan < minimumSpan)
    {
        return std::nullopt;
    }
    if (!Normalize(authored, minimumSpan) ||
        !Normalize(tracked, minimumSpan))
    {
        return std::nullopt;
    }

    // Hands close to the right-grip pivot turn a small positional error into a
    // large angular one. Fade steering out below a full support span so the
    // two-hand grip stays stable instead of amplifying micro-motion; a normal
    // foregrip span keeps the full directional response.
    const float spanMetres =
        std::min(authoredSpan, trackedSpan) / worldUnitsPerMetre;
    const float spanWeight = std::clamp(
        (spanMetres - kMinimumSupportSpanMetres) /
            (kFullSteeringSpanMetres - kMinimumSupportSpanMetres),
        0.0F,
        1.0F);

    const float cosine =
        std::clamp(Dot(authored, tracked), -1.0F, 1.0F);
    Direction axis = Cross(authored, tracked);
    // A dot product near one loses precision. The cross product keeps a
    // neutral grab neutral instead of producing a spurious sub-degree swing.
    const float requestedAngle = std::atan2(Length(axis), cosine);
    if (!std::isfinite(requestedAngle))
    {
        return std::nullopt;
    }
    // Near-opposite support directions make the minimal rotation axis
    // unstable. Rather than fading the applied angle back toward zero (which
    // reverses the correction as the hand moves further), cap the swing at the
    // fade-start angle so the response is monotonic, and reject beyond the
    // reject angle fail-closed. Span attenuation stays continuous.
    if (requestedAngle >= kRejectRadians)
    {
        return std::nullopt;
    }
    const float cappedAngle =
        std::min(requestedAngle, kFadeStartRadians);
    const float appliedAngle =
        std::min(cappedAngle * spanWeight, maximumSwingRadians);
    if (appliedAngle <= kDirectionEpsilon)
    {
        return OffHandWeaponSteeringResult{
            controllerGunWorld,
            requestedAngle,
            0.0F};
    }

    if (!Normalize(axis, kDirectionEpsilon))
    {
        if (cosine > 0.0F)
        {
            return std::nullopt;
        }

        // At exactly 180 degrees the minimal axis is mathematically
        // ambiguous. Choose a stable perpendicular from the current gun basis
        // instead of dropping steering or allowing the capped axis to flip.
        const Direction gunBasis[] = {
            {controllerGunWorld.values[0][0],
             controllerGunWorld.values[0][1],
             controllerGunWorld.values[0][2]},
            {controllerGunWorld.values[1][0],
             controllerGunWorld.values[1][1],
             controllerGunWorld.values[1][2]},
            {controllerGunWorld.values[2][0],
             controllerGunWorld.values[2][1],
             controllerGunWorld.values[2][2]}};
        bool foundAxis = false;
        for (const Direction& basis : gunBasis)
        {
            axis = Cross(authored, basis);
            if (Normalize(axis, kDirectionEpsilon))
            {
                foundAxis = true;
                break;
            }
        }
        if (!foundAxis)
        {
            return std::nullopt;
        }
    }
    const Matrix4 swing =
        MakeRowVectorAxisRotation(axis, appliedAngle);
    Matrix4 result = Multiply(controllerGunWorld, swing);
    // Rotation is about the right-grip pivot, not the world origin.
    result.values[3][0] = pivotX;
    result.values[3][1] = pivotY;
    result.values[3][2] = pivotZ;
    result.values[3][3] = controllerGunWorld.values[3][3];
    return IsFinite(result)
        ? std::optional<OffHandWeaponSteeringResult>(
              OffHandWeaponSteeringResult{
                  result,
                  requestedAngle,
                  appliedAngle})
        : std::nullopt;
}

std::optional<OffHandWeaponSteeringResult> UpdateRelativeOffHandSteering(
    RelativeOffHandSteeringState& state, const double timeSeconds, const bool held,
    const Matrix4& gunWorld, Matrix4& predictedSupportWorld,
    const Matrix4& trackedSupportWorld, const float maximumSwingRadians,
    const float worldUnitsPerMetre) noexcept
{
    constexpr double kReleaseSeconds = 0.12;
    if (!std::isfinite(timeSeconds) || timeSeconds <= 0.0 || !IsFinite(gunWorld) ||
        !IsFinite(predictedSupportWorld) || !IsFinite(trackedSupportWorld) ||
        !std::isfinite(worldUnitsPerMetre) || worldUnitsPerMetre <= 0.0F)
    {
        state = {};
        return std::nullopt;
    }
    // Do not carry a correction across a tracking/callback discontinuity.
    if (timeSeconds < state.lastTime || timeSeconds - state.lastTime > kReleaseSeconds)
        state = {};
    state.lastTime = timeSeconds;
    if (!held && state.active && !state.releasing)
    {
        state.releaseTime = timeSeconds;
        state.releasing = true;
    }
    if (state.releasing && (state.lastAngle <= 0.0F ||
            timeSeconds - state.releaseTime >= kReleaseSeconds))
        state = {.lastTime = timeSeconds};
    if (!state.active && !held)
        return std::nullopt;

    const auto trackedLocal = PointInGunFrame(trackedSupportWorld, gunWorld);
    const auto authoredLocal = PointInGunFrame(predictedSupportWorld, gunWorld);
    if (!state.active)
    {
        Direction neutral = {trackedLocal[0], trackedLocal[1], trackedLocal[2]};
        if (!Normalize(neutral, 0.05F * worldUnitsPerMetre))
            return std::nullopt;
        state.neutralLocal = {neutral.x, neutral.y, neutral.z};
        state.active = true;
    }
    const float span = Length({authoredLocal[0], authoredLocal[1], authoredLocal[2]});
    const auto neutralPoint = SupportPointWorld({state.neutralLocal[0] * span,
        state.neutralLocal[1] * span, state.neutralLocal[2] * span}, gunWorld);
    if (state.releasing)
    {
        const float t = static_cast<float>((timeSeconds - state.releaseTime) / kReleaseSeconds);
        const float remaining = 1.0F - t * t * (3.0F - 2.0F * t);
        return ComputeBoundedOffHandWeaponSteering(gunWorld, neutralPoint,
            SupportPointWorld(state.lastTrackedLocal, gunWorld),
            std::min(maximumSwingRadians, state.lastAngle * remaining), worldUnitsPerMetre);
    }

    auto result = ComputeBoundedOffHandWeaponSteering(gunWorld, neutralPoint,
        trackedSupportWorld, maximumSwingRadians, worldUnitsPerMetre);
    if (result)
    {
        state.lastTrackedLocal = trackedLocal;
        state.lastAngle = result->appliedSwingRadians;
        predictedSupportWorld = neutralPoint;
    }
    else
    {
        state.lastAngle = 0.0F;
    }
    return result;
}

} // namespace bfvr::stereo
