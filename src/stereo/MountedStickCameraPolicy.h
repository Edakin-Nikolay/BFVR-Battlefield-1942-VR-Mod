#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace bfvr::stereo
{

// Future opt-in VR comfort prototype (NOT wired to runtime). Pure state + step:
// integrates a small yaw/pitch camera-heading offset from the RIGHT stick only,
// for an occupied stationary mounted station that a future host has proven
// stationary. No allocations, world transforms, hooks, logging, settings, or
// Quick Menu. All timing is caller-supplied int64 nanoseconds; the caller owns
// monotonicity. anchorValid is a gate, never proof the station is stationary.

struct MountedStickCameraLimits
{
    float deadzone = 0.0F;                     // normalized [0,1): |stick| below this holds heading (no recenter)
    float yawRateRadPerSec = 0.0F;             // >0: max yaw speed at full stick
    float pitchRateRadPerSec = 0.0F;           // >0: max pitch speed at full stick
    float yawLimitRad = 0.0F;                  // >0: absolute |yaw offset| clamp
    float pitchLimitRad = 0.0F;                // >0: absolute |pitch offset| clamp
    std::int64_t maxIntegrationIntervalNs = 0; // >0: longer gaps rebaseline, no catch-up
};

[[nodiscard]] inline bool IsValidMountedStickCameraLimits(
    const MountedStickCameraLimits& limits) noexcept
{
    return std::isfinite(limits.deadzone) && limits.deadzone >= 0.0F &&
        limits.deadzone < 1.0F &&
        std::isfinite(limits.yawRateRadPerSec) && limits.yawRateRadPerSec > 0.0F &&
        std::isfinite(limits.pitchRateRadPerSec) && limits.pitchRateRadPerSec > 0.0F &&
        std::isfinite(limits.yawLimitRad) && limits.yawLimitRad > 0.0F &&
        std::isfinite(limits.pitchLimitRad) && limits.pitchLimitRad > 0.0F &&
        limits.maxIntegrationIntervalNs > 0;
}

struct MountedStickCameraInput
{
    std::uint64_t operatorToggleCounter = 0; // 0 = none; strictly increasing from caller. Any higher value is ONE latest request.
    std::uint64_t seatGeneration = 0;        // observed seat generation (not identity); 0 = no seat
    bool anchorValid = false;                 // future-host stationary-anchor proof (gate, not guarantee)
    bool tracking = false;                     // tracked-input availability
    bool stickValid = false;                   // false = absent / stale-focus sample (distinct from neutral 0,0)
    std::uint64_t requestSequence = 0;        // per-sample request sequence; only fresh-increasing samples integrate
    std::int64_t predictedTimeNs = 0;         // positive monotonic predicted time (ns)
    float stickX = 0.0F;                      // normalized right-stick X, host-oriented (+ = right = yaw+)
    float stickY = 0.0F;                      // normalized right-stick Y, host-oriented (+ = up = pitch+)
};

struct MountedStickCameraState
{
    // Default construction = a NEW transport epoch: operator edge high water is 0.
    // To clear within an existing epoch you MUST zero every field except
    // lastOperatorToggle, otherwise a consumed edge is lost and replays.
    bool active = false;                       // disabled by default; never auto re-enables
    std::uint64_t lastOperatorToggle = 0;      // consumed operator edge high water; repeated value never replays
    std::uint64_t lastSeatGeneration = 0;      // seat generation from the PREVIOUS update (0 = none seen)
    std::uint64_t requestSequenceHighWater = 0;// consumed sequence; persists across tracking loss
    std::int64_t lastIntegratedTimeNs = 0;     // time of last integrated sample (baseline)
    bool baselineReady = false;                // integration readiness, independent of the high water
    float yawOffsetRad = 0.0F;                 // accumulated yaw offset (radians)
    float pitchOffsetRad = 0.0F;               // accumulated pitch offset (radians)
};

struct MountedStickCameraOutput
{
    bool active = false;
    float yawOffsetRad = 0.0F;
    float pitchOffsetRad = 0.0F;
    bool sampleIntegrated = false;   // a fresh valid sample advanced the integral this step
    bool trackingSuspended = false;  // active but integration held (tracking/input loss)
    bool operatorEdgeConsumed = false; // a fresh toggle counter was consumed this step
};

[[nodiscard]] inline MountedStickCameraOutput StepMountedStickCameraPolicy(
    MountedStickCameraState& state,
    const MountedStickCameraInput& input,
    const MountedStickCameraLimits& limits) noexcept
{
    MountedStickCameraOutput out = {};
    out.active = state.active;
    const bool limitsValid = IsValidMountedStickCameraLimits(limits);

    // 1. Consume the operator counter exactly once as one latest request.
    const bool freshEdge = input.operatorToggleCounter > state.lastOperatorToggle;
    if (freshEdge)
    {
        state.lastOperatorToggle = input.operatorToggleCounter;
        out.operatorEdgeConsumed = true;
    }

    // 2. Record this update's seat generation (even 0) for the NEXT step's check.
    const std::uint64_t prevSeatGeneration = state.lastSeatGeneration;
    state.lastSeatGeneration = input.seatGeneration;

    // 3. Mutually exclusive deactivate/clear, then RETURN (never fall through).
    const bool seatChanged = input.seatGeneration != 0 && prevSeatGeneration != 0 &&
        input.seatGeneration != prevSeatGeneration;
    const bool seatMissing = prevSeatGeneration != 0 && input.seatGeneration == 0;
    if (seatChanged || seatMissing || !input.anchorValid || !limitsValid ||
        (state.active && freshEdge))
    {
        state.active = false;
        state.yawOffsetRad = 0.0F;
        state.pitchOffsetRad = 0.0F;
        state.baselineReady = false;
        state.requestSequenceHighWater = 0;
        state.lastIntegratedTimeNs = 0;
        out.active = false;
        return out; // consumed edge preserved; no auto re-enable
    }

    // 4. Activation (inactive + fresh edge). Requires the SAME nonzero generation
    //    as the previous update, valid anchor/tracking/limits, and a baselined
    //    (positive seq/time, finite axes, AND stickValid) sample. Refuses safely
    //    otherwise: the edge is consumed with no enable (first seat, reentry after a
    //    missing sample, invalid environment, or stickValid unset all consume the
    //    edge without enabling). Activation does NO integration and returns before
    //    the integration block; the accepted positive valid request/time is stored
    //    with baselineReady=true, so the first subsequent valid newer sample with a
    //    bounded dt integrates directly.
    if (!state.active && freshEdge)
    {
        const bool baselineValid = input.requestSequence > 0 &&
            input.predictedTimeNs > 0 &&
            std::isfinite(input.stickX) && std::isfinite(input.stickY) &&
            std::fabs(input.stickX) <= 1.0F && std::fabs(input.stickY) <= 1.0F;
        const bool sameSeat = input.seatGeneration != 0 &&
            input.seatGeneration == prevSeatGeneration;
        if (sameSeat && input.anchorValid && input.tracking && limitsValid &&
            baselineValid && input.stickValid)
        {
            state.active = true;
            state.baselineReady = true;
            state.requestSequenceHighWater = input.requestSequence;
            state.lastIntegratedTimeNs = input.predictedTimeNs;
            out.active = true;
        }
        return out; // inactive here means edge consumed, no enable
    }

    // 5. Integration for an already-active step (activation above already returned).
    if (state.active)
    {
        out.active = true;
        const bool sampleInvalid = !input.tracking || !input.stickValid ||
            !std::isfinite(input.stickX) || !std::isfinite(input.stickY) ||
            std::fabs(input.stickX) > 1.0F || std::fabs(input.stickY) > 1.0F ||
            input.predictedTimeNs <= 0;
        if (sampleInvalid)
        {
            state.baselineReady = false; // invalidate even on duplicate/out-of-order
            out.trackingSuspended = true;
        }
        const bool freshSeq = input.requestSequence > state.requestSequenceHighWater;
        if (freshSeq)
        {
            state.requestSequenceHighWater = input.requestSequence; // consume, never replay
            const bool timeAdvancing = input.predictedTimeNs > state.lastIntegratedTimeNs;
            if (sampleInvalid || !timeAdvancing)
            {
                state.baselineReady = false; // no catch-up, no timestamp advance
            }
            else
            {
                const std::int64_t dtNs = input.predictedTimeNs - state.lastIntegratedTimeNs;
                if (!state.baselineReady || dtNs > limits.maxIntegrationIntervalNs)
                {
                    state.baselineReady = true;
                    state.lastIntegratedTimeNs = input.predictedTimeNs; // rebaseline, no integration
                }
                else
                {
                    const double dtSec = static_cast<double>(dtNs) * 1e-9;
                    const double exX = std::fabs(input.stickX) < limits.deadzone
                        ? 0.0 : static_cast<double>(input.stickX);
                    const double exY = std::fabs(input.stickY) < limits.deadzone
                        ? 0.0 : static_cast<double>(input.stickY);
                    const double dy = exX * static_cast<double>(limits.yawRateRadPerSec) * dtSec;
                    const double dp = exY * static_cast<double>(limits.pitchRateRadPerSec) * dtSec;
                    if (std::isfinite(dy) && std::isfinite(dp))
                    {
                        const double ny = std::clamp(
                            static_cast<double>(state.yawOffsetRad) + dy,
                            -static_cast<double>(limits.yawLimitRad),
                            static_cast<double>(limits.yawLimitRad));
                        const double np = std::clamp(
                            static_cast<double>(state.pitchOffsetRad) + dp,
                            -static_cast<double>(limits.pitchLimitRad),
                            static_cast<double>(limits.pitchLimitRad));
                        state.yawOffsetRad = static_cast<float>(ny);
                        state.pitchOffsetRad = static_cast<float>(np);
                        out.sampleIntegrated = true;
                    }
                    state.lastIntegratedTimeNs = input.predictedTimeNs;
                }
            }
        }
    }

    out.yawOffsetRad = state.yawOffsetRad;
    out.pitchOffsetRad = state.pitchOffsetRad;
    return out;
}

} // namespace bfvr::stereo
