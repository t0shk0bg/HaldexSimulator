#pragma once
// ============================================================================
// SYSTEM REVISION: V1.1.0
// ============================================================================

#include "calibration.hpp"
#include "canFrame.hpp"
#include "configs/controllerConfig.hpp"
#include "configs/physicsConfig.hpp"
#include "controllerState.hpp"

#include <algorithm>
#include <cmath>

// ----------------------------------------------------------------------------
// Controller global state
// ----------------------------------------------------------------------------
extern DriveMode driveMode;
extern CanFrame rawCanInput;
extern SignalProcessingLayer processedSignalsLayer;
extern StateEstimationLayer stateEstimationLayer;
extern FilterState filterState;
extern HaldexCommandOutput finalHaldexOutput;

// ----------------------------------------------------------------------------
// Inline helpers
// ----------------------------------------------------------------------------
inline float clamp(float value, float minVal, float maxVal) {
    return (value < minVal) ? minVal : ((value > maxVal) ? maxVal : value);
}

// Degrees → radians conversion factor.
constexpr float degToRad = 0.0174532925f;

// Radians → degrees conversion factor.
constexpr float radToDeg = 57.29578f;

// km/h → m/s conversion factor.
constexpr float kmhToMps = 0.277777778f;

// m/s → km/h conversion factor.
constexpr float mpsToKmh = 3.6f;

// ----------------------------------------------------------------------------
// Drive mode selection
// ----------------------------------------------------------------------------
void updateDriveModeFromCan(const CanFrame& input);

// ----------------------------------------------------------------------------
// Signal processing
// ----------------------------------------------------------------------------
void processSignalsFiltered(const CanFrame& input, SignalProcessingLayer& processed, float dt);

// ----------------------------------------------------------------------------
// Dynamic state estimation
// ----------------------------------------------------------------------------
void estimateSteeringAndYaw(const CanFrame& input, const SignalProcessingLayer& processed, FilterState& fState, StateEstimationLayer& state, float V, float dt);
void estimateWheelTorque(const CanFrame& input, StateEstimationLayer& state);
void estimateReactiveSlip(const CanFrame& input, const SignalProcessingLayer& processed, StateEstimationLayer& state, float vehicleSpeedMps);
void updateRoadMuEstimate(const CanFrame& input, FilterState& fState, float V, float dt);
void estimateLateralDynamics(const CanFrame& input, const SignalProcessingLayer& processed, StateEstimationLayer& state, float vehicleSpeedMps, float roadMuRatio);

// ----------------------------------------------------------------------------
// Lock calculation
// ----------------------------------------------------------------------------
inline bool isOversteerActive(float slipDeviationRadS) {
    return slipDeviationRadS < activeConfig().balanceOversteerThresholdRadS;
}

float calculateBaseSpeedLock(float speedMps);
float calculateFeedforwardTorqueLock(float wheelTorqueNm);
float calculateLateralChassisBalanceAdjustment(ChassisBalanceState balanceState, float balanceMagnitudeRadS, bool escOff, float rearOverrunSlipMps, float escConfirm);
float calculateParkingDegradation(float V, float steeringAngleRad);
float calculateOutputAttenuation(float brakePressureBar);
float calculatePredictiveLocks(float V);

// ----------------------------------------------------------------------------
// Safety limits and output stage
// ----------------------------------------------------------------------------
void updateAbsDecoupleGuard(float safeDt);
void applyReleaseShaper(float rawTargetLock, float safeDt);
bool evaluateLaunchAndKickdown(float V, float safeDt);

// ----------------------------------------------------------------------------
// Main loop
// ----------------------------------------------------------------------------
float prepareCycleMetrics(float dtSeconds, float& safeDt, float& normalAttenuation);
void haldexControllerExecutionTask(float dtSeconds);
