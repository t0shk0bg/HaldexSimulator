#include "core/haldexController.hpp"

#include <cmath>
#include <gtest/gtest.h>

class SafetyOverridesTest : public ::testing::Test {
  protected:
    void SetUp() override {
        setupHaldexControl({{DriveMode::NORMAL, HaldexControlConfig{}}});
        setupVehiclePhysics(VehiclePhysicsConfig{});
        filterState = FilterState{};
        finalHaldexOutput = HaldexCommandOutput{};
        processedSignalsLayer = SignalProcessingLayer{};
        stateEstimationLayer = StateEstimationLayer{};
        rawCanInput = CanFrame{};
    }

    static constexpr float dt = 0.010f;
};

// Engaging is instantaneous — the up direction is not rate limited (the actuator pump is the limit).
TEST_F(SafetyOverridesTest, EngageIsInstant) {
    finalHaldexOutput.targetLockPct = 0.0f;
    applyReleaseShaper(80.0f, dt);
    EXPECT_FLOAT_EQ(finalHaldexOutput.targetLockPct, 80.0f);
}

// Off-throttle (no brake) release is rate limited to releaseRateDownPctS (300 %/s → 3% per cycle).
TEST_F(SafetyOverridesTest, ReleaseRateLimitedWhenOffThrottle) {
    finalHaldexOutput.targetLockPct = 100.0f;
    rawCanInput.brakePressure = 0.0f;
    applyReleaseShaper(0.0f, dt);
    EXPECT_NEAR(finalHaldexOutput.targetLockPct, 97.0f, 0.01f);
}

// Under braking (>= brakeAttenuationStartBar) the release is instant — open the coupling fast.
TEST_F(SafetyOverridesTest, ReleaseInstantUnderBraking) {
    finalHaldexOutput.targetLockPct = 100.0f;
    rawCanInput.brakePressure = 30.0f;
    applyReleaseShaper(0.0f, dt);
    EXPECT_FLOAT_EQ(finalHaldexOutput.targetLockPct, 0.0f);
}

// Oversteer makes the release instant (like braking) — the decouple is not rate limited.
TEST_F(SafetyOverridesTest, ReleaseInstantDuringOversteer) {
    finalHaldexOutput.targetLockPct = 100.0f;
    rawCanInput.brakePressure = 0.0f;
    stateEstimationLayer.balanceState = ChassisBalanceState::OVERSTEER;
    applyReleaseShaper(0.0f, dt);
    EXPECT_FLOAT_EQ(finalHaldexOutput.targetLockPct, 0.0f);
}

// ABS active forces full decouple (lock = 0) even with a high traction demand and no brake pressure.
TEST_F(SafetyOverridesTest, AbsForcesFullDecoupleDespiteHighDemand) {
    stateEstimationLayer = StateEstimationLayer{};
    rawCanInput.gear = 1;
    rawCanInput.vehicleSpeedKmh = 20.0f;
    rawCanInput.throttlePct = 80.0f;
    rawCanInput.gearboxInputTorqueNm = 300.0f;
    rawCanInput.brakePressure = 0.0f; // no brake attenuation — only the guard can open the coupling
    rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr = 20.0f;
    rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = 20.0f;
    rawCanInput.absActive = true;

    haldexControllerExecutionTask(dt);
    EXPECT_FLOAT_EQ(finalHaldexOutput.targetLockPct, 0.0f);
}

// kickdown = true → the function returns true regardless of speed
TEST_F(SafetyOverridesTest, KickdownAlwaysTriggersFullLock) {
    rawCanInput.kickdown = true;
    bool result = evaluateLaunchAndKickdown(50.0f, dt);
    EXPECT_TRUE(result);
}

// Regression: kickdown must not re-engage lock during an inter-pulse gap of an ABS event.
// While the holdoff keeps absBrakeEventActive = true, a momentary absActive = false
// (gap between ABS pulses) must keep the decouple guard holding the output at 0, not 100%.
TEST_F(SafetyOverridesTest, KickdownDoesNotBypassAbsHoldoffDuringPulseGap) {
    stateEstimationLayer = StateEstimationLayer{};
    rawCanInput.gear = 2;
    rawCanInput.vehicleSpeedKmh = 50.0f;
    rawCanInput.brakePressure = 60.0f; // hard braking → normal lock fully attenuated
    rawCanInput.kickdown = true;
    // Equal wheel speeds → no reactive slip contribution
    rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr = 50.0f;
    rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = 50.0f;

    // Cycle 1: ABS pulse ON → establishes the brake event (absBrakeEventActive = true)
    rawCanInput.absActive = true;
    haldexControllerExecutionTask(dt);

    // Cycles 2..6: inter-pulse gap (ABS momentarily off) with kickdown held.
    // 5 * 10ms = 50ms < 300ms holdoff → absBrakeEventActive stays true → kickdown stays gated.
    rawCanInput.absActive = false;
    for (int i = 0; i < 5; i++) {
        haldexControllerExecutionTask(dt);
    }

    EXPECT_TRUE(filterState.absBrakeEventActive); // still inside the holdoff window
    EXPECT_FLOAT_EQ(finalHaldexOutput.targetLockPct, 0.0f); // guard holds full decouple, not 100%
}

// The 1.5s launch hold bridges a brief flag dropout — launch stays active across lost cycles
// without any separate flag debounce.
TEST_F(SafetyOverridesTest, LaunchHoldBridgesFlagDropout) {
    processedSignalsLayer.normalizedThrottle = 0.90f;
    processedSignalsLayer.steeringAngleRad = 0.0f;
    rawCanInput.launchControlFlag = true;

    // Activates launch → launchControlHoldTimer = 1.5s
    evaluateLaunchAndKickdown(0.5f, dt);
    EXPECT_TRUE(stateEstimationLayer.launchActive);

    // Flag drops for 5 cycles (50ms); the hold timer keeps launch active without re-arming
    rawCanInput.launchControlFlag = false;
    for (int i = 0; i < 5; i++) {
        evaluateLaunchAndKickdown(0.5f, dt);
    }

    EXPECT_TRUE(stateEstimationLayer.launchActive);
}

// steering > launchSteeringMaxColumnRad (0.52f) → launch does not activate
TEST_F(SafetyOverridesTest, LaunchBlockedWhenSteeringExceedsThreshold) {
    processedSignalsLayer.normalizedThrottle = 0.90f;
    rawCanInput.launchControlFlag = true;

    // Above the threshold — launch must be blocked
    processedSignalsLayer.steeringAngleRad = 0.55f;
    evaluateLaunchAndKickdown(0.5f, dt);
    EXPECT_FALSE(stateEstimationLayer.launchActive);

    // Just below the threshold — launch must activate
    filterState = FilterState{};
    processedSignalsLayer.steeringAngleRad = 0.51f;
    evaluateLaunchAndKickdown(0.5f, dt);
    EXPECT_TRUE(stateEstimationLayer.launchActive);
}

// brakePressure < brakeAttenuationStartBar (15 bar) → attenuation = 0.0
TEST_F(SafetyOverridesTest, BrakeAttenuationZeroBelowStartPressure) {
    rawCanInput.brakePressure = 10.0f;
    EXPECT_FLOAT_EQ(calculateOutputAttenuation(rawCanInput.brakePressure), 0.0f);

    // Exactly at the threshold → (15-15)/45 = 0
    rawCanInput.brakePressure = 15.0f;
    EXPECT_FLOAT_EQ(calculateOutputAttenuation(rawCanInput.brakePressure), 0.0f);

    // Above the threshold → (60-15)/45 = 1.0
    rawCanInput.brakePressure = 60.0f;
    EXPECT_FLOAT_EQ(calculateOutputAttenuation(rawCanInput.brakePressure), 1.0f);
}

// Reverse, no slip, no lateral g → lock must be 0% (no feedforward, no base speed)
TEST_F(SafetyOverridesTest, ZeroLockInReverseNoSlipNoLateral) {
    stateEstimationLayer = StateEstimationLayer{};
    rawCanInput.reverseGear = true;
    rawCanInput.gear = 0;
    rawCanInput.throttlePct = 80.0f;
    rawCanInput.vehicleSpeedKmh = 5.0f;
    rawCanInput.lateralAccelG = 0.0f;
    // All wheels at equal speed = the vehicle speed → no slip
    rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr = 5.0f;
    rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = 5.0f;

    haldexControllerExecutionTask(dt);
    EXPECT_FLOAT_EQ(finalHaldexOutput.targetLockPct, 0.0f);
}

// Reverse + front tires slipping (front >> rear) → reactive lock > 0
TEST_F(SafetyOverridesTest, ReactiveSlipActiveInReverse) {
    stateEstimationLayer = StateEstimationLayer{};
    rawCanInput.reverseGear = true;
    rawCanInput.gear = 0;
    rawCanInput.throttlePct = 60.0f;
    rawCanInput.vehicleSpeedKmh = 8.0f;
    rawCanInput.lateralAccelG = 0.0f;
    // Front spins faster than rear → frontRearSlip > 0.05 m/s (threshold)
    rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr = 12.0f; // km/h
    rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = 8.0f;

    haldexControllerExecutionTask(dt);
    EXPECT_GT(finalHaldexOutput.targetLockPct, 0.0f);
}

// Reverse + lateral g (0.8g) without slip → lateralFeedbackLock active (up to 30%)
TEST_F(SafetyOverridesTest, LateralFeedbackActiveInReverse) {
    stateEstimationLayer = StateEstimationLayer{};
    rawCanInput.reverseGear = true;
    rawCanInput.gear = 0;
    rawCanInput.vehicleSpeedKmh = 10.0f;
    rawCanInput.lateralAccelG = 0.8f; // → lateralFeedbackLock = 30%
    // No slip
    rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr = 10.0f;
    rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = 10.0f;

    haldexControllerExecutionTask(dt);
    EXPECT_GT(finalHaldexOutput.targetLockPct, 0.0f);
}

// Forward mode: reactiveSlipLock does not exceed maxReactiveSlipLockCap (50%)
TEST_F(SafetyOverridesTest, ForwardReactiveCapUnchangedAt50Pct) {
    stateEstimationLayer = StateEstimationLayer{};
    rawCanInput.reverseGear = false;
    rawCanInput.gear = 2;
    rawCanInput.vehicleSpeedKmh = 30.0f;
    // Huge slip: front 50 km/h, rear 30 km/h
    rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr = 50.0f;
    rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = 30.0f;

    haldexControllerExecutionTask(dt);
    EXPECT_LE(stateEstimationLayer.reactiveSlipLock, 50.0f);
}

// Low-speed tight turn: a purely geometric front/rear difference must NOT read as slip
// (compensated below threshold → parking degradation kept), while real spin on top must.
TEST_F(SafetyOverridesTest, GeometricTurnDoesNotBypassParkingButRealSlipDoes) {
    stateEstimationLayer = StateEstimationLayer{};
    rawCanInput.gear = 2;
    rawCanInput.vehicleSpeedKmh = 10.8f; // ~3.0 m/s, inside the low-speed compensation window

    float tireAngle = 0.45f;
    rawCanInput.steeringAngleDeg = tireAngle * 14.5f / degToRad; // column degrees (degToRad from header)
    float rearKmh = 10.8f;
    float frontGeomKmh = rearKmh / std::cos(tireAngle); // pure geometry, perfect grip

    // Scenario A: only the geometric difference (+ sensor noise to keep wheels valid)
    for (int i = 0; i < 60; i++) {
        float n = (i % 2 == 0) ? 0.15f : -0.15f;
        rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr = frontGeomKmh + n;
        rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = rearKmh + n;
        haldexControllerExecutionTask(dt);
    }
    EXPECT_LT(stateEstimationLayer.frontRearSlipMps, activeConfig().slipTriggerThresholdMps);

    // Scenario B: real front spin (+6 km/h ≈ 1.7 m/s) on top of the same geometry
    for (int i = 0; i < 60; i++) {
        float n = (i % 2 == 0) ? 0.15f : -0.15f;
        rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr = frontGeomKmh + 6.0f + n;
        rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = rearKmh + n;
        haldexControllerExecutionTask(dt);
    }
    EXPECT_GT(stateEstimationLayer.frontRearSlipMps, activeConfig().slipTriggerThresholdMps);
}

// Reverse skips the steering/yaw estimator, so its outputs must be cleared rather than left stale
// from a previous forward cycle.
TEST_F(SafetyOverridesTest, ReverseClearsStaleSteeringEstimates) {
    stateEstimationLayer = StateEstimationLayer{};
    stateEstimationLayer.chassisSlipDeviationRadS = -0.2f;
    stateEstimationLayer.steeringRateRadS = 1.5f;

    rawCanInput.reverseGear = true;
    rawCanInput.vehicleSpeedKmh = 18.0f;

    haldexControllerExecutionTask(dt);

    EXPECT_FLOAT_EQ(stateEstimationLayer.chassisSlipDeviationRadS, 0.0f);
    EXPECT_FLOAT_EQ(stateEstimationLayer.steeringRateRadS, 0.0f);
}
