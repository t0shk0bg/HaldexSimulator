#include "core/haldexController.hpp"

#include <cmath>
#include <gtest/gtest.h>

// Steering ratio used to convert the tire angle in the tests into a column angle (config default).
static constexpr float kTestSteeringRatio = 14.5f;

class StateEstimationTest : public ::testing::Test {
  protected:
    void SetUp() override {
        setupHaldexControl({{DriveMode::NORMAL, HaldexControlConfig{}}});
        setupVehiclePhysics(VehiclePhysicsConfig{});
        stateEstimationLayer = StateEstimationLayer{};
        processedSignalsLayer = SignalProcessingLayer{};
        filterState = FilterState{};
        rawCanInput = CanFrame{};
    }
};

// gear = 0 (Neutral) → expected torque is 0 Nm
TEST_F(StateEstimationTest, WheelTorqueZeroInNeutral) {
    rawCanInput.gear = 0;
    rawCanInput.gearboxInputTorqueNm = 300.0f;
    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    EXPECT_FLOAT_EQ(stateEstimationLayer.anticipatedWheelTorqueNm, 0.0f);
}

// gear 1 (output shaft 1, FD 4.059), 400 Nm gearbox input → 400 * 3.562 * 4.059 * 0.91 ≈ 5263 Nm
TEST_F(StateEstimationTest, WheelTorqueGear1At400Nm) {
    rawCanInput.gear = 1;
    rawCanInput.gearboxInputTorqueNm = 400.0f;
    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    EXPECT_NEAR(stateEstimationLayer.anticipatedWheelTorqueNm, 5263.0f, 20.0f);
}

// Per-gear final drive (DQ380/381/500 shaft layout): gear 5 is on shaft 1 (FD 4.059), gear 6 on
// shaft 2 (FD 3.450) — so gear 5 sees the higher final drive.
TEST_F(StateEstimationTest, WheelTorqueUsesPerGearFinalDrive) {
    rawCanInput.gearboxInputTorqueNm = 200.0f;

    rawCanInput.gear = 5;
    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    float g5 = stateEstimationLayer.anticipatedWheelTorqueNm; // 200 * 0.788 * 4.059 * 0.91 ≈ 582

    rawCanInput.gear = 6;
    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    float g6 = stateEstimationLayer.anticipatedWheelTorqueNm; // 200 * 0.761 * 3.450 * 0.91 ≈ 478

    EXPECT_NEAR(g5, 582.1f, 3.0f);
    EXPECT_NEAR(g6, 477.8f, 3.0f);
}

// Invalid engine-torque quality bit → throttle-based fallback drives the estimate (not zero),
// and the gearbox torque is ignored.
TEST_F(StateEstimationTest, WheelTorqueThrottleFallbackWhenInvalid) {
    rawCanInput.gear = 1;
    rawCanInput.gearboxInputTorqueNm = 0.0f;
    rawCanInput.throttlePct = 50.0f;

    rawCanInput.driveTorqueValid = false; // → throttle fallback despite gearbox torque = 0
    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    EXPECT_GT(stateEstimationLayer.anticipatedWheelTorqueNm, 0.0f);

    rawCanInput.driveTorqueValid = true; // → uses gearbox torque (0), throttle ignored
    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    EXPECT_FLOAT_EQ(stateEstimationLayer.anticipatedWheelTorqueNm, 0.0f);
}

// Look-ahead preview above the current gearbox torque pre-charges the proactive estimate.
TEST_F(StateEstimationTest, WheelTorquePreviewPrechargesAboveCurrent) {
    rawCanInput.gear = 1;
    rawCanInput.gearboxInputTorqueNm = 100.0f;

    rawCanInput.gearboxPreviewTorqueNm = 300.0f; // look-ahead higher → pre-charge to 300
    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    float withPreview = stateEstimationLayer.anticipatedWheelTorqueNm;

    rawCanInput.gearboxPreviewTorqueNm = 0.0f; // no preview → uses current 100
    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    float withoutPreview = stateEstimationLayer.anticipatedWheelTorqueNm;

    EXPECT_GT(withPreview, withoutPreview);
}

// V < 0.55 m/s → both slip components are 0 regardless of the wheels
TEST_F(StateEstimationTest, ReactiveSlipZeroAtLowSpeed) {
    processedSignalsLayer.wheelSpeedsMps[0] = 5.0f;
    processedSignalsLayer.wheelSpeedsMps[1] = 5.0f;
    processedSignalsLayer.wheelSpeedsMps[2] = 3.0f;
    processedSignalsLayer.wheelSpeedsMps[3] = 3.0f;
    for (int i = 0; i < 4; i++) {
        processedSignalsLayer.wheelValid[i] = true;
    }

    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, 0.4f);
    EXPECT_FLOAT_EQ(stateEstimationLayer.frontRearSlipMps, 0.0f);
    EXPECT_FLOAT_EQ(stateEstimationLayer.rearOverrunSlipMps, 0.0f);
}

// front > rear → frontRearSlip > 0 and rearOverrun = 0; the reverse gives rearOverrun > 0
TEST_F(StateEstimationTest, ReactiveSlipDirectionality) {
    for (int i = 0; i < 4; i++) {
        processedSignalsLayer.wheelValid[i] = true;
    }

    // Front faster than rear → frontRearSlip > 0
    processedSignalsLayer.wheelSpeedsMps[0] = 5.0f;
    processedSignalsLayer.wheelSpeedsMps[1] = 5.0f;
    processedSignalsLayer.wheelSpeedsMps[2] = 4.0f;
    processedSignalsLayer.wheelSpeedsMps[3] = 4.0f;
    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, 2.0f);
    EXPECT_GT(stateEstimationLayer.frontRearSlipMps, 0.0f);
    EXPECT_FLOAT_EQ(stateEstimationLayer.rearOverrunSlipMps, 0.0f);

    // Rear faster than front → rearOverrunSlip > 0
    processedSignalsLayer.wheelSpeedsMps[0] = 4.0f;
    processedSignalsLayer.wheelSpeedsMps[1] = 4.0f;
    processedSignalsLayer.wheelSpeedsMps[2] = 5.0f;
    processedSignalsLayer.wheelSpeedsMps[3] = 5.0f;
    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, 2.0f);
    EXPECT_FLOAT_EQ(stateEstimationLayer.frontRearSlipMps, 0.0f);
    EXPECT_GT(stateEstimationLayer.rearOverrunSlipMps, 0.0f);
}

// Helper: set all four wheels valid and assign front/rear pair speeds [m/s].
static void setWheels(float front, float rear) {
    for (int i = 0; i < 4; i++) {
        processedSignalsLayer.wheelValid[i] = true;
    }
    processedSignalsLayer.wheelSpeedsMps[0] = front;
    processedSignalsLayer.wheelSpeedsMps[1] = front;
    processedSignalsLayer.wheelSpeedsMps[2] = rear;
    processedSignalsLayer.wheelSpeedsMps[3] = rear;
}

// Pure geometric turn (front = rear / cos δ, perfect grip): compensation removes it → slip ≈ 0.
TEST_F(StateEstimationTest, SlipCompensatedAwayInDryTurn) {
    rawCanInput.escOff = true; // wheelDataConfidence = 1.0, isolate compensation
    float tireAngle = 0.40f;
    processedSignalsLayer.steeringAngleRad = tireAngle * kTestSteeringRatio;
    float rear = 10.0f;
    setWheels(rear / std::cos(tireAngle), rear);
    // kinematicYawConfidence defaults to 1.0 → full geometric compensation
    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, 12.0f);
    EXPECT_NEAR(stateEstimationLayer.frontRearSlipMps, 0.0f, 0.01f);
}

// Real slip on top of the geometry survives compensation.
TEST_F(StateEstimationTest, RealSlipSurvivesCompensation) {
    rawCanInput.escOff = true;
    float tireAngle = 0.40f;
    processedSignalsLayer.steeringAngleRad = tireAngle * kTestSteeringRatio;
    float rear = 10.0f;
    setWheels(rear / std::cos(tireAngle) + 1.0f, rear); // geometry + 1 m/s genuine slip
    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, 12.0f);
    EXPECT_NEAR(stateEstimationLayer.frontRearSlipMps, 1.0f, 0.02f);
}

// Symmetric compensation: a pure geometric turn leaves rearOverrun at exactly 0 too.
TEST_F(StateEstimationTest, RearOverrunZeroInPureGeometricTurn) {
    rawCanInput.escOff = true;
    float tireAngle = 0.40f;
    processedSignalsLayer.steeringAngleRad = tireAngle * kTestSteeringRatio;
    float rear = 10.0f;
    setWheels(rear / std::cos(tireAngle), rear);
    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, 12.0f);
    EXPECT_NEAR(stateEstimationLayer.frontRearSlipMps, 0.0f, 0.01f);
    EXPECT_NEAR(stateEstimationLayer.rearOverrunSlipMps, 0.0f, 0.01f);
}

// Lower confidence fades the geometric subtraction → more residual slip is detected.
TEST_F(StateEstimationTest, B2FadesCompensationUnderUndersteer) {
    rawCanInput.escOff = true;
    float tireAngle = 0.40f;
    processedSignalsLayer.steeringAngleRad = tireAngle * kTestSteeringRatio;
    float rear = 10.0f;
    setWheels(rear / std::cos(tireAngle), rear); // pure geometry

    stateEstimationLayer.kinematicYawConfidence = 1.0f;
    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, 12.0f);
    float slipFull = stateEstimationLayer.frontRearSlipMps;

    stateEstimationLayer.kinematicYawConfidence = 0.5f; // understeer fade
    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, 12.0f);
    float slipFaded = stateEstimationLayer.frontRearSlipMps;

    EXPECT_GT(slipFaded, slipFull + 0.05f);
}

// Opposite-sign yaw (spin/countersteer) drives the signed confidence to the floor → raw fallback.
TEST_F(StateEstimationTest, CompensationFallsBackOnOppositeYaw) {
    processedSignalsLayer.steeringAngleRad = 3.0f; // positive → expected yaw positive
    processedSignalsLayer.yawRateRadS = -0.8f;     // car yaws the other way
    filterState.laggedExpectedYawRadS = 0.5f;      // positive lagged reference
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 15.0f, 0.01f);
    EXPECT_FLOAT_EQ(stateEstimationLayer.kinematicYawConfidence, activeConfig().slipCompYawConfidenceFloor);
}

// Below the chassis-dynamics speed the lagged yaw is frozen → confidence is forced to 1.0.
TEST_F(StateEstimationTest, ConfidenceOneAtLowSpeed) {
    processedSignalsLayer.steeringAngleRad = 3.0f;
    processedSignalsLayer.yawRateRadS = -0.8f; // would yield the floor if it were computed
    filterState.laggedExpectedYawRadS = 0.5f;
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 3.0f, 0.01f); // V < 4.16
    EXPECT_FLOAT_EQ(stateEstimationLayer.kinematicYawConfidence, 1.0f);
}

// Master switch off → legacy raw avgFront - avgRear (geometry NOT removed).
TEST_F(StateEstimationTest, CompensationDisabledIsLegacy) {
    HaldexControlConfig cfg;
    cfg.steeringSlipCompensationEnabled = false;
    setupHaldexControl({{DriveMode::NORMAL, cfg}});

    rawCanInput.escOff = true;
    float tireAngle = 0.40f;
    processedSignalsLayer.steeringAngleRad = tireAngle * kTestSteeringRatio;
    float rear = 10.0f;
    float front = rear / std::cos(tireAngle);
    setWheels(front, rear);
    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, 12.0f);
    EXPECT_NEAR(stateEstimationLayer.frontRearSlipMps, front - rear, 0.02f);
}

// Regression: the raised slipReactiveGain default (14) flows into dynamicSlipGain at zero load.
TEST_F(StateEstimationTest, DynamicSlipGainReflectsRaisedDefault) {
    setWheels(10.0f, 10.0f);
    rawCanInput.longitudinalAccelG = 0.0f; // loadTransferMultiplier = 1.0
    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, 12.0f);
    EXPECT_NEAR(stateEstimationLayer.dynamicSlipGain, 14.0f, 0.01f);
}

// When escOff = true → tireGrip = 1.0 regardless of how much G load there is
TEST_F(StateEstimationTest, TireGripAlways1WhenEscOff) {
    rawCanInput.escOff = true;
    rawCanInput.lateralAccelG = 0.9f;
    rawCanInput.longitudinalAccelG = 0.8f;
    estimateLateralDynamics(rawCanInput, processedSignalsLayer, stateEstimationLayer, 15.0f, 1.0f);
    EXPECT_FLOAT_EQ(stateEstimationLayer.tireGripAvailablePct, 1.0f);
}

// When escOff = false with combined lat + long G → the friction ellipse reduces grip < 1.0
TEST_F(StateEstimationTest, FrictionEllipseReducesGripUnderCombinedLoad) {
    rawCanInput.escOff = false;
    rawCanInput.lateralAccelG = 0.5f;
    rawCanInput.longitudinalAccelG = 0.5f;
    // longN = 0.5/0.95 = 0.526, latN = 0.5/1.05 = 0.476
    // grip = sqrt(1 - 0.526^2 - 0.476^2) = sqrt(0.497) ≈ 0.705
    estimateLateralDynamics(rawCanInput, processedSignalsLayer, stateEstimationLayer, 15.0f, 1.0f);
    EXPECT_LT(stateEstimationLayer.tireGripAvailablePct, 1.0f);
    EXPECT_NEAR(stateEstimationLayer.tireGripAvailablePct, 0.705f, 0.02f);
}

// On trail braking at the limit (0.95G + 1.05G) → tireGripAvailablePct = 0.0 (real physics)
TEST_F(StateEstimationTest, TireGripIsZeroAtExactEllipseLimit) {
    rawCanInput.escOff = false;
    rawCanInput.longitudinalAccelG = 0.95f; // = tireMaxLongG
    rawCanInput.lateralAccelG = 1.05f;      // = tireMaxLateralG
    // longN = 1.0, latN = 1.0 → gripSquared = -1.0 → grip = 0.0
    estimateLateralDynamics(rawCanInput, processedSignalsLayer, stateEstimationLayer, 15.0f, 1.0f);
    EXPECT_FLOAT_EQ(stateEstimationLayer.tireGripAvailablePct, 0.0f);
}

// At the friction limit (ABS active) on a low-grip surface the small achievable g teaches a low μ.
TEST_F(StateEstimationTest, RoadMuDropsAtIceLimit) {
    rawCanInput.absActive = true;
    rawCanInput.longitudinalAccelG = 0.2f; // ice-level deceleration at the limit
    rawCanInput.lateralAccelG = 0.0f;
    for (int i = 0; i < 50; i++) {
        updateRoadMuEstimate(rawCanInput, filterState, 15.0f, 0.01f);
    }
    EXPECT_LT(filterState.roadMuRatio, 0.4f);
    EXPECT_GE(filterState.roadMuRatio, activeConfig().roadMuFloor);
}

// At the limit on dry tarmac the full g keeps the estimate at ~1.0.
TEST_F(StateEstimationTest, RoadMuStaysHighAtDryLimit) {
    rawCanInput.absActive = true;
    rawCanInput.longitudinalAccelG = 0.95f; // dry longitudinal limit
    rawCanInput.lateralAccelG = 0.0f;
    for (int i = 0; i < 50; i++) {
        updateRoadMuEstimate(rawCanInput, filterState, 15.0f, 0.01f);
    }
    EXPECT_NEAR(filterState.roadMuRatio, 1.0f, 0.05f);
}

// Cold + idle (no limit event) → the estimate relaxes down toward the cold ceiling, not full dry.
TEST_F(StateEstimationTest, RoadMuRelaxesToColdCeilingWhenIdle) {
    rawCanInput.ambientTempC = 1.0f; // below the 3 °C cold threshold
    rawCanInput.ambientTempValid = true;
    for (int i = 0; i < 1500; i++) {
        updateRoadMuEstimate(rawCanInput, filterState, 15.0f, 0.01f);
    }
    EXPECT_LT(filterState.roadMuRatio, 0.7f);
    EXPECT_GE(filterState.roadMuRatio, activeConfig().roadMuColdCeiling - 0.01f);
}

// Warm + idle → the estimate stays at full dry grip (ceiling 1.0).
TEST_F(StateEstimationTest, RoadMuStaysDryWhenWarmAndIdle) {
    rawCanInput.ambientTempC = 20.0f;
    for (int i = 0; i < 500; i++) {
        updateRoadMuEstimate(rawCanInput, filterState, 15.0f, 0.01f);
    }
    EXPECT_NEAR(filterState.roadMuRatio, 1.0f, 0.01f);
}

// ASR at a low-grip limit cannot lower the estimate — the ASR/ESC branch only holds/raises it.
TEST_F(StateEstimationTest, RoadMuHeldByAsrDoesNotDropOnSlipperySurface) {
    filterState.roadMuRatio = 0.6f;
    rawCanInput.asrInterventionActive = true;
    rawCanInput.longitudinalAccelG = 0.2f; // wheelspin at a low-grip limit
    rawCanInput.lateralAccelG = 0.0f;
    for (int i = 0; i < 50; i++) {
        updateRoadMuEstimate(rawCanInput, filterState, 15.0f, 0.01f);
    }
    EXPECT_FLOAT_EQ(filterState.roadMuRatio, 0.6f);
}

// ESC shares the ASR max-hold branch — a slippery-corner event holds the estimate the same way.
TEST_F(StateEstimationTest, RoadMuHeldByEscDoesNotDropOnSlipperySurface) {
    filterState.roadMuRatio = 0.6f;
    rawCanInput.escInterventionActive = true;
    rawCanInput.longitudinalAccelG = 0.0f;
    rawCanInput.lateralAccelG = 0.3f; // cornering slide at a low-grip limit
    for (int i = 0; i < 50; i++) {
        updateRoadMuEstimate(rawCanInput, filterState, 15.0f, 0.01f);
    }
    EXPECT_FLOAT_EQ(filterState.roadMuRatio, 0.6f);
}

// A traction/stability event raises a stale-low estimate to the measured grip in one cycle
// (peak-hold), unlike the gradual ABS low-pass.
TEST_F(StateEstimationTest, RoadMuJumpsUpToMeasuredOnAsr) {
    filterState.roadMuRatio = 0.3f;
    rawCanInput.asrInterventionActive = true;
    rawCanInput.longitudinalAccelG = 0.9f; // grip actually available is high
    rawCanInput.lateralAccelG = 0.0f;
    updateRoadMuEstimate(rawCanInput, filterState, 15.0f, 0.01f);
    EXPECT_NEAR(filterState.roadMuRatio, 0.9f / activePhysics().tireMaxLongG, 0.001f);
}

// A lower road-grip ratio reduces tireGripAvailablePct for the same acceleration.
TEST_F(StateEstimationTest, LowRoadMuReducesGripMargin) {
    rawCanInput.escOff = false;
    rawCanInput.lateralAccelG = 0.3f;
    rawCanInput.longitudinalAccelG = 0.0f;

    estimateLateralDynamics(rawCanInput, processedSignalsLayer, stateEstimationLayer, 15.0f, 1.0f);
    float dryGrip = stateEstimationLayer.tireGripAvailablePct;

    estimateLateralDynamics(rawCanInput, processedSignalsLayer, stateEstimationLayer, 15.0f, 0.5f);
    float lowMuGrip = stateEstimationLayer.tireGripAvailablePct;

    EXPECT_LT(lowMuGrip, dryGrip);
}

// reverseGear = true → anticipatedWheelTorqueNm = 0.0, regardless of throttle
TEST_F(StateEstimationTest, WheelTorqueZeroWhenReverseGearSet) {
    rawCanInput.reverseGear = true;
    rawCanInput.gear = 0;
    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    EXPECT_FLOAT_EQ(stateEstimationLayer.anticipatedWheelTorqueNm, 0.0f);
}

// gear > 7 (invalid value) → anticipatedWheelTorqueNm = 0.0 (defensive guard)
TEST_F(StateEstimationTest, WheelTorqueZeroForOutOfBoundsGear) {
    rawCanInput.gear = 8;
    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    EXPECT_FLOAT_EQ(stateEstimationLayer.anticipatedWheelTorqueNm, 0.0f);
}

// Regression test: a mirrored scenario (left vs right) yields the same deviation.
// Before the fix: right ≈ -0.064, left ≈ -1.064 (asymmetry due to a missing abs()).
// After the fix: both ≈ -0.064 (symmetric).
TEST_F(StateEstimationTest, ChassisSlipDeviationIsSymmetricLeftRight) {
    processedSignalsLayer.steeringAngleRad = 0.3f;
    processedSignalsLayer.yawRateRadS = 0.5f;
    filterState.laggedExpectedYawRadS = 0.5f;
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState,
                           stateEstimationLayer, 15.0f, 0.01f);
    float deviationRight = stateEstimationLayer.chassisSlipDeviationRadS;

    stateEstimationLayer = StateEstimationLayer{};
    filterState = FilterState{};
    processedSignalsLayer = SignalProcessingLayer{};

    processedSignalsLayer.steeringAngleRad = -0.3f;
    processedSignalsLayer.yawRateRadS = -0.5f;
    filterState.laggedExpectedYawRadS = -0.5f;
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState,
                           stateEstimationLayer, 15.0f, 0.01f);
    float deviationLeft = stateEstimationLayer.chassisSlipDeviationRadS;

    EXPECT_NEAR(deviationRight, deviationLeft, 0.001f);
}

// Regression: validateChassisResponse must see the CURRENT-cycle oversteer
// (fresh chassisSlipDeviationRadS), not the previous cycle's value.
// Before the fix the deviation was read one cycle late: with a zeroed filterState
// the stale value was 0 (not oversteer), so the slalom branch failed upperBound and
// cornerEntryPredicted came out false. With the fix the fresh oversteer is seen,
// the escOff oversteer branch returns directionOk, and cornerEntryPredicted is true.
TEST_F(StateEstimationTest, OversteerDetectionUsesCurrentCycleDeviation) {
    rawCanInput.escOff = true;
    processedSignalsLayer.steeringAngleRad = 0.3f; // engaged steering → drives the kinematic expected yaw
    rawCanInput.steeringWheelRateDegS = 200.0f;    // fast input (3.5 rad/s) → steeringTrigger + slalom transition
    processedSignalsLayer.yawRateRadS = 0.5f;      // real yaw >> lagged expected → oversteer this cycle
    // filterState starts zeroed → previous-cycle chassisSlipDeviationRadS = 0 (NOT oversteer)
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 15.0f, 0.01f);

    EXPECT_LT(stateEstimationLayer.chassisSlipDeviationRadS, -0.0698f); // sanity: oversteer this cycle
    EXPECT_TRUE(stateEstimationLayer.cornerEntryPredicted);            // would be false on the stale read
}

// Lateral-accel onset catches oversteer the kinematic model cannot see: with no steering input
// the kinematic deviation is gated to 0, yet a high yaw against low lateral grip flags oversteer.
TEST_F(StateEstimationTest, LateralAccelOversteerOnsetTriggersEarly) {
    processedSignalsLayer.steeringAngleRad = 0.0f; // kinematic deviation gated to 0 (no steering reference)
    processedSignalsLayer.yawRateRadS = 0.5f;      // yawing hard
    rawCanInput.lateralAccelG = 0.2f;              // ~1.96 m/s² → gripYaw ≈ 0.13 rad/s at 15 m/s
    rawCanInput.steeringWheelRateDegS = 0.0f;      // not a commanded transient
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 15.0f, 0.01f);

    EXPECT_FALSE(isOversteerActive(stateEstimationLayer.chassisSlipDeviationRadS)); // kinematic sees nothing
    EXPECT_TRUE((stateEstimationLayer.balanceState == ChassisBalanceState::OVERSTEER));                              // onset catches it
    EXPECT_GT(stateEstimationLayer.balanceMagnitudeRadS, 0.0f);
}

// Regression (#7): when the kinematic deviation reads understeer (real yaw lags the steering command)
// but the lateral-accel onset simultaneously flags oversteer (rear running ahead of grip), the single
// balance state must resolve to OVERSTEER — the rear-breakaway evidence wins and lock is released,
// never the old understeer ADD. Both axes can only disagree, never coexist physically.
TEST_F(StateEstimationTest, UndersteerDeviationWithOnsetResolvesToOversteer) {
    processedSignalsLayer.steeringAngleRad = 1.1f; // large steering → high kinematic expected yaw
    processedSignalsLayer.yawRateRadS = 0.30f;     // real yaw sits below the steering command (understeer kinematically)
    rawCanInput.lateralAccelG = 0.20f;             // gripYaw ≈ 0.13 rad/s at 15 m/s → real yaw runs ahead of grip (onset)
    rawCanInput.steeringWheelRateDegS = 0.0f;      // not a commanded transient

    for (int i = 0; i < 100; i++) { // settle the lagged expected yaw toward the steady command
        estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 15.0f, 0.01f);
    }

    EXPECT_GT(stateEstimationLayer.chassisSlipDeviationRadS, activeConfig().balanceUndersteerThresholdRadS); // kinematic understeer precondition
    EXPECT_EQ(stateEstimationLayer.balanceState, ChassisBalanceState::OVERSTEER);                            // onset wins, no understeer ADD
    EXPECT_GT(stateEstimationLayer.balanceMagnitudeRadS, 0.0f);
}

// A fast steering sweep (above the slalom threshold) is a commanded transient — onset is suppressed.
TEST_F(StateEstimationTest, OversteerOnsetSuppressedDuringFastSteering) {
    processedSignalsLayer.steeringAngleRad = 0.0f;
    processedSignalsLayer.yawRateRadS = 0.5f;
    rawCanInput.lateralAccelG = 0.2f;
    rawCanInput.steeringWheelRateDegS = 300.0f; // 5.2 rad/s > slalom 2.0 → suppressed
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 15.0f, 0.01f);

    EXPECT_FALSE((stateEstimationLayer.balanceState == ChassisBalanceState::OVERSTEER));
}

// Steady-state identity a_y = V·yaw → sideslip rate ≈ 0, no onset.
TEST_F(StateEstimationTest, SideslipRateNearZeroInSteadyState) {
    processedSignalsLayer.steeringAngleRad = 0.0f;
    processedSignalsLayer.yawRateRadS = 0.3f;
    rawCanInput.lateralAccelG = (15.0f * 0.3f) / 9.80665f; // a_y = V·yaw = 4.5 m/s²
    rawCanInput.steeringWheelRateDegS = 0.0f;
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 15.0f, 0.01f);

    EXPECT_NEAR(stateEstimationLayer.sideslipRateRadS, 0.0f, 0.01f);
    EXPECT_FALSE((stateEstimationLayer.balanceState == ChassisBalanceState::OVERSTEER));
}

// On a rough road with ESC on, the bump-noisy lateral accel onset is suppressed (a false release
// would otherwise engage). Same scenario as LateralAccelOversteerOnsetTriggersEarly.
TEST_F(StateEstimationTest, OversteerOnsetSuppressedOnRoughRoadWithEscOn) {
    processedSignalsLayer.steeringAngleRad = 0.0f;
    processedSignalsLayer.yawRateRadS = 0.5f;
    rawCanInput.lateralAccelG = 0.2f;
    rawCanInput.steeringWheelRateDegS = 0.0f;
    rawCanInput.roughRoadDetected = true;
    rawCanInput.roughRoadValid = true;
    rawCanInput.escOff = false;
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 15.0f, 0.01f);

    EXPECT_FALSE((stateEstimationLayer.balanceState == ChassisBalanceState::OVERSTEER)); // onset gated by the rough-road flag
}

// With ESC off the release is disabled anyway, so the early onset is kept even on a rough road.
TEST_F(StateEstimationTest, OversteerOnsetKeptOnRoughRoadWithEscOff) {
    processedSignalsLayer.steeringAngleRad = 0.0f;
    processedSignalsLayer.yawRateRadS = 0.5f;
    rawCanInput.lateralAccelG = 0.2f;
    rawCanInput.steeringWheelRateDegS = 0.0f;
    rawCanInput.roughRoadDetected = true;
    rawCanInput.roughRoadValid = true;
    rawCanInput.escOff = true;
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 15.0f, 0.01f);

    EXPECT_TRUE((stateEstimationLayer.balanceState == ChassisBalanceState::OVERSTEER)); // onset preserved for the driver
}

// An invalid rough-road quality bit must not suppress the onset (no disabling on invalid data).
TEST_F(StateEstimationTest, OversteerOnsetKeptWhenRoughRoadInvalid) {
    processedSignalsLayer.steeringAngleRad = 0.0f;
    processedSignalsLayer.yawRateRadS = 0.5f;
    rawCanInput.lateralAccelG = 0.2f;
    rawCanInput.steeringWheelRateDegS = 0.0f;
    rawCanInput.roughRoadDetected = true;
    rawCanInput.roughRoadValid = false; // QBit invalid → flag ignored
    rawCanInput.escOff = false;
    estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 15.0f, 0.01f);

    EXPECT_TRUE((stateEstimationLayer.balanceState == ChassisBalanceState::OVERSTEER));
}

// Set up a physically consistent steady-state corner (so expected == real for the corrected
// 1/(1+k·V²) model) and settle the lagged-yaw filter. The steering is derived from the same
// understeer model, so a correct controller converges chassisSlipDeviation to ~0.
static void settleSteadyCorner(float V, float latG, int cycles) {
    float realYaw = (latG * 9.80665f) / V; // steady state: a_y = V·r
    float sf = activePhysics().understeerGradient / (9.80665f * activePhysics().wheelbase);
    float rKin = realYaw * (1.0f + sf * V * V); // invert r_ss = r_kin / (1 + k·V²)
    float tireAngle = rKin * activePhysics().wheelbase / V;
    float steerCol = tireAngle * activeConfig().steeringRatio;

    processedSignalsLayer.steeringAngleRad = steerCol;
    processedSignalsLayer.yawRateRadS = realYaw;
    rawCanInput.lateralAccelG = latG;
    rawCanInput.longitudinalAccelG = 0.0f;
    rawCanInput.steeringWheelRateDegS = 0.0f;
    for (int i = 0; i < cycles; i++) {
        estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, V, 0.01f);
    }
}

// Regression: at high speed a steady corner must NOT read as oversteer. The old quadratic yawGain
// collapsed to the 0.1 floor at 120 km/h (expected ≈ 0.02 vs real ≈ 0.18 → deviation ≈ −0.156 →
// false oversteer + lock release). The 1/(1+k·V²) model tracks the real yaw → deviation ≈ 0.
TEST_F(StateEstimationTest, NoFalseOversteerInHighSpeedSteadyCorner) {
    settleSteadyCorner(33.333f, 0.6f, 80); // 120 km/h, 0.6 g
    EXPECT_NEAR(stateEstimationLayer.chassisSlipDeviationRadS, 0.0f, 0.01f);
    EXPECT_FALSE((stateEstimationLayer.balanceState == ChassisBalanceState::OVERSTEER));
}

// Regression: at mid speed a steady corner must NOT read as understeer. The old yawGain overshot
// to ~1.29 at 40 km/h (expected ≈ 0.46 vs real ≈ 0.35 → deviation ≈ +0.112 > understeer threshold →
// false lock add). The corrected model tracks the real yaw → deviation ≈ 0, below the threshold.
TEST_F(StateEstimationTest, NoFalseUndersteerInMidSpeedSteadyCorner) {
    settleSteadyCorner(11.111f, 0.4f, 80); // 40 km/h, 0.4 g
    EXPECT_NEAR(stateEstimationLayer.chassisSlipDeviationRadS, 0.0f, 0.02f);
    EXPECT_LT(stateEstimationLayer.chassisSlipDeviationRadS, activeConfig().balanceUndersteerThresholdRadS);
}

// The kinematic deviation is gated to 0 above kKinematicModelMaxSpeedMps (50 m/s), where r_kin
// amplifies any steering-zero error; below the gate the same steering/yaw mismatch is kept.
TEST_F(StateEstimationTest, KinematicDeviationGatedAboveMaxSpeed) {
    processedSignalsLayer.steeringAngleRad = 0.5f; // engaged steering
    processedSignalsLayer.yawRateRadS = 0.1f;      // deliberately mismatched real yaw
    rawCanInput.steeringWheelRateDegS = 0.0f;

    for (int i = 0; i < 80; i++) {
        estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 52.0f, 0.01f);
    }
    EXPECT_FLOAT_EQ(stateEstimationLayer.chassisSlipDeviationRadS, 0.0f); // above gate → forced 0

    filterState = FilterState{};
    stateEstimationLayer = StateEstimationLayer{};
    for (int i = 0; i < 80; i++) {
        estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, 49.0f, 0.01f);
    }
    EXPECT_GT(std::abs(stateEstimationLayer.chassisSlipDeviationRadS), 0.05f); // below gate → kept
}
