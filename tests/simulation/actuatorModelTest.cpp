#include "core/haldexController.hpp"
#include "sim/haldexActuatorModel.hpp"
#include "sim/haldexSimRig.hpp"

#include <gtest/gtest.h>

class ActuatorModelTest : public ::testing::Test {
  protected:
    void SetUp() override {
        setupHaldexControl({{DriveMode::NORMAL, HaldexControlConfig{}}});
        setupVehiclePhysics(VehiclePhysicsConfig{});
        processedSignalsLayer = SignalProcessingLayer{};
        stateEstimationLayer = StateEstimationLayer{};
        filterState = FilterState{};
        finalHaldexOutput = HaldexCommandOutput{};
        rawCanInput = CanFrame{};
        haldexActuatorModel = HaldexActuatorModel{};
        haldexActuatorState = HaldexActuatorState{};
    }

    static constexpr float dt = 0.010f;

    // Drive a steady engaged-lock scenario through the rig for the given cycles.
    void runEngagedScenario(int cycles) {
        rawCanInput.gear = 1;
        rawCanInput.vehicleSpeedKmh = 20.0f;
        rawCanInput.throttlePct = 80.0f;
        rawCanInput.gearboxInputTorqueNm = 300.0f;
        rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr = 20.0f;
        rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = 20.0f;
        for (int i = 0; i < cycles; i++) {
            runHaldexSimCycle(dt);
        }
    }
};

// --- Actuator model in isolation ---

// Engaging rises toward the demand but only partway in one step (first-order lag, engage tau).
TEST_F(ActuatorModelTest, EngageRisesPartwayTowardDemand) {
    haldexActuatorState.achievedLockPct = 0.0f;
    float out = simulateHaldexActuator(100.0f, dt);
    // alpha = 0.010 / (0.12 + 0.010) = 0.0769 → ~7.69%
    EXPECT_NEAR(out, 7.69f, 0.1f);
}

// Releasing falls toward the demand with the faster release tau.
TEST_F(ActuatorModelTest, ReleaseFallsPartwayTowardDemand) {
    haldexActuatorState.achievedLockPct = 100.0f;
    float out = simulateHaldexActuator(0.0f, dt);
    // alpha = 0.010 / (0.06 + 0.010) = 0.1429 → 100 - 14.29 = 85.71%
    EXPECT_NEAR(out, 85.71f, 0.1f);
}

// Asymmetry: for the same step magnitude and dt, release covers more ground than engage.
TEST_F(ActuatorModelTest, ReleaseIsFasterThanEngage) {
    haldexActuatorState.achievedLockPct = 0.0f;
    simulateHaldexActuator(50.0f, dt);
    float engageStep = haldexActuatorState.achievedLockPct - 0.0f;

    haldexActuatorState.achievedLockPct = 100.0f;
    simulateHaldexActuator(50.0f, dt);
    float releaseStep = 100.0f - haldexActuatorState.achievedLockPct;

    EXPECT_GT(releaseStep, engageStep);
}

// Held demand: the actuator converges to it over time.
TEST_F(ActuatorModelTest, SettlesToSteadyDemand) {
    haldexActuatorState.achievedLockPct = 0.0f;
    for (int i = 0; i < 200; i++) {
        simulateHaldexActuator(80.0f, dt);
    }
    EXPECT_NEAR(haldexActuatorState.achievedLockPct, 80.0f, 0.5f);
}

// --- Rig: controller demand fed through the actuator plant ---

// On the first step the achieved lock lags the controller demand (the pump cannot follow instantly).
TEST_F(ActuatorModelTest, RigAchievedLagsControllerDemand) {
    runEngagedScenario(1);
    EXPECT_GT(finalHaldexOutput.targetLockPct, 0.0f);
    EXPECT_GT(haldexActuatorState.achievedLockPct, 0.0f);
    EXPECT_LT(haldexActuatorState.achievedLockPct, finalHaldexOutput.targetLockPct);
}

// Over time the achieved lock converges to the steady controller demand.
TEST_F(ActuatorModelTest, RigAchievedConvergesToDemand) {
    runEngagedScenario(200);
    EXPECT_NEAR(haldexActuatorState.achievedLockPct, finalHaldexOutput.targetLockPct, 1.0f);
}

// End to end: engage, then ABS forces the demand to 0 and the pump releases the coupling toward 0.
TEST_F(ActuatorModelTest, RigReleasesCouplingUnderAbs) {
    runEngagedScenario(150);
    EXPECT_GT(haldexActuatorState.achievedLockPct, 10.0f); // coupling engaged before ABS

    rawCanInput.absActive = true;
    rawCanInput.throttlePct = 0.0f;
    float achieved = 0.0f;
    for (int i = 0; i < 150; i++) {
        achieved = runHaldexSimCycle(dt);
    }

    EXPECT_FLOAT_EQ(finalHaldexOutput.targetLockPct, 0.0f); // controller demands full decouple
    EXPECT_NEAR(achieved, 0.0f, 1.0f);                      // pump released the coupling
}
