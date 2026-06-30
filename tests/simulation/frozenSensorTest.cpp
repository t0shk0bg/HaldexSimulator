#include "core/haldexController.hpp"

#include <gtest/gtest.h>

static void resetControllerState() {
    processedSignalsLayer = SignalProcessingLayer{};
    stateEstimationLayer = StateEstimationLayer{};
    filterState = FilterState{};
    finalHaldexOutput = HaldexCommandOutput{};
}

class FrozenSensorTest : public ::testing::Test {
  protected:
    void SetUp() override {
        setupHaldexControl({{DriveMode::NORMAL, HaldexControlConfig{}}});
        setupVehiclePhysics(VehiclePhysicsConfig{});
        resetControllerState();

        rawCanInput = CanFrame{};
        rawCanInput.vehicleSpeedKmh = 40.0f;
        rawCanInput.wheelSpeedFl = 40.0f;
        rawCanInput.wheelSpeedFr = 40.0f;
        rawCanInput.wheelSpeedRl = 40.0f;
        rawCanInput.wheelSpeedRr = 40.0f;
        rawCanInput.throttlePct = 30.0f;
        rawCanInput.gear = 2;
    }

    static constexpr float dt = 0.010f;

    void run(int cycles) {
        for (int i = 0; i < cycles; i++) {
            haldexControllerExecutionTask(dt);
        }
    }
};

// A failed RR sensor is reported by its pulse quality bit → the wheel is dropped immediately,
// with no software debounce period.
TEST_F(FrozenSensorTest, RRWheelFlaggedWhenSensorUnhealthy) {
    run(5);
    rawCanInput.wheelSensorHealthy[3] = false;
    run(1);
    EXPECT_FALSE(processedSignalsLayer.wheelValid[3]);
}

// One unhealthy wheel drops wheelDataConfidence via the sensor penalty (0.425 per wheel).
TEST_F(FrozenSensorTest, ConfidenceDropsBelow58PctOnOneBadWheel) {
    rawCanInput.wheelSensorHealthy[3] = false;
    run(5);
    EXPECT_LE(stateEstimationLayer.wheelDataConfidence, 0.58f);
}

// The healthy wheels stay valid while RR is flagged bad — no noise injection needed,
// since a constant speed is no longer mistaken for a frozen sensor.
TEST_F(FrozenSensorTest, FrontWheelsRemainValidWhenRRBad) {
    rawCanInput.wheelSensorHealthy[3] = false;
    run(5);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[0]);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[1]);
}

// With RR excluded, the rear average rests on RL only — equal axle speeds give ~zero slip.
TEST_F(FrozenSensorTest, SlipNearZeroWhenRRExcluded) {
    rawCanInput.wheelSensorHealthy[3] = false;
    run(30);
    EXPECT_NEAR(stateEstimationLayer.frontRearSlipMps, 0.0f, 0.5f);
}
