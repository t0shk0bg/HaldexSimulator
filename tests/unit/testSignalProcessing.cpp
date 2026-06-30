#include "core/haldexController.hpp"

#include <gtest/gtest.h>

class SignalProcessingTest : public ::testing::Test {
  protected:
    void SetUp() override {
        setupHaldexControl({{DriveMode::NORMAL, HaldexControlConfig{}}});
        setupVehiclePhysics(VehiclePhysicsConfig{});
        processedSignalsLayer = SignalProcessingLayer{};
        filterState = FilterState{};
        rawCanInput = CanFrame{};
    }

    static constexpr float dt = 0.010f;
};

// Settle the speed filter at ~11.11 m/s (40 km/h) with all four wheels matching.
static void warmupAtSpeed() {
    rawCanInput.vehicleSpeedKmh = 40.0f;
    rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr =
        rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = 40.0f;
    for (int i = 0; i < 30; i++) {
        processSignalsFiltered(rawCanInput, processedSignalsLayer, 0.010f);
    }
}

// A sensor-healthy wheel reading far above the ESP reference is real wheelspin, not a fault,
// so it stays valid — single-wheel slip is never masked.
TEST_F(SignalProcessingTest, HighOutlierStaysValidAsWheelspin) {
    warmupAtSpeed();
    // FL spins to 70 km/h (~19.4 m/s) while the reference holds 40 km/h (~11.1 m/s)
    rawCanInput.wheelSpeedFl = 70.0f;
    processSignalsFiltered(rawCanInput, processedSignalsLayer, dt);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[0]);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[1]);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[2]);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[3]);
}

// Pulse quality bit low → that wheel is invalid; the rest stay valid.
TEST_F(SignalProcessingTest, UnhealthySensorInvalidatesSingleWheel) {
    warmupAtSpeed();
    rawCanInput.wheelSensorHealthy[3] = false;
    processSignalsFiltered(rawCanInput, processedSignalsLayer, dt);
    EXPECT_FALSE(processedSignalsLayer.wheelValid[3]);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[0]);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[1]);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[2]);
}

// Stale wheel-speed frame (alive/rolling counter not advancing) invalidates all wheels.
TEST_F(SignalProcessingTest, StaleFrameInvalidatesAllWheels) {
    warmupAtSpeed();
    rawCanInput.wheelDataFresh = false;
    processSignalsFiltered(rawCanInput, processedSignalsLayer, dt);
    for (int i = 0; i < 4; i++) {
        EXPECT_FALSE(processedSignalsLayer.wheelValid[i]);
    }
}

// A wheel reading well below the ESP reference (locked) is dropped from the averaging.
TEST_F(SignalProcessingTest, LockedWheelBelowReferenceExcluded) {
    warmupAtSpeed();
    // RR drops to 10 km/h (~2.8 m/s); reference ~11.1 m/s, margin 4 → below 7.1 → excluded
    rawCanInput.wheelSpeedRr = 10.0f;
    processSignalsFiltered(rawCanInput, processedSignalsLayer, dt);
    EXPECT_FALSE(processedSignalsLayer.wheelValid[3]);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[0]);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[1]);
    EXPECT_TRUE(processedSignalsLayer.wheelValid[2]);
}

// throttlePct / 100 → normalizedThrottle, clamp [0.0, 1.0]
TEST_F(SignalProcessingTest, ThrottleNormalizationClampsTo0_1) {
    rawCanInput.vehicleSpeedKmh = 40.0f;
    rawCanInput.wheelSpeedFl = rawCanInput.wheelSpeedFr =
        rawCanInput.wheelSpeedRl = rawCanInput.wheelSpeedRr = 40.0f;

    rawCanInput.throttlePct = 50.0f;
    processSignalsFiltered(rawCanInput, processedSignalsLayer, dt);
    EXPECT_NEAR(processedSignalsLayer.normalizedThrottle, 0.5f, 0.001f);

    rawCanInput.throttlePct = 150.0f;
    processSignalsFiltered(rawCanInput, processedSignalsLayer, dt);
    EXPECT_FLOAT_EQ(processedSignalsLayer.normalizedThrottle, 1.0f);

    rawCanInput.throttlePct = -10.0f;
    processSignalsFiltered(rawCanInput, processedSignalsLayer, dt);
    EXPECT_FLOAT_EQ(processedSignalsLayer.normalizedThrottle, 0.0f);
}
