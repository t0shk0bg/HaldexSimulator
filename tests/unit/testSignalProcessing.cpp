#include "core/haldexController.hpp"

#include <gtest/gtest.h>

class SignalProcessingTest : public ::testing::Test {
  protected:
    void SetUp() override {
        setupHaldexControl({HaldexControlConfig{}});
        setupVehiclePhysics(VehiclePhysicsConfig{});
        processedSignalsLayer = SignalProcessingLayer{};
        filterState = FilterState{};
        rawCanInput = CanInputLayer{};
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

// Low-pass effect: the steering rate filter output < raw rate (step input)
TEST_F(SignalProcessingTest, SteeringRateFilterSmoothsOutput) {
    // Raw rate = 90 deg (1.5708 rad) / 0.010 s = 157.08 rad/s
    // alpha = dt / (tau + dt) = 0.010 / 0.030 = 0.333 → filtered = 52.4 rad/s < 157.08
    float angleRad = 90.0f * 0.0174532925f;
    float filteredRate = calculateFilteredSteeringRate(angleRad, filterState, dt);
    EXPECT_LT(std::abs(filteredRate), 157.08f);
    EXPECT_GT(std::abs(filteredRate), 0.0f);
}

// Yaw acceleration = filtered (current - previous) / dt.
// A step in yaw rate yields a positive accel, smoothed below the raw derivative.
// Also locks in that previousYawRateRadS is now consumed (no longer a dead field).
TEST_F(SignalProcessingTest, YawAccelFilterSmoothsOutput) {
    // previousYawRateRadS starts at 0 → raw accel = (0.5 - 0) / 0.010 = 50 rad/s²
    // alpha = dt / (tau + dt) = 0.010 / 0.022 = 0.4545 → filtered = 22.7 rad/s² < 50
    float yawRateRadS = 0.5f;
    float filteredAccel = calculateFilteredYawAccel(yawRateRadS, filterState, dt);
    EXPECT_GT(filteredAccel, 0.0f);
    EXPECT_LT(filteredAccel, 50.0f);
    // The previous-yaw snapshot must now hold the consumed value
    EXPECT_FLOAT_EQ(filterState.previousYawRateRadS, yawRateRadS);
}

// A constant yaw rate (no change between cycles) drives the filtered accel toward 0
TEST_F(SignalProcessingTest, YawAccelDecaysToZeroAtConstantYaw) {
    // Prime the filter with a step, then hold the yaw rate constant
    calculateFilteredYawAccel(0.5f, filterState, dt);
    float last = 1e9f;
    for (int i = 0; i < 50; i++) {
        last = calculateFilteredYawAccel(0.5f, filterState, dt);
    }
    EXPECT_NEAR(last, 0.0f, 0.01f);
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
