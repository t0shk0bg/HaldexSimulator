#include "core/haldexController.hpp"

#include <gtest/gtest.h>

class CalibrationValidationTest : public ::testing::Test {
  protected:
    void SetUp() override {
        // Known-good baseline: both health flags start true.
        setupHaldexControl({{DriveMode::NORMAL, HaldexControlConfig{}}});
        setupVehiclePhysics(VehiclePhysicsConfig{});
    }
};

// Default configs are plausible → both flags valid.
TEST_F(CalibrationValidationTest, DefaultConfigsAreValid) {
    EXPECT_TRUE(calibrationHealth().controlConfigValid);
    EXPECT_TRUE(calibrationHealth().physicsConfigValid);
}

// Non-positive divisor (steeringRatio) → flagged and repaired to default.
TEST_F(CalibrationValidationTest, NonPositiveSteeringRatioRepaired) {
    HaldexControlConfig cfg;
    cfg.steeringRatio = -1.0f;
    setupHaldexControl({{DriveMode::NORMAL, cfg}});

    EXPECT_FALSE(calibrationHealth().controlConfigValid);
    EXPECT_FLOAT_EQ(activeConfig().steeringRatio, HaldexControlConfig{}.steeringRatio);
}

// Inverted parking band (deactivation >= max) → flagged and both angles reset.
TEST_F(CalibrationValidationTest, InvertedParkingBandRepaired) {
    HaldexControlConfig cfg;
    cfg.parkingDeactivationAngleRad = 0.60f;
    cfg.steeringReductionMaxAngleRad = 0.50f;
    setupHaldexControl({{DriveMode::NORMAL, cfg}});

    EXPECT_FALSE(calibrationHealth().controlConfigValid);
    EXPECT_GT(activeConfig().steeringReductionMaxAngleRad, activeConfig().parkingDeactivationAngleRad);
}

// Lock cap above 100% → flagged and reset to default.
TEST_F(CalibrationValidationTest, OutOfRangeCapRepaired) {
    HaldexControlConfig cfg;
    cfg.maxFeedforwardLockCap = 150.0f;
    setupHaldexControl({{DriveMode::NORMAL, cfg}});

    EXPECT_FALSE(calibrationHealth().controlConfigValid);
    EXPECT_FLOAT_EQ(activeConfig().maxFeedforwardLockCap, HaldexControlConfig{}.maxFeedforwardLockCap);
}

// Negative gain → flagged and reset to default.
TEST_F(CalibrationValidationTest, NegativeGainRepaired) {
    HaldexControlConfig cfg;
    cfg.chassisBalanceGain = -2.0f;
    setupHaldexControl({{DriveMode::NORMAL, cfg}});

    EXPECT_FALSE(calibrationHealth().controlConfigValid);
    EXPECT_FLOAT_EQ(activeConfig().chassisBalanceGain, HaldexControlConfig{}.chassisBalanceGain);
}

// A custom but plausible config stays valid and is preserved untouched.
TEST_F(CalibrationValidationTest, ValidCustomConfigPreserved) {
    HaldexControlConfig cfg;
    cfg.throttleProactiveGain = 45.0f;
    cfg.maxFeedforwardLockCap = 70.0f;
    setupHaldexControl({{DriveMode::NORMAL, cfg}});

    EXPECT_TRUE(calibrationHealth().controlConfigValid);
    EXPECT_FLOAT_EQ(activeConfig().throttleProactiveGain, 45.0f);
    EXPECT_FLOAT_EQ(activeConfig().maxFeedforwardLockCap, 70.0f);
}

// Only one drive mode supplied → the unspecified mode falls back to a valid default.
TEST_F(CalibrationValidationTest, MissingModeFallsBackToDefault) {
    HaldexControlConfig sport;
    sport.throttleProactiveGain = 45.0f;
    setupHaldexControl({{DriveMode::SPORT, sport}});

    EXPECT_TRUE(calibrationHealth().controlConfigValid);
}

// An out-of-range drive-mode key is ignored and flags the calibration.
TEST_F(CalibrationValidationTest, InvalidDriveModeKeyFlagged) {
    setupHaldexControl({{DriveMode::COUNT, HaldexControlConfig{}}});

    EXPECT_FALSE(calibrationHealth().controlConfigValid);
}

// Non-positive wheelbase → physics flagged and repaired.
TEST_F(CalibrationValidationTest, NonPositiveWheelbaseRepaired) {
    VehiclePhysicsConfig phys;
    phys.wheelbase = 0.0f;
    setupVehiclePhysics(phys);

    EXPECT_FALSE(calibrationHealth().physicsConfigValid);
    EXPECT_FLOAT_EQ(activePhysics().wheelbase, VehiclePhysicsConfig{}.wheelbase);
}

// Non-positive tire grip limit (a divisor) → physics flagged and repaired.
TEST_F(CalibrationValidationTest, NonPositiveTireGripRepaired) {
    VehiclePhysicsConfig phys;
    phys.tireMaxLateralG = 0.0f;
    setupVehiclePhysics(phys);

    EXPECT_FALSE(calibrationHealth().physicsConfigValid);
    EXPECT_FLOAT_EQ(activePhysics().tireMaxLateralG, VehiclePhysicsConfig{}.tireMaxLateralG);
}

// Efficiency outside (0, 1] → physics flagged and repaired.
TEST_F(CalibrationValidationTest, OutOfRangeEfficiencyRepaired) {
    VehiclePhysicsConfig phys;
    phys.drivetrainEfficiency = 1.4f;
    setupVehiclePhysics(phys);

    EXPECT_FALSE(calibrationHealth().physicsConfigValid);
    EXPECT_FLOAT_EQ(activePhysics().drivetrainEfficiency, VehiclePhysicsConfig{}.drivetrainEfficiency);
}

// Non-positive lateral feedforward reference (a divisor) → flagged and repaired.
TEST_F(CalibrationValidationTest, NonPositiveLateralFeedbackRefRepaired) {
    HaldexControlConfig cfg;
    cfg.lateralFeedbackRefG = 0.0f;
    setupHaldexControl({{DriveMode::NORMAL, cfg}});

    EXPECT_FALSE(calibrationHealth().controlConfigValid);
    EXPECT_FLOAT_EQ(activeConfig().lateralFeedbackRefG, HaldexControlConfig{}.lateralFeedbackRefG);
}

// Inverted corner-entry trigger band (max <= min) → flagged and both rates reset.
TEST_F(CalibrationValidationTest, InvertedSteeringTriggerBandRepaired) {
    HaldexControlConfig cfg;
    cfg.steeringTriggerRateMaxRadS = 1.0f;
    cfg.steeringTriggerRateMinRadS = 1.5f;
    setupHaldexControl({{DriveMode::NORMAL, cfg}});

    EXPECT_FALSE(calibrationHealth().controlConfigValid);
    EXPECT_GT(activeConfig().steeringTriggerRateMaxRadS, activeConfig().steeringTriggerRateMinRadS);
}

// Launch throttle outside [0, 1] → flagged and repaired.
TEST_F(CalibrationValidationTest, OutOfRangeLaunchThrottleRepaired) {
    HaldexControlConfig cfg;
    cfg.launchMinThrottle = 1.3f;
    setupHaldexControl({{DriveMode::NORMAL, cfg}});

    EXPECT_FALSE(calibrationHealth().controlConfigValid);
    EXPECT_FLOAT_EQ(activeConfig().launchMinThrottle, HaldexControlConfig{}.launchMinThrottle);
}

// Negative load-transfer coefficient → physics flagged and repaired.
TEST_F(CalibrationValidationTest, NegativeLoadTransferGainRepaired) {
    VehiclePhysicsConfig phys;
    phys.slipLoadTransferGain = -0.5f;
    setupVehiclePhysics(phys);

    EXPECT_FALSE(calibrationHealth().physicsConfigValid);
    EXPECT_FLOAT_EQ(activePhysics().slipLoadTransferGain, VehiclePhysicsConfig{}.slipLoadTransferGain);
}
