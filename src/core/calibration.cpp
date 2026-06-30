#include "calibration.hpp"
#include "haldexController.hpp"

#include <algorithm>

// ----------------------------------------------------------------------------
// Calibration storage — file-local, written only by the setup functions below
// ----------------------------------------------------------------------------
struct HaldexCalibration {
    HaldexControlConfig configs[static_cast<int>(DriveMode::COUNT)];
};

static HaldexCalibration calib;
static VehiclePhysicsConfig physConfig;
static CalibrationHealth calibHealth;

const HaldexControlConfig& activeConfig() {
    return calib.configs[static_cast<int>(driveMode)];
}

const VehiclePhysicsConfig& activePhysics() {
    return physConfig;
}

const CalibrationHealth& calibrationHealth() {
    return calibHealth;
}

// ----------------------------------------------------------------------------
// Init-time plausibility checks (repair offending fields to their defaults)
// ----------------------------------------------------------------------------
static bool repairNonPositive(float& value, float defaultValue) {
    if (value <= 0.0f) {
        value = defaultValue;
        return false;
    }

    return true;
}

static bool repairNegative(float& value, float defaultValue) {
    if (value < 0.0f) {
        value = defaultValue;
        return false;
    }

    return true;
}

static bool repairOutsideRange(float& value, float lo, float hi, float defaultValue) {
    if (value < lo || value > hi) {
        value = defaultValue;
        return false;
    }

    return true;
}

static bool validateControlConfig(HaldexControlConfig& cfg) {
    const HaldexControlConfig def{};
    bool ok = true;

    // Positive divisors.
    if (!repairNonPositive(cfg.steeringRatio, def.steeringRatio)) {
        ok = false;
    }

    if (!repairNonPositive(cfg.brakeAttenuationRangeBar, def.brakeAttenuationRangeBar)) {
        ok = false;
    }

    if (!repairNonPositive(cfg.baseLockHighSpeedCutMps, def.baseLockHighSpeedCutMps)) {
        ok = false;
    }
    
    if (!repairNonPositive(cfg.steeringReductionLowSpeedThreshold, def.steeringReductionLowSpeedThreshold)) {
        ok = false;
    }

    // Parking reduction band must be positive (full reduction beyond the deactivation angle).
    if (cfg.steeringReductionMaxAngleRad <= cfg.parkingDeactivationAngleRad) {
        cfg.steeringReductionMaxAngleRad = def.steeringReductionMaxAngleRad;
        cfg.parkingDeactivationAngleRad = def.parkingDeactivationAngleRad;
        ok = false;
    }

    // Lock outputs within [0, 100] %.
    if (!repairOutsideRange(cfg.maxFeedforwardLockCap, 0.0f, 100.0f, def.maxFeedforwardLockCap)) {
        ok = false;
    }

    if (!repairOutsideRange(cfg.maxLateralDynamicLockCap, 0.0f, 100.0f, def.maxLateralDynamicLockCap)) {
        ok = false;
    }

    if (!repairOutsideRange(cfg.maxReactiveSlipLockCap, 0.0f, 100.0f, def.maxReactiveSlipLockCap)) {
        ok = false;
    }

    if (!repairOutsideRange(cfg.maxReverseReactiveSlipLockCap, 0.0f, 100.0f, def.maxReverseReactiveSlipLockCap)) {
        ok = false;
    }

    if (!repairOutsideRange(cfg.balanceUndersteerMaxLock, 0.0f, 100.0f, def.balanceUndersteerMaxLock)) {
        ok = false;
    }

    if (!repairOutsideRange(cfg.balanceOversteerMaxRelease, 0.0f, 100.0f, def.balanceOversteerMaxRelease)) {
        ok = false;
    }

    if (!repairOutsideRange(cfg.cornerEntryLockBoost, 0.0f, 100.0f, def.cornerEntryLockBoost)) {
        ok = false;
    }

    // Non-negative gains.
    if (!repairNegative(cfg.throttleProactiveGain, def.throttleProactiveGain)) {
        ok = false;
    }

    if (!repairNegative(cfg.slipReactiveGain, def.slipReactiveGain)) {
        ok = false;
    }

    if (!repairNegative(cfg.chassisBalanceGain, def.chassisBalanceGain)) {
        ok = false;
    }

    if (!repairNegative(cfg.steeringTriggerSpeedSlope, def.steeringTriggerSpeedSlope)) {
        ok = false;
    }

    if (!repairNegative(cfg.steeringTriggerRateMinRadS, def.steeringTriggerRateMinRadS)) {
        ok = false;
    }

    if (!repairNegative(cfg.launchMaxSpeedMps, def.launchMaxSpeedMps)) {
        ok = false;
    }

    // Corner-entry trigger band must be positive (max above the floor).
    if (cfg.steeringTriggerRateMaxRadS <= cfg.steeringTriggerRateMinRadS) {
        cfg.steeringTriggerRateMaxRadS = def.steeringTriggerRateMaxRadS;
        cfg.steeringTriggerRateMinRadS = def.steeringTriggerRateMinRadS;
        ok = false;
    }

    // Lateral feedforward reference must be a positive divisor; its max lock within [0, 100] %.
    if (!repairNonPositive(cfg.lateralFeedbackRefG, def.lateralFeedbackRefG)) {
        ok = false;
    }

    if (!repairOutsideRange(cfg.lateralFeedbackMaxLock, 0.0f, 100.0f, def.lateralFeedbackMaxLock)) {
        ok = false;
    }

    // Launch throttle within [0, 1].
    if (!repairOutsideRange(cfg.launchMinThrottle, 0.0f, 1.0f, def.launchMinThrottle)) {
        ok = false;
    }

    return ok;
}

static bool validatePhysicsConfig(VehiclePhysicsConfig& cfg) {
    const VehiclePhysicsConfig def{};
    bool ok = true;

    // Positive divisors and scales.
    if (!repairNonPositive(cfg.wheelbase, def.wheelbase)) {
        ok = false;
    }

    if (!repairNonPositive(cfg.tireMaxLateralG, def.tireMaxLateralG)) {
        ok = false;
    }

    if (!repairNonPositive(cfg.tireMaxLongG, def.tireMaxLongG)) {
        ok = false;
    }

    if (!repairNonPositive(cfg.engineMaxTorque, def.engineMaxTorque)) {
        ok = false;
    }

    // Efficiency within (0, 1].
    if (cfg.drivetrainEfficiency <= 0.0f || cfg.drivetrainEfficiency > 1.0f) {
        cfg.drivetrainEfficiency = def.drivetrainEfficiency;
        ok = false;
    }

    // Per-gear ratios positive (index 0 = reverse, 1-7 = forward).
    for (int g = 0; g <= 7; g++) {
        if (cfg.gears[g].ratio <= 0.0f || cfg.gears[g].finalDrive <= 0.0f) {
            cfg.gears[g] = def.gears[g];
            ok = false;
        }
    }

    // Non-negative load-transfer coefficients.
    if (!repairNegative(cfg.yawLoadTransferGain, def.yawLoadTransferGain)) {
        ok = false;
    }

    if (!repairNegative(cfg.slipLoadTransferGain, def.slipLoadTransferGain)) {
        ok = false;
    }

    return ok;
}

void setupHaldexControl(std::initializer_list<DriveModeConfig> configsList) {
    const int maxCount = static_cast<int>(DriveMode::COUNT);

    for (int i = 0; i < maxCount; i++) {
        calib.configs[i] = HaldexControlConfig{};
    }

    calibHealth.controlConfigValid = true;

    for (const auto& entry : configsList) {
        const int index = static_cast<int>(entry.mode);

        if (index < 0 || index >= maxCount) {
            calibHealth.controlConfigValid = false;
            continue;
        }

        calib.configs[index] = entry.config;
    }

    for (int i = 0; i < maxCount; i++) {
        if (!validateControlConfig(calib.configs[i])) {
            calibHealth.controlConfigValid = false;
        }
    }
}

void setupVehiclePhysics(const VehiclePhysicsConfig& newPhysCfg) {
    physConfig = newPhysCfg;
    calibHealth.physicsConfigValid = validatePhysicsConfig(physConfig);
    float maxOverallRatio = 0.0f;

    for (int gear = 1; gear <= 7; gear++) {
        const GearDrive& gd = physConfig.gears[gear];
        maxOverallRatio = std::max(maxOverallRatio, gd.ratio * gd.finalDrive);
    }

    physConfig.maxWheelTorque = physConfig.engineMaxTorque * maxOverallRatio * physConfig.drivetrainEfficiency;
}
