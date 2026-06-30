#pragma once

#include "configs/controllerConfig.hpp"
#include "configs/physicsConfig.hpp"

#include <initializer_list>

enum class DriveMode : int {
    NORMAL = 0,
    SPORT = 1,
    COUNT // array sizing only, not a valid mode
};

// Keyed setup entry: the drive mode a config applies to, paired with that config.
struct DriveModeConfig {
    DriveMode mode;
    HaldexControlConfig config;
};

// Init-time calibration plausibility status (set by the setup functions, read-only after init).
struct CalibrationHealth {
    // All drive-mode control configs passed their invariant checks.
    bool controlConfigValid = true;

    // The physics config passed its invariant checks.
    bool physicsConfigValid = true;
};

// ----------------------------------------------------------------------------
// Calibration access (storage is private to calibration.cpp; read-only after init)
// ----------------------------------------------------------------------------
const HaldexControlConfig& activeConfig();
const VehiclePhysicsConfig& activePhysics();
const CalibrationHealth& calibrationHealth();

// ----------------------------------------------------------------------------
// Calibration init (only place the calibration is written)
// ----------------------------------------------------------------------------
void setupHaldexControl(std::initializer_list<DriveModeConfig> configsList);
void setupVehiclePhysics(const VehiclePhysicsConfig& newPhysCfg);
