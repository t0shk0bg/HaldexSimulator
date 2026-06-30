#pragma once

// One drive-path entry: a gear ratio and the final drive of that gear's output shaft.
struct GearDrive {
    float ratio;      // gear ratio
    float finalDrive; // final-drive ratio of this gear's output shaft
};

struct VehiclePhysicsConfig {
    // Max engine torque [Nm].
    float engineMaxTorque = 400.0f;

    // Mechanical drivetrain efficiency [0–1].
    float drivetrainEfficiency = 0.91f;

    // Gear drive table {ratio, final drive}. Index 0 = reverse, 1–7 = forward.
    GearDrive gears[8] = {
        { 2.789f, 4.059f }, // R (shaft 1)
        { 3.562f, 4.059f }, // 1 (shaft 1)
        { 2.526f, 3.450f }, // 2 (shaft 2)
        { 1.678f, 3.450f }, // 3 (shaft 2)
        { 1.022f, 4.059f }, // 4 (shaft 1)
        { 0.788f, 4.059f }, // 5 (shaft 1)
        { 0.761f, 3.450f }, // 6 (shaft 2)
        { 0.635f, 3.450f }  // 7 (shaft 2)
    };

    // Vehicle wheelbase [m].
    float wheelbase = 2.63f;

    // Understeer gradient [rad/g] (bicycle-model K-factor). NOTE: positive = understeer.
    float understeerGradient = 0.004f;

    // Longitudinal-accel sensitivity of the expected-yaw load-transfer term [1/g].
    float yawLoadTransferGain = 0.3f;

    // Longitudinal-accel sensitivity of the reactive-slip gain multiplier [1/g].
    float slipLoadTransferGain = 0.5f;

    // Max tire lateral acceleration [g] (friction ellipse Y limit).
    float tireMaxLateralG = 1.05f;

    // Max tire longitudinal acceleration [g] (friction ellipse X limit).
    float tireMaxLongG = 0.95f;

    // Max wheel torque [Nm]. NOTE: filled automatically by setupVehiclePhysics().
    float maxWheelTorque = 0.0f;
};
