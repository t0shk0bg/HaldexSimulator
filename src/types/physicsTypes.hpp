#pragma once

// One drive-path entry: a gear ratio and the final drive of the output shaft that gear sits on.
// The transverse dual-clutch boxes split gears across two output shafts with different final
// drives, so each gear carries its own pair.
struct GearDrive {
    float ratio;      // gear ratio [—]
    float finalDrive; // final-drive ratio of this gear's output shaft [—]
};

struct VehiclePhysicsConfig {
    // Vehicle mass [kg]. Used to compute load transfer under acceleration/braking,
    // which affects the load distribution between the axles.
    float massKg = 1550.0f;

    // Maximum engine torque [Nm]. Reference value for normalizing
    // throttleProactiveGain — at 400 Nm the maximum feedforward lock is reached.
    float engineMaxTorque = 400.0f;

    // Mechanical drivetrain efficiency [0–1]. Accounts for losses in the gearbox,
    // the prop shaft and the differentials when transferring torque to the wheels.
    float drivetrainEfficiency = 0.91f;

    // Gear drive table {gear ratio, final drive of that gear's output shaft}.
    // Index 0 = reverse, 1–7 = forward gears. For the DQ380/381/500 layout: shaft 1 carries gears
    // 1, 4, 5, R; shaft 2 carries gears 2, 3, 6, 7 — only the numbers change between these boxes.
    // Reverse (0) is populated for future use; the current logic applies no lock in reverse.
    GearDrive gears[8] = {
        {2.789f, 4.059f}, // R (shaft 1)
        {3.562f, 4.059f}, // 1 (shaft 1)
        {2.526f, 3.450f}, // 2 (shaft 2)
        {1.678f, 3.450f}, // 3 (shaft 2)
        {1.022f, 4.059f}, // 4 (shaft 1)
        {0.788f, 4.059f}, // 5 (shaft 1)
        {0.761f, 3.450f}, // 6 (shaft 2)
        {0.635f, 3.450f}, // 7 (shaft 2)
    };

    // Vehicle wheelbase [m] — the distance between the front and rear axles.
    // Used in the kinematic model: expected_yaw = (δ / ratio) × V / wheelbase.
    float wheelbase = 2.63f;

    // Understeer gradient [rad/g] — the K-factor of the steady-state bicycle model.
    // Positive = understeer (real yaw falls below the kinematic value as speed rises).
    // Scales the expected yaw rate by yawGain = 1 / (1 + k·V²), with k = understeerGradient /
    // (g · wheelbase). 0 = neutral (pure kinematic); the value is clamped to >= 0 at use.
    // Must be calibrated against vehicle data (e.g. constant-radius/skidpad logs).
    float understeerGradient = 0.004f;

    // Maximum tire lateral acceleration [g] — the friction ellipse limit on the Y axis.
    // When this value is reached the longitudinal grip is sharply reduced (coupled tire behavior).
    float tireMaxLateralG = 1.05f;

    // Maximum tire longitudinal acceleration/deceleration [g] — the friction ellipse limit on the X axis.
    // Near this value under throttle or braking the lateral grip is strongly reduced.
    float tireMaxLongG = 0.95f;

    // Maximum wheel torque [Nm]. Filled automatically by setupVehiclePhysics() as engineMaxTorque ×
    // drivetrainEfficiency × the largest per-gear overall ratio (gear ratio × that gear's final
    // drive). Used to normalize anticipatedWheelTorqueNm to the 0–1 range.
    float maxWheelTorque = 0.0f;
};
