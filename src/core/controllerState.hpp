#pragma once

enum class ChassisBalanceState {
    NEUTRAL,
    UNDERSTEER,
    OVERSTEER
};

// Filtered CAN signals for the current cycle.
struct SignalProcessingLayer {
    // Vehicle reference speed [m/s].
    float vehicleSpeedMps = 0.0f;

    // Wheel speeds [m/s] (FL, FR, RL, RR).
    float wheelSpeedsMps[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    // Throttle [0–1].
    float normalizedThrottle = 0.0f;

    // Steering angle [rad].
    float steeringAngleRad = 0.0f;

    // Yaw rate [rad/s].
    float yawRateRadS = 0.0f;

    // Wheel-speed micro-oscillation magnitude [m/s].
    float wheelMicroOscillationsMps = 0.0f;

    // Per-wheel validity after the health and locked-wheel checks.
    bool wheelValid[4] = { true, true, true, true };
};

// State persisted across cycles.
struct FilterState {
    // Lag-tracked expected yaw rate [rad/s].
    float laggedExpectedYawRadS = 0.0f;

    // Remaining launch-control hold time [s].
    float launchControlHoldTimer = 0.0f;

    // Whether an ABS decouple event is active.
    bool absBrakeEventActive = false;

    // Continuous ABS-off time [s] counting toward the event end.
    float absBrakeEventEndTimer = 0.0f;

    // Estimated road grip ratio relative to dry [0–1].
    float roadMuRatio = 1.0f;
};

// Derived dynamic state for the current cycle.
struct StateEstimationLayer {
    // Front-minus-rear axle slip [m/s].
    float frontRearSlipMps = 0.0f;

    // Rear-minus-front overrun slip [m/s].
    float rearOverrunSlipMps = 0.0f;

    // Estimated wheel torque [Nm].
    float anticipatedWheelTorqueNm = 0.0f;

    // Whether corner entry is detected.
    bool cornerEntryPredicted = false;

    // Whether launch control is active.
    bool launchActive = false;

    // Kinematic yaw deviation [rad/s] (measured vs expected).
    float chassisSlipDeviationRadS = 0.0f;

    // Sideslip rate [rad/s] (measured vs grip-supported yaw).
    float sideslipRateRadS = 0.0f;

    // Understeer / oversteer / neutral classification.
    ChassisBalanceState balanceState = ChassisBalanceState::NEUTRAL;

    // Magnitude [rad/s] past the active balance threshold.
    float balanceMagnitudeRadS = 0.0f;

    // Remaining tire grip [0–1].
    float tireGripAvailablePct = 1.0f;

    // Lateral cornering feedforward lock [%].
    float lateralFeedbackLock = 0.0f;

    // Lateral stability margin [0–1].
    float stabilityMarginPct = 1.0f;

    // Confidence [0–1] in the wheel-speed data.
    float wheelDataConfidence = 1.0f;

    // Grip- and confidence-scaled reactive slip gain [%/(m/s)].
    float dynamicSlipGain = 0.0f;

    // Steering angular rate [rad/s].
    float steeringRateRadS = 0.0f;

    // Kinematic yaw confidence [0–1].
    float kinematicYawConfidence = 1.0f;

    // Clamped control-cycle time [s] actually used this cycle.
    float cycleDtS = 0.0f;

    // Lock components [%].
    float baseSpeedLock = 0.0f;
    float proactiveTorqueLock = 0.0f;
    float reactiveSlipLock = 0.0f;
    float chassisBalanceAdjustment = 0.0f;
};

// Final controller output.
struct HaldexCommandOutput {
    // Commanded coupling lock [0–100%].
    float targetLockPct = 0.0f;
};
