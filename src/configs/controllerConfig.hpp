#pragma once

struct HaldexControlConfig {
    // --- BASE AND DYNAMIC LOCK PARAMETERS ---

    // Base lock at 0 m/s [%].
    float baseLockLowSpeed = 20.0f;

    // Speed [m/s] at which the base lock fades to 0%.
    float baseLockHighSpeedCutMps = 26.38f;

    // Power-law exponent of the base lock fade-out.
    float baseLockSpeedExponent = 2.0f;

    // Max feedforward (proactive throttle) lock [%] at full engine torque.
    float throttleProactiveGain = 30.0f;

    // Reactive slip gain [%/(m/s)] on the front/rear wheel-speed difference.
    float slipReactiveGain = 14.0f;

    // Steering system ratio [column/tire].
    float steeringRatio = 14.5f;

    // Whether steeringAngleDeg is a column angle (true) or a front tire angle (false).
    bool steeringInputIsColumnAngle = true;

    // Hold time [s] for full lock after launch control drops.
    float launchControlHoldTimeS = 1.5f;

    // Max steering column angle [rad] for launch control to remain active.
    float launchSteeringMaxColumnRad = 0.52f;

    // Max vehicle speed [m/s] for launch detection.
    float launchMaxSpeedMps = 2.0f;

    // Min normalized throttle [0–1] for launch detection.
    float launchMinThrottle = 0.85f;


    // --- SLIP SENSITIVITY ---

    // Deadband [m/s] on the front/rear wheel-speed difference before reactive slip activates.
    float slipTriggerThresholdMps = 0.03f;

    // Lower bound [0–1] of the reactive slip gain multiplier.
    float slipGainMultiplierMin = 0.40f;

    // Upper bound of the reactive slip gain multiplier.
    float slipGainMultiplierMax = 1.50f;


    // --- STEERING-GEOMETRY SLIP COMPENSATION ---

    // Enable subtracting the turn-induced geometric front/rear speed difference before declaring slip.
    bool steeringSlipCompensationEnabled = true;

    // Clamp [rad] on the tire steer angle in the slip compensation. NOTE: also guards cos() near zero.
    float slipCompMaxTireAngleRad = 0.70f;

    // Expected yaw rate [rad/s] below which kinematic yaw confidence defaults to 1.0.
    float slipCompMinExpectedYawRadS = 0.05f;

    // Lower bound [0–1] of the kinematic yaw confidence.
    float slipCompYawConfidenceFloor = 0.0f;


    // --- ANTI-WINDUP BUDGETS AND LIMITS IN % ---

    // Cap [%] on the feedforward lock component.
    float maxFeedforwardLockCap = 60.0f;

    // Cap [%] on the lateral dynamic lock component.
    float maxLateralDynamicLockCap = 30.0f;

    // Cap [%] on the reactive slip lock component (forward).
    float maxReactiveSlipLockCap = 50.0f;

    // Cap [%] on the reactive slip lock component in reverse.
    float maxReverseReactiveSlipLockCap = 85.0f;


    // --- LOCK RELEASE SHAPING ---

    // Rate limit [%/s] for off-throttle lock release. NOTE: engage and braking-release are instant.
    float releaseRateDownPctS = 300.0f;


    // --- DYNAMIC CORRECTION GAINS ---

    // Chassis balance correction gain [%/(deg/s)].
    float chassisBalanceGain = 2.0f;

    // Steering-wheel rate [rad/s] above which the correction is reduced (slalom).
    float slalomTransitionThresholdRadS = 2.0f;


    // --- CORNER ENTRY TRIGGER ---

    // Steering-rate trigger threshold at standstill [rad/s].
    float steeringTriggerRateMaxRadS = 2.44f;

    // Floor of the steering-rate trigger threshold [rad/s].
    float steeringTriggerRateMinRadS = 1.04f;

    // Reduction of the steering-rate trigger threshold per vehicle speed [rad/s per m/s].
    float steeringTriggerSpeedSlope = 0.043f;


    // --- LATERAL CORNERING FEEDFORWARD ---

    // Lateral acceleration [g] at which the cornering feedforward lock reaches its max.
    float lateralFeedbackRefG = 0.8f;

    // Max cornering feedforward lock [%]. NOTE: defaults to maxLateralDynamicLockCap.
    float lateralFeedbackMaxLock = 30.0f;


    // --- LATERAL DYNAMIC BALANCE ---

    // Yaw-error threshold [rad/s] for understeer detection.
    float balanceUndersteerThresholdRadS = 0.0523f;

    // Yaw-error threshold [rad/s] for oversteer detection.
    float balanceOversteerThresholdRadS = -0.0698f;

    // Sideslip-rate threshold [rad/s] for early oversteer onset.
    float oversteerOnsetThresholdRadS = 0.10f;

    // Max lock added [%] at full understeer.
    float balanceUndersteerMaxLock = 30.0f;

    // Max lock reduction [%] at full oversteer.
    float balanceOversteerMaxRelease = 30.0f;

    // Oversteer magnitude [rad/s] at which the proactive cornering locks fade to zero.
    float oversteerFeedbackFadeRadS = 0.15f;

    // Rear overrun slip threshold [m/s] (rear slower than front).
    float rearOverrunSlipThresholdMps = 0.15f;

    // Ceiling of the oversteer-release confirm multiplier.
    float oversteerDualConfirmGain = 1.5f;

    // ESP intervention torque [Nm] at which the oversteer confirm reaches full strength.
    float escConfirmTorqueRefNm = 150.0f;


    // --- SIGNAL FILTERING ---

    // IIR low-pass time constant [s] for vehicle speed and steering angle.
    float signalFilterTimeConstant = 0.02f;

    // IIR low-pass time constant [s] for wheel-speed micro-oscillations.
    float wheelOscillationFilterTime = 0.023f;

    // Margin [m/s] below the ESP reference under which a wheel is treated as locked and dropped from averaging.
    float lockedWheelMarginMps = 4.0f;


    // --- ADAPTIVE INERTIAL LAGS ---

    // Max chassis inertial lag [s] (low speed).
    float chassisLagMaxS = 0.180f;

    // Min chassis inertial lag [s] (high speed).
    float chassisLagMinS = 0.045f;

    // Speed scale [s per m/s] of the chassis lag falloff.
    float chassisLagScale = 0.0144f;


    // --- LOW-SPEED PARKING MODE ---

    // Speed [m/s] below which parking mode activates.
    float steeringReductionLowSpeedThreshold = 5.556f;

    // Front tire angle [rad] at full parking lock reduction.
    float steeringReductionMaxAngleRad = 0.523f;

    // Min tire angle [rad] for any parking reduction to apply.
    float parkingDeactivationAngleRad = 0.10f;


    // --- GRIP SCALING OF THE REACTIVE SLIP ---

    // Floor [0–1] of the reactive lock multiplier at low grip.
    float reactiveMinGripFloor = 0.15f;


    // --- GRIP SCALING OF PREDICTIVE LOCKS ---

    // Floor [0–1] of the feedforward/lateral lock multiplier at low grip.
    float predictiveLockGripFloor = 0.08f;


    // --- ROAD FRICTION ESTIMATE ---

    // Lower bound [0–1] of the estimated road grip ratio.
    float roadMuFloor = 0.15f;

    // Ambient temperature [°C] at or below which ice risk is assumed.
    float roadMuColdThresholdC = 3.0f;

    // Grip-ratio ceiling [0–1] the estimate relaxes toward when cold.
    float roadMuColdCeiling = 0.6f;

    // Time constant [s] for relaxing the grip estimate toward the ceiling.
    float roadMuRelaxTimeS = 8.0f;

    // Time constant [s] for adopting a fresh grip measurement during ABS/ASR/ESC.
    float roadMuUpdateTimeS = 0.2f;


    // --- CORNER ENTRY BOOST ---

    // Additional lock [%] on detected corner entry.
    float cornerEntryLockBoost = 25.0f;


    // --- ABS DECOUPLE GUARD ---

    // Continuous-OFF time [s] before an ABS event is considered ended. NOTE: holds the decouple across event-level flicker.
    float absEventHoldoffS = 0.300f;


    // --- BRAKE ATTENUATION ---

    // Brake pressure [bar] at which lock attenuation begins.
    float brakeAttenuationStartBar = 15.0f;

    // Brake pressure range [bar] over which lock attenuates to 0%.
    float brakeAttenuationRangeBar = 45.0f;
};
