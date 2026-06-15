#pragma once

struct CanInputLayer {
    // ESP reference speed [km/h] — the vehicle ground speed estimated by the ESP/ABS ECU
    // (select-low + longitudinal-accel fallback), used as the slip/validity reference.
    float vehicleSpeedKmh = 0.0f;

    // Individual wheel speeds [km/h], unsigned magnitudes (front-left/right, rear-left/right).
    float wheelSpeedFl = 0.0f;
    float wheelSpeedFr = 0.0f;
    float wheelSpeedRl = 0.0f;
    float wheelSpeedRr = 0.0f;

    // Per-wheel sensor health from the pulse quality bit (real-time per CAN message).
    bool wheelSensorHealthy[4] = {true, true, true, true};

    // Freshness of the wheel-speed frame from the alive/rolling-counter check in the CAN RX layer.
    bool wheelDataFresh = true;

    // Accelerator pedal position [%], 0–100.
    float throttlePct = 0.0f;

    // Brake pedal switch — true while the brake is pressed.
    bool brakePressed = false;

    // Steering input [deg] — column angle or road-wheel angle per steeringInputIsColumnAngle.
    float steeringAngleDeg = 0.0f;

    // Steering angular velocity [deg/s], signed — conditioned hand-wheel rate from the steering
    // module (already differentiated on-sensor);
    float steeringWheelRateDegS = 0.0f;

    // Current gear (0 = neutral, 1–7 = forward gears) for the wheel-torque estimate.
    int gear = 0;

    // Reverse gear engaged — switches the controller to the reverse lock path.
    bool reverseGear = false;

    // Actual summed engine output torque [Nm] currently delivered.
    float actualTorqueSumNm = 0.0f;

    // Driver-requested engine torque [Nm], filtered — the feedforward demand signal.
    float filteredRequestedTorqueNm = 0.0f;

    // Validity of the drive-torque domain (MO_QBit_Motormomente). It is the quality bit for the
    // engine (MO) torques, but the gearbox torques below are derived from that same torque
    // structure, so it is a sound proxy for them too — no gearbox-specific quality bit exists.
    // When false the proactive lock falls back to a throttle-based estimate.
    bool driveTorqueValid = true;

    // Gearbox input (absorbed) torque [Nm] from GE_Aufnahmemoment — post-clutch torque, more
    // accurate than crank torque through DSG clutch slip (pull-away and clutch-to-clutch shifts).
    float gearboxInputTorqueNm = 0.0f;

    // Look-ahead engine torque request [Nm] from GE_MMom_Vorhalt — used to pre-charge the coupling
    // before the torque actually arrives.
    float gearboxPreviewTorqueNm = 0.0f;

    // Drive-mode selector (0 = normal, non-zero = sport) — picks the active config set.
    int selectedDriveMode = 0;

    // ABS regulation active (ESP_21 ABS_Bremsung, bit 56) — NOT the dashboard ABS lamp. Event-level:
    // it stays raised for the whole event, not at the internal valve-modulation rate, but can flicker
    // at event level on patchy/marginal grip. Triggers the full-decouple guard (lock commanded to 0).
    bool absActive = false;

    // ASR / traction-control intervention active.
    bool asrInterventionActive = false;

    // ESC / stability-control intervention active.
    bool escInterventionActive = false;

    // ESP stability brake-intervention torque [Nm], signed (BR_Eingriffsmoment) — its magnitude
    // scales the oversteer confirm and its sign gives the correction direction.
    float espInterventionTorqueNm = 0.0f;

    // Launch-control engaged — forces full lock during the launch window.
    bool launchControlFlag = false;

    // Kickdown switch — full-throttle downshift request.
    bool kickdown = false;

    // Brake line pressure [bar] — drives the brake-based output attenuation.
    float brakePressure = 0.0f;

    // Yaw rate [deg/s] from the inertial sensor.
    float yawRateDegS = 0.0f;

    // Lateral acceleration [g] from the inertial sensor.
    float lateralAccelG = 0.0f;

    // Longitudinal acceleration [g] from the inertial sensor (positive = accelerating).
    float longitudinalAccelG = 0.0f;

    // ESC switched off by the driver — relaxes wheel-data confidence and oversteer release.
    bool escOff = false;

    // Filtered ambient temperature [°C] (KBI_Aussen_Temp_gef) — dashboard value, anti-heat-soak,
    // used as a cold/ice prior for the road grip estimate.
    float ambientTempC = 20.0f;

    // Validity of the filtered ambient temperature (its QBit).
    bool ambientTempValid = true;

    // Rough-road (washboard) detection from ESP (OBD_Schlechtweg) — the lateral accel is bump-noisy,
    // so it gates the lateral-accel oversteer onset (with ESC on) to avoid false lock releases.
    bool roughRoadDetected = false;

    // Validity of the rough-road flag (OBD_QBit_Schlechtweg).
    bool roughRoadValid = true;
};
