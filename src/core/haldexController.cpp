#include "haldexController.hpp"

// ----------------------------------------------------------------------------
// Global state
// ----------------------------------------------------------------------------
HaldexCalibration calib;
DriveMode driveMode = DriveMode::NORMAL;
VehiclePhysicsConfig physConfig;
CanInputLayer rawCanInput;
SignalProcessingLayer processedSignalsLayer;
StateEstimationLayer stateEstimationLayer;
FilterState filterState;
HaldexCommandOutput finalHaldexOutput;

// ----------------------------------------------------------------------------
// Internal helpers (file-local)
// ----------------------------------------------------------------------------
// Minimum speed [m/s = 15 km/h] below which the kinematic yaw model is unreliable
// (noisy sensors, small angles); chassis lag tracking and validation are disabled.
static constexpr float kChassisDynamicsMinSpeedMps = 4.16f;

// Maximum speed [m/s = 180 km/h] above which the steering-based kinematic deviation is no longer
// trusted: r_kin scales with V, so even a small steering-zero error becomes a large false yaw
// error. Above this the oversteer/understeer classification falls back to the lateral-accel onset
// and wheel-slip paths (which do not depend on the steering angle).
static constexpr float kKinematicModelMaxSpeedMps = 50.0f;

static float calculateChassisSlipDeviation(float laggedExpectedYawRadS, float realYawRadS, float vehicleSpeedMps, float steeringAngleRad) {
    if (std::abs(steeringAngleRad) <= 0.02f || vehicleSpeedMps <= 5.5f || vehicleSpeedMps > kKinematicModelMaxSpeedMps) {
        return 0.0f;
    }

    return std::abs(laggedExpectedYawRadS) - std::abs(realYawRadS);
}

static float calculateKinematicExpectedYaw(float currentSteerAngleRad, float V, float longitudinalG) {
    float steeringAtTiresRad = currentSteerAngleRad / activeConfig().steeringRatio;
    float expectedYawRadS = (steeringAtTiresRad * V) / activePhysics().wheelbase;

    // Steady-state understeer model: r_ss = r_kin / (1 + k·V²).
    // k = understeerGradient[rad/g] / (g · wheelbase) is the stability factor [s²/m²]. Clamping the
    // gradient to >= 0 keeps the denominator >= 1, so yawGain is always in (0, 1] — no mid-speed
    // overshoot, no high-speed collapse, and no division by zero for any calibration.
    float stabilityFactor = std::max(0.0f, activePhysics().understeerGradient) / (9.80665f * activePhysics().wheelbase);
    float yawGain = 1.0f / (1.0f + stabilityFactor * V * V);
    float loadTransfer = 1.0f - (longitudinalG * 0.3f);

    return expectedYawRadS * yawGain * std::max(0.1f, loadTransfer);
}

static void updateLaggedExpectedYaw(FilterState& fState, float expectedYawRadS, float V, float dt) {
    if (V < kChassisDynamicsMinSpeedMps) {
        return;
    }

    float tau = clamp(activeConfig().chassisLagMaxS - (V * activeConfig().chassisLagScale), activeConfig().chassisLagMinS, activeConfig().chassisLagMaxS);
    float alphaLag = dt / (tau + dt);
    fState.laggedExpectedYawRadS += alphaLag * (expectedYawRadS - fState.laggedExpectedYawRadS);
}

static bool validateChassisResponse(float filteredSteerRateRadS, float realYawRadS, const FilterState& fState, float V, bool oversteerActive, bool escOff) {
    if (V < kChassisDynamicsMinSpeedMps) {
        return true;
    }

    float realYawRateAbs = std::abs(realYawRadS);
    float laggedExpectedAbs = std::abs(fState.laggedExpectedYawRadS);

    bool signMatch = (filteredSteerRateRadS * realYawRadS) > 0.0f;
    bool dynamicSlalomTransition = std::abs(filteredSteerRateRadS) > activeConfig().slalomTransitionThresholdRadS;

    bool directionOk = signMatch || dynamicSlalomTransition;
    bool lowerBound = realYawRateAbs > (laggedExpectedAbs * 0.40f);
    bool upperBound = realYawRateAbs < (laggedExpectedAbs * 1.35f);

    if (oversteerActive && escOff) {
        return directionOk;
    }

    if (dynamicSlalomTransition) {
        return directionOk && upperBound;
    }

    return directionOk && lowerBound && upperBound;
}

// ----------------------------------------------------------------------------
// Configuration and initialization
// ----------------------------------------------------------------------------
void setupHaldexControl(std::initializer_list<HaldexControlConfig> configsList) {
    int index = 0;
    const int maxCount = static_cast<int>(DriveMode::COUNT);

    for (const auto& cfg : configsList) {
        if (index >= maxCount) {
            break;
        }

        calib.configs[index] = cfg;
        index++;
    }
}

void setupVehiclePhysics(const VehiclePhysicsConfig& newPhysCfg) {
    physConfig = newPhysCfg;
    float fd1Max = physConfig.engineMaxTorque * physConfig.gearRatios[1] * physConfig.finalDrive1 * physConfig.drivetrainEfficiency;
    float fd2Max = physConfig.engineMaxTorque * physConfig.gearRatios[5] * physConfig.finalDrive2 * physConfig.drivetrainEfficiency;
    physConfig.maxWheelTorque = std::max(fd1Max, fd2Max);
}

void updateDriveModeFromCan(const CanInputLayer& input) {
    driveMode = (input.selectedDriveMode == 1) ? DriveMode::SPORT : DriveMode::NORMAL;
}

// ----------------------------------------------------------------------------
// Signal processing
// ----------------------------------------------------------------------------
void processSignalsFiltered(const CanInputLayer& input, SignalProcessingLayer& processed, float dt) {
    float alphaV = dt / (activeConfig().signalFilterTimeConstant + dt);

    processed.vehicleSpeedMps += alphaV * ((input.vehicleSpeedKmh * kmhToMps) - processed.vehicleSpeedMps);

    float rawWheels[4] = {
        input.wheelSpeedFl * kmhToMps, input.wheelSpeedFr * kmhToMps,
        input.wheelSpeedRl * kmhToMps, input.wheelSpeedRr * kmhToMps};

    for (int i = 0; i < 4; i++) {
        bool sensorOk = input.wheelSensorHealthy[i] && input.wheelDataFresh;
        bool notLocked = rawWheels[i] >= processed.vehicleSpeedMps - activeConfig().lockedWheelMarginMps;
        processed.wheelValid[i] = sensorOk && notLocked;
    }

    float totalOscillationDeviation = 0.0f;

    for (int i = 0; i < 4; i++) {
        processed.wheelSpeedsMps[i] += alphaV * (rawWheels[i] - processed.wheelSpeedsMps[i]);
        totalOscillationDeviation += std::abs(rawWheels[i] - processed.wheelSpeedsMps[i]);
    }

    float alphaOsc = dt / (activeConfig().wheelOscillationFilterTime + dt);
    processed.wheelMicroOscillationsMps += alphaOsc * ((totalOscillationDeviation * 0.25f) - processed.wheelMicroOscillationsMps);
    processed.normalizedThrottle = clamp(input.throttlePct * 0.01f, 0.0f, 1.0f);

    float steerDeg = activeConfig().steeringInputIsColumnAngle ? input.steeringAngleDeg : input.steeringAngleDeg * activeConfig().steeringRatio;
    processed.steeringAngleRad += alphaV * ((steerDeg * degToRad) - processed.steeringAngleRad);
    processed.yawRateRadS = input.yawRateDegS * degToRad;
}

// ----------------------------------------------------------------------------
// Dynamic state estimation
// ----------------------------------------------------------------------------
void estimateSteeringAndYaw(const CanInputLayer& input, const SignalProcessingLayer& processed, FilterState& fState, StateEstimationLayer& state, float V, float dt) {
    float steerRateDeg = activeConfig().steeringInputIsColumnAngle ? input.steeringWheelRateDegS : input.steeringWheelRateDegS * activeConfig().steeringRatio;
    state.steeringRateRadS = steerRateDeg * degToRad;

    float dynamicThresholdRadS = clamp(2.44f - (V * 0.043f), 1.04f, 2.44f);
    bool steeringTrigger = std::abs(state.steeringRateRadS) > dynamicThresholdRadS;

    float expectedYawRadS = calculateKinematicExpectedYaw(processed.steeringAngleRad, V, input.longitudinalAccelG);

    updateLaggedExpectedYaw(fState, expectedYawRadS, V, dt);
    state.chassisSlipDeviationRadS = calculateChassisSlipDeviation(fState.laggedExpectedYawRadS, processed.yawRateRadS, V, processed.steeringAngleRad);
    float onsetExcessRadS = 0.0f;

    if (V >= kChassisDynamicsMinSpeedMps) {
        float gripYawRadS = (input.lateralAccelG * 9.80665f) / V;
        state.sideslipRateRadS = gripYawRadS - processed.yawRateRadS;
        onsetExcessRadS = std::abs(processed.yawRateRadS) - std::abs(gripYawRadS);
    } else {
        state.sideslipRateRadS = 0.0f;
    }

    // On a rough road the lateral accel is bump-noisy, so the onset can false-fire. Suppress it only
    // with ESC on, where a false oversteer release would actually engage — with ESC off the release
    // is disabled anyway, so the early detection is kept for the driver.
    bool roughActive = input.roughRoadValid && input.roughRoadDetected && !input.escOff;
    bool oversteerOnset = (onsetExcessRadS > activeConfig().oversteerOnsetThresholdRadS) && (std::abs(state.steeringRateRadS) < activeConfig().slalomTransitionThresholdRadS) && !roughActive;
    bool kinematicOversteer = isOversteerActive(state.chassisSlipDeviationRadS);
    float kinematicMagRadS = kinematicOversteer ? (std::abs(state.chassisSlipDeviationRadS) - std::abs(activeConfig().balanceOversteerThresholdRadS)) : 0.0f;

    state.oversteerActive = kinematicOversteer || oversteerOnset;
    state.oversteerMagnitudeRadS = std::max(kinematicMagRadS, oversteerOnset ? onsetExcessRadS : 0.0f);

    bool chassisOk = validateChassisResponse(state.steeringRateRadS, processed.yawRateRadS, fState, V, state.oversteerActive, input.escOff);

    if (V < kChassisDynamicsMinSpeedMps) {
        state.kinematicYawConfidence = 1.0f;
    } else {
        float expSigned = fState.laggedExpectedYawRadS;
        state.kinematicYawConfidence = (std::abs(expSigned) < activeConfig().slipCompMinExpectedYawRadS) ? 1.0f : clamp(processed.yawRateRadS / expSigned, activeConfig().slipCompYawConfidenceFloor, 1.0f);
    }

    state.cornerEntryPredicted = steeringTrigger && chassisOk;
}

void estimateWheelTorque(const CanInputLayer& input, StateEstimationLayer& state) {
    if (input.reverseGear || input.gear <= 0 || input.gear > 7) {
        state.anticipatedWheelTorqueNm = 0.0f;
        return;
    }

    // Source torque: with a valid drive-torque domain, use the gearbox input torque (post-clutch,
    // accurate through DSG slip) raised to the look-ahead preview, which pre-charges the coupling
    // before the torque arrives. The gearbox torques carry no own quality bit, but they are derived
    // from the engine torque structure that MO_QBit validates, so driveTorqueValid covers them too.
    // When invalid, fall back to a throttle-based estimate rather than dropping the proactive lock.
    float sourceTorqueNm;
    if (input.driveTorqueValid) {
        sourceTorqueNm = std::max(input.gearboxInputTorqueNm, input.gearboxPreviewTorqueNm);
    } else {
        sourceTorqueNm = clamp(input.throttlePct * 0.01f, 0.0f, 1.0f) * activePhysics().engineMaxTorque;
    }

    float iGear = activePhysics().gearRatios[input.gear];
    float iFinal = (input.gear <= 4) ? activePhysics().finalDrive1 : activePhysics().finalDrive2;
    state.anticipatedWheelTorqueNm = clamp(sourceTorqueNm, 0.0f, activePhysics().engineMaxTorque) * iGear * iFinal * activePhysics().drivetrainEfficiency;
}

void estimateReactiveSlip(const CanInputLayer& input, const SignalProcessingLayer& processed, StateEstimationLayer& state, float vehicleSpeedMps) {
    float sumFront = 0.0f;
    int cntFront = 0;
    float sumRear = 0.0f;
    int cntRear = 0;

    if (processed.wheelValid[0]) {
        sumFront += processed.wheelSpeedsMps[0];
        cntFront++;
    }

    if (processed.wheelValid[1]) {
        sumFront += processed.wheelSpeedsMps[1];
        cntFront++;
    }

    if (processed.wheelValid[2]) {
        sumRear += processed.wheelSpeedsMps[2];
        cntRear++;
    }

    if (processed.wheelValid[3]) {
        sumRear += processed.wheelSpeedsMps[3];
        cntRear++;
    }

    if (vehicleSpeedMps < 0.55f || cntFront == 0 || cntRear == 0) {
        state.frontRearSlipMps = 0.0f;
        state.rearOverrunSlipMps = 0.0f;
    } else {
        float avgFront = sumFront / cntFront;
        float avgRear = sumRear / cntRear;

        if (activeConfig().steeringSlipCompensationEnabled) {
            float tireAngle = std::min(std::abs(processed.steeringAngleRad) / activeConfig().steeringRatio, activeConfig().slipCompMaxTireAngleRad);
            float secMinus = (1.0f / std::cos(tireAngle)) - 1.0f;
            float r = 1.0f + secMinus * state.kinematicYawConfidence;
            state.frontRearSlipMps = std::max(0.0f, avgFront - avgRear * r);
            state.rearOverrunSlipMps = std::max(0.0f, avgRear - avgFront / r);
        } else {
            state.frontRearSlipMps = std::max(0.0f, avgFront - avgRear);
            state.rearOverrunSlipMps = std::max(0.0f, avgRear - avgFront);
        }
    }

    if (input.escOff) {
        state.wheelDataConfidence = 1.0f;
    } else {
        float oscillationConfidence = (processed.wheelMicroOscillationsMps > 0.45f) ? clamp(1.0f - ((processed.wheelMicroOscillationsMps - 0.45f) / 1.5f), 0.15f, 1.0f) : 1.0f;
        int invalidCount = 0;

        for (int i = 0; i < 4; i++) {
            if (!processed.wheelValid[i]) {
                invalidCount++;
            }
        }

        float sensorPenalty = 1.0f - (invalidCount * 0.425f);
        state.wheelDataConfidence = clamp(std::min(oscillationConfidence, sensorPenalty), 0.15f, 1.0f);
    }

    float loadTransferMultiplier = 1.0f + (input.longitudinalAccelG * 0.5f);
    state.dynamicSlipGain = activeConfig().slipReactiveGain * clamp(loadTransferMultiplier, activeConfig().slipGainMultiplierMin, activeConfig().slipGainMultiplierMax);
    state.frontRearSlipMps *= state.wheelDataConfidence;
    state.rearOverrunSlipMps *= state.wheelDataConfidence;
}

// Learn the road grip ratio (relative to dry) from the friction limit revealed by an ABS/ASR/ESC
// intervention; between interventions relax toward a temperature-appropriate ceiling.
void updateRoadMuEstimate(const CanInputLayer& input, FilterState& fState, float V, float dt) {
    bool atLimit = input.absActive || input.asrInterventionActive || input.escInterventionActive;

    if (atLimit && V > 2.0f) {
        // At the limit the operating point lies on the current friction ellipse, so its
        // dry-normalized radius is exactly the grip ratio relative to dry.
        float longN = input.longitudinalAccelG / activePhysics().tireMaxLongG;
        float latN = input.lateralAccelG / activePhysics().tireMaxLateralG;
        float measured = clamp(std::sqrt(longN * longN + latN * latN), activeConfig().roadMuFloor, 1.0f);
        float alphaUpdate = dt / (activeConfig().roadMuUpdateTimeS + dt);
        fState.roadMuRatio += alphaUpdate * (measured - fState.roadMuRatio);
    } else {
        // No fresh observation: relax toward full dry grip when warm, or a cautious cap when cold,
        // so a stale estimate can never over-trust the available grip.
        bool cold = input.ambientTempValid && input.ambientTempC <= activeConfig().roadMuColdThresholdC;
        float ceiling = cold ? activeConfig().roadMuColdCeiling : 1.0f;
        float alphaRelax = dt / (activeConfig().roadMuRelaxTimeS + dt);
        fState.roadMuRatio += alphaRelax * (ceiling - fState.roadMuRatio);
    }
}

void estimateLateralDynamics(const CanInputLayer& input, const SignalProcessingLayer& processed, StateEstimationLayer& state, float vehicleSpeedMps, float roadMuRatio) {
    float latGAbs = std::abs(input.lateralAccelG);
    state.lateralFeedbackLock = clamp((latGAbs / 0.8f) * 30.0f, 0.0f, 30.0f);
    state.stabilityMarginPct = clamp(1.0f - (latGAbs / activePhysics().tireMaxLateralG), 0.0f, 1.0f);

    if (input.escOff) {
        state.tireGripAvailablePct = 1.0f;
    } else {
        // The dry friction limits are scaled by the learned road grip ratio, so the margin reflects
        // proximity to the actual surface limit rather than a fixed dry assumption.
        float longN = input.longitudinalAccelG / (activePhysics().tireMaxLongG * roadMuRatio);
        float latN = input.lateralAccelG / (activePhysics().tireMaxLateralG * roadMuRatio);
        float gripSquared = 1.0f - (longN * longN + latN * latN);
        state.tireGripAvailablePct = (gripSquared > 0.0f) ? std::sqrt(gripSquared) : 0.0f;
    }
}

// ----------------------------------------------------------------------------
// Lock calculation
// ----------------------------------------------------------------------------
float calculateOutputAttenuation(float brakePressureBar) {
    return clamp((brakePressureBar - activeConfig().brakeAttenuationStartBar) / activeConfig().brakeAttenuationRangeBar, 0.0f, 1.0f);
}

float calculateBaseSpeedLock(float speedMps) {
    if (speedMps >= activeConfig().baseLockHighSpeedCutMps) {
        return 0.0f;
    }

    float t = speedMps / activeConfig().baseLockHighSpeedCutMps;

    return activeConfig().baseLockLowSpeed * (1.0f - std::pow(t, activeConfig().baseLockSpeedExponent));
}

float calculateFeedforwardTorqueLock(float wheelTorqueNm) {
    // wheelTorqueNm already reflects the real transmitted torque (gearbox input), so no separate
    // actual/requested reality discount is applied — that would double-count the delivery shortfall.
    float normalized = wheelTorqueNm / std::max(10.0f, activePhysics().maxWheelTorque);
    return clamp(normalized * activeConfig().throttleProactiveGain, 0.0f, activeConfig().throttleProactiveGain);
}

float calculateLateralChassisBalanceAdjustment(float slipDeviationRadS, bool escOff, float rearOverrunSlipMps, bool oversteerActive, float oversteerMagnitudeRadS, float escConfirm) {
    if (slipDeviationRadS > activeConfig().balanceUndersteerThresholdRadS) {
        float rawUndersteerDelta = slipDeviationRadS - activeConfig().balanceUndersteerThresholdRadS;
        float deviationDegS = rawUndersteerDelta * radToDeg;

        return clamp(deviationDegS * activeConfig().chassisBalanceGain, 0.0f, activeConfig().balanceUndersteerMaxLock);
    }

    if (oversteerActive) {
        if (escOff) {
            return 0.0f;
        }

        float deviationDegS = oversteerMagnitudeRadS * radToDeg;
        // Confirm strength: the proportional/directional ESP confirm (escConfirm, 0..1) or the binary
        // rear-overrun wheel confirm, whichever is stronger; it scales the gain from 1.0 to the ceiling.
        float wheelConfirm = (rearOverrunSlipMps > activeConfig().rearOverrunSlipThresholdMps) ? 1.0f : 0.0f;
        float confirmStrength = std::max(escConfirm, wheelConfirm);
        float gain = 1.0f + confirmStrength * (activeConfig().oversteerDualConfirmGain - 1.0f);

        return -clamp(deviationDegS * activeConfig().chassisBalanceGain * gain, 0.0f, activeConfig().balanceOversteerMaxRelease);
    }

    return 0.0f;
}

float calculateParkingDegradation(float V, float steeringAngleRad) {
    if (V >= activeConfig().steeringReductionLowSpeedThreshold) {
        return 1.0f;
    }

    float tireAngle = std::abs(steeringAngleRad) / activeConfig().steeringRatio;

    if (tireAngle <= activeConfig().parkingDeactivationAngleRad) {
        return 1.0f;
    }

    float steeringFactor = clamp(1.0f - ((tireAngle - activeConfig().parkingDeactivationAngleRad) / (activeConfig().steeringReductionMaxAngleRad - activeConfig().parkingDeactivationAngleRad)), 0.0f, 1.0f);
    float speedFade = V / activeConfig().steeringReductionLowSpeedThreshold;

    return std::max(speedFade + (1.0f - speedFade) * std::max(steeringFactor, 0.10f), 0.10f);
}

float calculatePredictiveLocks(float V) {
    stateEstimationLayer.baseSpeedLock = calculateBaseSpeedLock(V);
    stateEstimationLayer.proactiveTorqueLock = calculateFeedforwardTorqueLock(stateEstimationLayer.anticipatedWheelTorqueNm);
    float feedforwardLock = clamp(stateEstimationLayer.baseSpeedLock + stateEstimationLayer.proactiveTorqueLock, 0.0f, activeConfig().maxFeedforwardLockCap);

    // Proportional + directional ESP oversteer confirm. SIGN CONVENTION: BR_Eingriffsmoment opposes
    // the yaw during an oversteer correction (ESP brakes the outer front to shed the excess yaw), so
    // espTorque * yawRate < 0 marks an oversteer-correcting intervention; > 0 is an understeer
    // correction and must NOT confirm oversteer. Verify this sign convention against the CAN matrix.
    bool oversteerCorrecting = (rawCanInput.espInterventionTorqueNm * processedSignalsLayer.yawRateRadS) < 0.0f;
    float escConfirm = (rawCanInput.escInterventionActive && oversteerCorrecting) ? clamp(std::abs(rawCanInput.espInterventionTorqueNm) / std::max(activeConfig().escConfirmTorqueRefNm, 1.0f), 0.0f, 1.0f) : 0.0f;

    stateEstimationLayer.chassisBalanceAdjustment = calculateLateralChassisBalanceAdjustment(stateEstimationLayer.chassisSlipDeviationRadS, rawCanInput.escOff, stateEstimationLayer.rearOverrunSlipMps, stateEstimationLayer.oversteerActive, stateEstimationLayer.oversteerMagnitudeRadS, escConfirm);
    float lateralDynamicLock = stateEstimationLayer.lateralFeedbackLock + stateEstimationLayer.chassisBalanceAdjustment;
    bool oversteerEscOff = stateEstimationLayer.oversteerActive && rawCanInput.escOff;

    if (stateEstimationLayer.cornerEntryPredicted && !oversteerEscOff) {
        lateralDynamicLock += activeConfig().cornerEntryLockBoost * stateEstimationLayer.stabilityMarginPct;
    }

    float latCap = std::abs(activeConfig().maxLateralDynamicLockCap);
    lateralDynamicLock = clamp(lateralDynamicLock, -latCap, latCap);

    return feedforwardLock + lateralDynamicLock;
}

// ----------------------------------------------------------------------------
// Safety limits and output filter
// ----------------------------------------------------------------------------
float applyAbsSafetyOverride(float currentTargetLock, float V, float safeDt) {
    if (rawCanInput.absActive) {
        filterState.absBrakeEventEndTimer = activeConfig().absEventHoldoffS;

        if (!filterState.absBrakeEventActive) {
            filterState.absInitialLock = finalHaldexOutput.targetLockPct;
            filterState.absFadeLock = filterState.absInitialLock;
            filterState.absBrakeEventActive = true;
            filterState.absFadeInitialized = true;
        }
    } else {
        filterState.absBrakeEventEndTimer -= safeDt;

        if (filterState.absBrakeEventEndTimer <= 0.0f) {
            filterState.absBrakeEventActive = false;
            filterState.absFadeInitialized = false;
            filterState.absInitialLock = 0.0f;
        }

        return currentTargetLock;
    }

    float absRange = activeConfig().absSpeedHighThresholdMps - activeConfig().absSpeedLowThresholdMps;
    float speedFactor = (absRange > 0.01f) ? (V - activeConfig().absSpeedLowThresholdMps) / absRange : 0.0f;
    float speedScale = clamp(1.0f - speedFactor, 0.0f, 1.0f);
    float absFadeFloor = filterState.absInitialLock * activeConfig().absMaxFloorRatio * speedScale;
    float alphaAbs = safeDt / (activeConfig().absFadeTauS + safeDt);
    filterState.absFadeLock += alphaAbs * (absFadeFloor - filterState.absFadeLock);

    return clamp(filterState.absFadeLock, 0.0f, 100.0f);
}

void applySlewRateFilter(float rawTargetLock, float safeDt) {
    float desiredChange = rawTargetLock - finalHaldexOutput.targetLockPct;
    float maxChangeUp = activeConfig().maxLockSlewRateUp * safeDt;
    float maxChangeDown = activeConfig().maxLockSlewRateDown * safeDt;

    if (desiredChange > 0.0f) {
        desiredChange = std::min(desiredChange, maxChangeUp);
    } else {
        desiredChange = std::max(desiredChange, -maxChangeDown);
    }

    finalHaldexOutput.targetLockPct = clamp(finalHaldexOutput.targetLockPct + desiredChange, 0.0f, 100.0f);
}

bool evaluateLaunchAndKickdown(float V, float safeDt) {
    if (filterState.launchControlHoldTimer > 0.0f) {
        filterState.launchControlHoldTimer -= safeDt;
    }

    // The launch-control flag is a latched mode (stable while active), and launchControlHoldTimer
    // already bridges any brief flag dropout, so the flag is consumed directly without a debounce.
    bool launchConditionsMet = rawCanInput.launchControlFlag && V < 2.0f && processedSignalsLayer.normalizedThrottle > 0.85f && std::abs(processedSignalsLayer.steeringAngleRad) < activeConfig().launchSteeringMaxColumnRad;

    if (launchConditionsMet) {
        filterState.launchControlHoldTimer = activeConfig().launchControlHoldTimeS;
    }

    stateEstimationLayer.launchActive = filterState.launchControlHoldTimer > 0.0f;

    return (stateEstimationLayer.launchActive || rawCanInput.kickdown);
}

// ----------------------------------------------------------------------------
// Main loop
// ----------------------------------------------------------------------------
float prepareCycleMetrics(float dtSeconds, float& safeDt, float& normalAttenuation) {
    safeDt = clamp(dtSeconds, 0.001f, 0.050f);
    updateDriveModeFromCan(rawCanInput);
    processSignalsFiltered(rawCanInput, processedSignalsLayer, safeDt);
    normalAttenuation = calculateOutputAttenuation(rawCanInput.brakePressure);

    return clamp(processedSignalsLayer.vehicleSpeedMps, 0.05f, 100.0f);
}

void haldexControllerExecutionTask(float dtSeconds) {
    float safeDt = 0.0f;
    float normalAttenuation = 0.0f;
    float V = prepareCycleMetrics(dtSeconds, safeDt, normalAttenuation);
    float lockAccumulator = 0.0f;

    updateRoadMuEstimate(rawCanInput, filterState, V, safeDt);

    if (!rawCanInput.reverseGear) {
        estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, V, safeDt);
        estimateWheelTorque(rawCanInput, stateEstimationLayer);
        estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, V);
        estimateLateralDynamics(rawCanInput, processedSignalsLayer, stateEstimationLayer, V, filterState.roadMuRatio);
        lockAccumulator = calculatePredictiveLocks(V);
    } else {
        stateEstimationLayer.kinematicYawConfidence = 1.0f;
        estimateWheelTorque(rawCanInput, stateEstimationLayer);
        estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, V);
        estimateLateralDynamics(rawCanInput, processedSignalsLayer, stateEstimationLayer, V, filterState.roadMuRatio);

        stateEstimationLayer.baseSpeedLock = 0.0f;
        stateEstimationLayer.proactiveTorqueLock = 0.0f;
        stateEstimationLayer.chassisBalanceAdjustment = 0.0f;
        stateEstimationLayer.cornerEntryPredicted = false;
        stateEstimationLayer.sideslipRateRadS = 0.0f;
        stateEstimationLayer.oversteerActive = false;
        stateEstimationLayer.oversteerMagnitudeRadS = 0.0f;

        float latCap = std::abs(activeConfig().maxLateralDynamicLockCap);
        lockAccumulator = clamp(stateEstimationLayer.lateralFeedbackLock, 0.0f, latCap);
    }

    bool hasSlip = (stateEstimationLayer.frontRearSlipMps > activeConfig().slipTriggerThresholdMps) || (rawCanInput.asrInterventionActive && !rawCanInput.escOff);
    float parkingFactor = hasSlip ? 1.0f : calculateParkingDegradation(V, processedSignalsLayer.steeringAngleRad);
    float gripScale = std::max(stateEstimationLayer.tireGripAvailablePct, activeConfig().predictiveLockGripFloor);
    lockAccumulator *= parkingFactor * gripScale;

    if (hasSlip) {
        float rawReactive = stateEstimationLayer.frontRearSlipMps * stateEstimationLayer.dynamicSlipGain;
        float reactiveCap = rawCanInput.reverseGear ? activeConfig().maxReverseReactiveSlipLockCap : activeConfig().maxReactiveSlipLockCap;
        stateEstimationLayer.reactiveSlipLock = clamp(rawReactive, 0.0f, reactiveCap);

        float reactiveGripScale = std::max(stateEstimationLayer.tireGripAvailablePct, activeConfig().reactiveMinGripFloor);
        lockAccumulator += stateEstimationLayer.reactiveSlipLock * reactiveGripScale;
    } else {
        stateEstimationLayer.reactiveSlipLock = 0.0f;
    }

    float rawTargetLock = clamp(lockAccumulator, 0.0f, 100.0f) * (1.0f - normalAttenuation);

    if (evaluateLaunchAndKickdown(V, safeDt) && !filterState.absBrakeEventActive) {
        rawTargetLock = 100.0f;
    }

    rawTargetLock = applyAbsSafetyOverride(rawTargetLock, V, safeDt);
    applySlewRateFilter(rawTargetLock, safeDt);
}
