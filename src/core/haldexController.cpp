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

// Min speed [m/s] for the kinematic yaw model.
static constexpr float kChassisDynamicsMinSpeedMps = 4.16f;

// Min speed [m/s] for the steering-based kinematic deviation.
static constexpr float kKinematicDeviationMinSpeedMps = 5.5f;

// Max speed [m/s] for the steering-based kinematic deviation.
static constexpr float kKinematicModelMaxSpeedMps = 50.0f;

// Control-cycle dt bounds [s].
static constexpr float kNominalCycleTimeS = 0.010f;
static constexpr float kMinCycleTimeS = 0.001f;                    // guard against dt <= 0
static constexpr float kMaxCycleTimeS = 5.0f * kNominalCycleTimeS; // cap dropped-frame spike

static float calculateChassisSlipDeviation(float laggedExpectedYawRadS, float realYawRadS, float vehicleSpeedMps, float steeringAngleRad) {
    if (std::abs(steeringAngleRad) <= 0.02f || vehicleSpeedMps <= kKinematicDeviationMinSpeedMps || vehicleSpeedMps > kKinematicModelMaxSpeedMps) {
        return 0.0f;
    }

    return std::abs(laggedExpectedYawRadS) - std::abs(realYawRadS);
}

static float calculateKinematicExpectedYaw(float currentSteerAngleRad, float V, float longitudinalG) {
    float steeringAtTiresRad = currentSteerAngleRad / activeConfig().steeringRatio;
    float expectedYawRadS = (steeringAtTiresRad * V) / activePhysics().wheelbase;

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

    float maxOverallRatio = 0.0f;
    for (int gear = 1; gear <= 7; gear++) {
        const GearDrive& gd = physConfig.gears[gear];
        maxOverallRatio = std::max(maxOverallRatio, gd.ratio * gd.finalDrive);
    }

    physConfig.maxWheelTorque = physConfig.engineMaxTorque * maxOverallRatio * physConfig.drivetrainEfficiency;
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

    bool roughActive = input.roughRoadValid && input.roughRoadDetected && !input.escOff;
    bool oversteerOnset = (onsetExcessRadS > activeConfig().oversteerOnsetThresholdRadS) && (std::abs(state.steeringRateRadS) < activeConfig().slalomTransitionThresholdRadS) && !roughActive;
    bool kinematicOversteer = isOversteerActive(state.chassisSlipDeviationRadS);
    bool kinematicUndersteer = state.chassisSlipDeviationRadS > activeConfig().balanceUndersteerThresholdRadS;

    if (kinematicOversteer || oversteerOnset) {
        float kinematicMagRadS = kinematicOversteer ? (std::abs(state.chassisSlipDeviationRadS) - std::abs(activeConfig().balanceOversteerThresholdRadS)) : 0.0f;
        state.balanceState = ChassisBalanceState::OVERSTEER;
        state.balanceMagnitudeRadS = std::max(kinematicMagRadS, oversteerOnset ? onsetExcessRadS : 0.0f);
    } else if (kinematicUndersteer) {
        state.balanceState = ChassisBalanceState::UNDERSTEER;
        state.balanceMagnitudeRadS = state.chassisSlipDeviationRadS - activeConfig().balanceUndersteerThresholdRadS;
    } else {
        state.balanceState = ChassisBalanceState::NEUTRAL;
        state.balanceMagnitudeRadS = 0.0f;
    }

    bool chassisOk = validateChassisResponse(state.steeringRateRadS, processed.yawRateRadS, fState, V, state.balanceState == ChassisBalanceState::OVERSTEER, input.escOff);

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

    float sourceTorqueNm;
    if (input.driveTorqueValid) {
        sourceTorqueNm = std::max(input.gearboxInputTorqueNm, input.gearboxPreviewTorqueNm);
    } else {
        sourceTorqueNm = clamp(input.throttlePct * 0.01f, 0.0f, 1.0f) * activePhysics().engineMaxTorque;
    }

    const GearDrive& gd = activePhysics().gears[input.gear];
    state.anticipatedWheelTorqueNm = clamp(sourceTorqueNm, 0.0f, activePhysics().engineMaxTorque) * gd.ratio * gd.finalDrive * activePhysics().drivetrainEfficiency;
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

void updateRoadMuEstimate(const CanInputLayer& input, FilterState& fState, float V, float dt) {
    bool atLimit = input.absActive || input.asrInterventionActive || input.escInterventionActive;

    if (atLimit && V > 2.0f) {
        float longN = input.longitudinalAccelG / activePhysics().tireMaxLongG;
        float latN = input.lateralAccelG / activePhysics().tireMaxLateralG;
        float measured = clamp(std::sqrt(longN * longN + latN * latN), activeConfig().roadMuFloor, 1.0f);
        float alphaUpdate = dt / (activeConfig().roadMuUpdateTimeS + dt);
        fState.roadMuRatio += alphaUpdate * (measured - fState.roadMuRatio);
    } else {
        bool cold = input.ambientTempValid && input.ambientTempC <= activeConfig().roadMuColdThresholdC;
        float ceiling = cold ? activeConfig().roadMuColdCeiling : 1.0f;
        float alphaRelax = dt / (activeConfig().roadMuRelaxTimeS + dt);
        fState.roadMuRatio += alphaRelax * (ceiling - fState.roadMuRatio);
    }
}

static float lateralStabilityAuthority(const StateEstimationLayer& state, bool reverseGear) {
    if (reverseGear) {
        return 1.0f;
    }

    float oversteerMagnitudeRadS = (state.balanceState == ChassisBalanceState::OVERSTEER) ? state.balanceMagnitudeRadS : 0.0f;

    return clamp(1.0f - oversteerMagnitudeRadS / std::max(activeConfig().oversteerFeedbackFadeRadS, 0.001f), 0.0f, 1.0f);
}

void estimateLateralDynamics(const CanInputLayer& input, const SignalProcessingLayer& processed, StateEstimationLayer& state, float vehicleSpeedMps, float roadMuRatio) {
    float latGAbs = std::abs(input.lateralAccelG);
    state.lateralFeedbackLock = clamp((latGAbs / 0.8f) * 30.0f, 0.0f, 30.0f) * lateralStabilityAuthority(state, input.reverseGear);
    state.stabilityMarginPct = clamp(1.0f - (latGAbs / activePhysics().tireMaxLateralG), 0.0f, 1.0f);

    if (input.escOff) {
        state.tireGripAvailablePct = 1.0f;
    } else {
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
    float normalized = wheelTorqueNm / std::max(10.0f, activePhysics().maxWheelTorque);
    return clamp(normalized * activeConfig().throttleProactiveGain, 0.0f, activeConfig().throttleProactiveGain);
}

float calculateLateralChassisBalanceAdjustment(ChassisBalanceState balanceState, float balanceMagnitudeRadS, bool escOff, float rearOverrunSlipMps, float escConfirm) {
    if (balanceState == ChassisBalanceState::UNDERSTEER) {
        float deviationDegS = balanceMagnitudeRadS * radToDeg;

        return clamp(deviationDegS * activeConfig().chassisBalanceGain, 0.0f, activeConfig().balanceUndersteerMaxLock);
    }

    if (balanceState == ChassisBalanceState::OVERSTEER) {
        if (escOff) {
            return 0.0f;
        }

        float deviationDegS = balanceMagnitudeRadS * radToDeg;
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

    bool oversteerCorrecting = (rawCanInput.espInterventionTorqueNm * processedSignalsLayer.yawRateRadS) < 0.0f;
    float escConfirm = (rawCanInput.escInterventionActive && oversteerCorrecting) ? clamp(std::abs(rawCanInput.espInterventionTorqueNm) / std::max(activeConfig().escConfirmTorqueRefNm, 1.0f), 0.0f, 1.0f) : 0.0f;

    stateEstimationLayer.chassisBalanceAdjustment = calculateLateralChassisBalanceAdjustment(stateEstimationLayer.balanceState, stateEstimationLayer.balanceMagnitudeRadS, rawCanInput.escOff, stateEstimationLayer.rearOverrunSlipMps, escConfirm);
    float lateralDynamicLock = stateEstimationLayer.lateralFeedbackLock + stateEstimationLayer.chassisBalanceAdjustment;
    bool oversteerEscOff = (stateEstimationLayer.balanceState == ChassisBalanceState::OVERSTEER) && rawCanInput.escOff;

    if (stateEstimationLayer.cornerEntryPredicted && !oversteerEscOff) {
        lateralDynamicLock += activeConfig().cornerEntryLockBoost * stateEstimationLayer.stabilityMarginPct * lateralStabilityAuthority(stateEstimationLayer, rawCanInput.reverseGear);
    }

    float latCap = std::abs(activeConfig().maxLateralDynamicLockCap);
    lateralDynamicLock = clamp(lateralDynamicLock, -latCap, latCap);

    return feedforwardLock + lateralDynamicLock;
}

// ----------------------------------------------------------------------------
// Safety limits and output stage
// ----------------------------------------------------------------------------
void updateAbsDecoupleGuard(float safeDt) {
    if (rawCanInput.absActive) {
        filterState.absBrakeEventEndTimer = activeConfig().absEventHoldoffS;
        filterState.absBrakeEventActive = true;
    } else if (filterState.absBrakeEventActive) {
        filterState.absBrakeEventEndTimer -= safeDt;

        if (filterState.absBrakeEventEndTimer <= 0.0f) {
            filterState.absBrakeEventActive = false;
        }
    }
}

void applyReleaseShaper(float rawTargetLock, float safeDt) {
    float change = rawTargetLock - finalHaldexOutput.targetLockPct;
    bool braking = rawCanInput.brakePressure >= activeConfig().brakeAttenuationStartBar;
    bool instantRelease = braking || (stateEstimationLayer.balanceState == ChassisBalanceState::OVERSTEER);

    if (change < 0.0f && !instantRelease) {
        change = std::max(change, -activeConfig().releaseRateDownPctS * safeDt);
    }

    finalHaldexOutput.targetLockPct = clamp(finalHaldexOutput.targetLockPct + change, 0.0f, 100.0f);
}

bool evaluateLaunchAndKickdown(float V, float safeDt) {
    if (filterState.launchControlHoldTimer > 0.0f) {
        filterState.launchControlHoldTimer -= safeDt;
    }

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
    safeDt = clamp(dtSeconds, kMinCycleTimeS, kMaxCycleTimeS);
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
    updateAbsDecoupleGuard(safeDt);

    if (!rawCanInput.reverseGear) {
        estimateSteeringAndYaw(rawCanInput, processedSignalsLayer, filterState, stateEstimationLayer, V, safeDt);
    } else {
        stateEstimationLayer.kinematicYawConfidence = 1.0f;
    }

    estimateWheelTorque(rawCanInput, stateEstimationLayer);
    estimateReactiveSlip(rawCanInput, processedSignalsLayer, stateEstimationLayer, V);
    estimateLateralDynamics(rawCanInput, processedSignalsLayer, stateEstimationLayer, V, filterState.roadMuRatio);

    if (!rawCanInput.reverseGear) {
        lockAccumulator = calculatePredictiveLocks(V);
    } else {
        stateEstimationLayer.baseSpeedLock = 0.0f;
        stateEstimationLayer.proactiveTorqueLock = 0.0f;
        stateEstimationLayer.chassisBalanceAdjustment = 0.0f;
        stateEstimationLayer.cornerEntryPredicted = false;
        stateEstimationLayer.sideslipRateRadS = 0.0f;
        stateEstimationLayer.balanceState = ChassisBalanceState::NEUTRAL;
        stateEstimationLayer.balanceMagnitudeRadS = 0.0f;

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

    if (evaluateLaunchAndKickdown(V, safeDt)) {
        rawTargetLock = 100.0f;
    }

    if (filterState.absBrakeEventActive) {
        finalHaldexOutput.targetLockPct = 0.0f;
    } else {
        applyReleaseShaper(rawTargetLock, safeDt);
    }
}
