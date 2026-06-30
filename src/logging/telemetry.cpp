#include "telemetry.hpp"

#include "core/haldexController.hpp"

#include <cstdio>

void sendHaldexTelemetryHeader() {
    printf("LOCK_DMD,SLIP_DEV,CORNER,SLIP_MPS,REAR_OVRRN,ABS_EVT,DT,TORQUE_NM,"
           "CONF,GRIP,BRAKE_P,BASE_LOCK,PRO_LOCK,REACT_LOCK,BAL_ADJ,"
           "SPD_KMH,WFL,WFR,WRL,WRR,THROT,STEER,GEAR,"
           "MODE,ABS,ASR,ESC,LC,KD,BRAKEP2,YAW,LAT_G,LONG_G,ESC_OFF,SIDESLIP_RATE,ROAD_MU,ESP_TQ,LOCK_HW\n");
}

void sendHaldexTelemetry(float safeDt, float achievedLockPct) {
    printf("%.1f,%.4f,%d,%.3f,%.3f,%d,%.4f,%.1f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%d,%d,%d,%d,%d,%d,%d,%.1f,%.1f,%.2f,%.2f,%d,%.4f,%.3f,%.1f,%.1f\n",
           finalHaldexOutput.targetLockPct,                   // 1
           stateEstimationLayer.chassisSlipDeviationRadS,     // 2
           stateEstimationLayer.cornerEntryPredicted ? 1 : 0, // 3
           stateEstimationLayer.frontRearSlipMps,             // 4
           stateEstimationLayer.rearOverrunSlipMps,           // 5
           filterState.absBrakeEventActive ? 1 : 0,           // 6
           safeDt,                                            // 7
           stateEstimationLayer.anticipatedWheelTorqueNm,     // 8
           stateEstimationLayer.wheelDataConfidence,          // 9
           stateEstimationLayer.tireGripAvailablePct,         // 10
           rawCanInput.brakePressure,                         // 11
           stateEstimationLayer.baseSpeedLock,                // 12
           stateEstimationLayer.proactiveTorqueLock,          // 13
           stateEstimationLayer.reactiveSlipLock,             // 14
           stateEstimationLayer.chassisBalanceAdjustment,     // 15
           rawCanInput.vehicleSpeedKmh,                       // 16
           rawCanInput.wheelSpeedFl,                          // 17
           rawCanInput.wheelSpeedFr,                          // 18
           rawCanInput.wheelSpeedRl,                          // 19
           rawCanInput.wheelSpeedRr,                          // 20
           rawCanInput.throttlePct,                           // 21
           rawCanInput.steeringAngleDeg,                      // 22
           rawCanInput.gear,                                  // 23
           rawCanInput.selectedDriveMode,                     // 24
           rawCanInput.absActive ? 1 : 0,                     // 25
           rawCanInput.asrInterventionActive ? 1 : 0,         // 26
           rawCanInput.escInterventionActive ? 1 : 0,         // 27
           rawCanInput.launchControlFlag ? 1 : 0,             // 28
           rawCanInput.kickdown ? 1 : 0,                      // 29
           rawCanInput.brakePressure,                         // 30
           rawCanInput.yawRateDegS,                           // 31
           rawCanInput.lateralAccelG,                         // 32
           rawCanInput.longitudinalAccelG,                    // 33
           rawCanInput.escOff ? 1 : 0,                        // 34
           stateEstimationLayer.sideslipRateRadS,             // 35
           filterState.roadMuRatio,                           // 36
           rawCanInput.espInterventionTorqueNm,               // 37
           achievedLockPct                                    // 38
    );
}
