#pragma once

// SIMULATION ONLY. Models the Haldex hydraulic pump/clutch actuator: the controller emits a lock
// demand (finalHaldexOutput.targetLockPct) and the real coupling tracks it with first-order pump
// dynamics — building pressure (engage) is slower than dumping it (release). This lives outside
// haldex_core; on the car the physical pump plays this role and the deployed controller only emits
// the raw demand.
struct HaldexActuatorModel {
    // Time constant [s] while building lock (pump pressurises) — the slower direction.
    float engageTauS = 0.12f;

    // Time constant [s] while releasing lock (dump valve) — faster than engage.
    float releaseTauS = 0.06f;
};

struct HaldexActuatorState {
    // Physically realised coupling lock [%], lagging the controller demand.
    float achievedLockPct = 0.0f;
};

extern HaldexActuatorModel haldexActuatorModel;
extern HaldexActuatorState haldexActuatorState;

// Advance the actuator one step toward demandPct with the direction-dependent time constant;
// returns the achieved lock %.
float simulateHaldexActuator(float demandPct, float dt);
