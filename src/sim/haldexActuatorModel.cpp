#include "sim/haldexActuatorModel.hpp"

HaldexActuatorModel haldexActuatorModel;
HaldexActuatorState haldexActuatorState;

float simulateHaldexActuator(float demandPct, float dt) {
    bool engaging = demandPct > haldexActuatorState.achievedLockPct;
    float tau = engaging ? haldexActuatorModel.engageTauS : haldexActuatorModel.releaseTauS;
    float alpha = dt / (tau + dt);
    haldexActuatorState.achievedLockPct += alpha * (demandPct - haldexActuatorState.achievedLockPct);

    return haldexActuatorState.achievedLockPct;
}
