#include "sim/haldexSimRig.hpp"

#include "core/haldexController.hpp"
#include "sim/haldexActuatorModel.hpp"

float runHaldexSimCycle(float dt) {
    haldexControllerExecutionTask(dt);

    return simulateHaldexActuator(finalHaldexOutput.targetLockPct, dt);
}
