#pragma once

// One full simulator step: run the controller (which writes the lock demand into
// finalHaldexOutput.targetLockPct), then advance the actuator plant. Returns the achieved lock %.
// This is the seam between the real controller logic and the PC harness (main / integration tests).
float runHaldexSimCycle(float dt);
