# HaldexController

PC simulator for the Haldex Gen5 AWD torque controller.

The goal is to run the production controller code on a PC, feed it real CAN bus data recorded during vehicle testing, tune the calibration parameters, and finally compile a static library ready to be deployed to the real vehicle ECU.

---

## Target platform

> **Note.** This controller is developed for the **Continental MK100 IPB** ABS/ESC module.

> **Note.** The drivetrain model (per-gear ratios and final drives) is built for the transverse DSG gearboxes **DQ380 / DQ381 / DQ500**.

---

## How it works

1. **Record** — drive the vehicle and log CAN bus data (wheel speeds, yaw rate, throttle, steering, etc.)
2. **Simulate** — replay the log through the simulator and inspect the lock % output per frame
3. **Tune** — adjust `HaldexControlConfig` parameters for NORMAL and SPORT modes
4. **Deploy** — build as a static library and flash to the ECU

---

## Controller pipeline

Each control cycle runs through five stages:

1. **Signal filtering** — raw CAN values are cleaned of noise before any calculations
2. **State estimation** — slip between front and rear axles, yaw error, and available tire grip are derived from the filtered signals
3. **Lock calculation** — proactive components (speed, throttle, cornering) are summed into a base lock demand
4. **Modifiers** — the demand is scaled down for parking maneuvers, heavy braking, or low grip conditions; reactive slip adds directly on top when the axle difference exceeds the threshold
5. **Safety overrides** — launch control and kickdown force 100%; ABS commands the coupling fully open; engagement is instant (the actuator pump is the rate limit) and off-throttle release is gently rate-limited

The output of each cycle is `targetLockPct` — a value from 0 to 100% sent to the Haldex coupling.

---

## Project structure

```
src/
  configs/   — tunable calibration (controller config, vehicle physics)
  core/      — controller logic, calibration, CAN frame, controller state
  logging/   — diagnostics and telemetry
  sim/       — actuator model and simulation rig
  main.cpp   — PC entry point
tests/       — unit and simulation tests
scripts/     — build scripts
```

---

## Building

See [BUILDING.md](BUILDING.md) for prerequisites and step-by-step instructions for Windows and Mac.

Quick start:

```bat
# Windows
scripts\build.bat

# Mac / Linux
scripts/build.sh
```

---

## Input data

Each recorded CAN frame maps to one `CanInputLayer` struct (`src/core/canFrame.hpp`) — wheel speeds, vehicle reference speed, yaw rate, accelerations, throttle, steering, brake pressure, gear, drive mode and the relevant ESP/ABS/ASR flags. The header documents every field and its unit, and is the source of truth.

---

## Configuration

Tunable controller behaviour lives in `HaldexControlConfig` (`src/configs/controllerConfig.hpp`), with a separate instance per drive mode (NORMAL / SPORT). Vehicle-specific constants — engine torque, the per-gear drive table, wheelbase, tire grip limits — live in `VehiclePhysicsConfig` (`src/configs/physicsConfig.hpp`) and are set once per platform.

Both headers document every parameter inline and hold their default values; treat them as the source of truth rather than duplicating numbers here.

```cpp
setupHaldexControl({normalCfg, sportCfg});  // one config per drive mode
setupVehiclePhysics(physConfig);
```

---

## Running tests

```bat
# Windows (from project root)
cd build
ctest --output-on-failure -C Release -V

# Mac / Linux
cd build
ctest --output-on-failure -V
```

---

## Roadmap

- [ ] CSV replay loader with configurable column mapping
- [ ] Telemetry export (lock %, slip, yaw error) for plotting
- [ ] Static library build target for ECU deployment
- [ ] Additional drive modes (e.g. SNOW, TRACK)
- [ ] CI with real-world log regression tests
