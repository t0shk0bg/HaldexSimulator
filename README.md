# HaldexController

PC simulator for the Haldex Gen5 AWD torque controller.

The goal is to run the production controller code on a PC, feed it real CAN bus data recorded during vehicle testing, tune the calibration parameters, and finally compile a static library ready to be deployed to the real vehicle ECU.

---

## Target platform

> **Note.** This controller is developed for the **Continental MK100 IPB** ABS/ESC module.

> **Note.** The drivetrain model (per-gear ratios and final drives) is built for the transverse DSG gearboxes **DQ380 / DQ381 / DQ500**.

---

## How it works

```
[Real vehicle]
     |
     | CAN logger (OBD / custom hardware)
     v
 [.csv / .log file]
     |
     v
[HaldexController PC simulator]
     |
     | compare output vs. real behavior
     | adjust HaldexControlConfig parameters
     v
[Tuned calibration]
     |
     v
[Static library  →  Vehicle ECU]
```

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
  core/         — main controller logic (signal processing, state estimation, lock calculation, safety)
  types/        — CAN input, config, physics, and state structs
  logging/      — diagnostics and telemetry output
  main.cpp      — PC entry point (replay loop)
tests/
  unit/         — isolated tests for each calculation stage
  simulation/   — full-loop tests with synthetic sensor scenarios
scripts/        — build.bat (Windows) / build.sh (Mac)
CMakeLists.txt
BUILDING.md     — full build instructions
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

## Input data format

The simulator reads a frame-by-frame CAN snapshot. Each frame maps to `CanInputLayer`:

| Field                    | Unit       | Description                          |
|--------------------------|------------|--------------------------------------|
| `vehicleSpeedKmh`        | km/h       | Vehicle reference speed              |
| `wheelSpeedFl/Fr/Rl/Rr`  | km/h       | Individual wheel speeds              |
| `throttlePct`            | 0–100 %    | Accelerator pedal position           |
| `steeringAngleDeg`       | degrees    | Steering column angle                |
| `gear` / `reverseGear`   | —          | Current gear and reverse flag        |
| `actualTorqueSumNm`      | Nm         | Engine torque delivered              |
| `yawRateDegS`            | °/s        | Yaw rate from IMU                    |
| `lateralAccelG`          | g          | Lateral acceleration from IMU        |
| `longitudinalAccelG`     | g          | Longitudinal acceleration from IMU  |
| `brakePressure`          | bar        | Brake circuit pressure               |
| `absActive`              | bool       | ABS intervention flag                |
| `escOff`                 | bool       | ESC-off mode active                  |
| `selectedDriveMode`      | 0/1        | NORMAL = 0, SPORT = 1                |

---

## Configuration

All tunable parameters live in `HaldexControlConfig` (`src/types/configTypes.hpp`). A separate config exists for each drive mode:

```cpp
HaldexCalibration calib;
calib.configs[NORMAL] = { ... };
calib.configs[SPORT]  = { ... };
setupHaldexControl({ calib.configs[NORMAL], calib.configs[SPORT] });
```

**`HaldexControlConfig`** — controller behaviour, one instance per drive mode:

| Group                  | Examples                                                      |
|------------------------|---------------------------------------------------------------|
| Base lock              | `baseLockLowSpeed`, `baseLockHighSpeedCutMps`                 |
| Proactive / throttle   | `throttleProactiveGain`, `maxFeedforwardLockCap`              |
| Reactive slip          | `slipReactiveGain`, `slipTriggerThresholdMps`                 |
| Slip compensation      | `steeringSlipCompensationEnabled`, `slipCompYawConfidenceFloor` |
| Lateral dynamics       | `chassisBalanceGain`, `balanceUndersteerThresholdRadS`        |
| Lock release           | `releaseRateDownPctS`                                         |
| ABS behaviour          | `absEventHoldoffS`                                            |
| Parking / low speed    | `steeringReductionMaxAngleRad`, `parkingDeactivationAngleRad` |
| Signal filtering       | `signalFilterTimeConstant`, `wheelOscillationFilterTime`      |

**`VehiclePhysicsConfig`** — vehicle-specific constants, set once per platform:

```cpp
VehiclePhysicsConfig phys;
phys.massKg           = 1550.0f;
phys.engineMaxTorque  = 400.0f;
phys.wheelbase        = 2.63f;
// ... other fields
setupVehiclePhysics(phys);
```

| Field               | Description                                          |
|---------------------|------------------------------------------------------|
| `massKg`            | Vehicle mass — affects load transfer calculations    |
| `engineMaxTorque`   | Peak engine torque, used to normalize feedforward    |
| `gears[8]`          | Per-gear `{ratio, final drive}`, used for wheel torque |
| `wheelbase`         | Axle distance — used in the kinematic yaw model      |
| `tireMaxLateralG`   | Friction ellipse lateral limit                       |
| `tireMaxLongG`      | Friction ellipse longitudinal limit                  |
| `drivetrainEfficiency` | Gearbox + driveshaft losses                       |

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
