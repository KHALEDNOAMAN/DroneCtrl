<div align="center">

# 🚁 DroneCtrl

**Quadcopter Flight Controller with PID Stabilization, Sensor Fusion & Interactive 3D Simulator.**

[![CI](https://github.com/KHALEDNOAMAN/DroneCtrl/actions/workflows/ci.yml/badge.svg)](https://github.com/KHALEDNOAMAN/DroneCtrl/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Language](https://img.shields.io/badge/language-C++_|_MATLAB_|_TypeScript-blue.svg)](#)
[![Live demo](https://img.shields.io/badge/demo-drone--ctrl.vercel.app-orange.svg)](https://drone-ctrl.vercel.app)

</div>

![DroneCtrl simulator in flight](assets/simulator-flight.png)

DroneCtrl is an open-source flight control system that bridges the gap between hardware engineering and software simulation. It provides a robust C++ firmware for ESP32/Arduino-based quadcopters, featuring real-time PID stabilization and sensor fusion. Alongside the firmware, it includes an interactive 3D web simulator to test algorithms and tune parameters safely before real-world flight.

## Overview

DroneCtrl is a complete quadcopter flight control system designed for learning and experimentation. It combines real ESP32/Arduino firmware with an interactive 3D web simulator, allowing you to understand drone stabilization without needing physical hardware.

The system implements industry-standard techniques: an extended Kalman filter for attitude estimation with online gyro bias correction, PID control loops for attitude stabilization, and a motor mixer that preserves control authority under saturation.

The control, estimation and safety code carries no Arduino dependency, so the same source the flight controller runs is linked by the host unit tests and flown by the software-in-the-loop harness. That is what makes the claims below checkable rather than asserted: every number in [Verification](docs/verification.md) is produced by `make run`.

---

## ✨ Key Features

- 🧠 **Real ESP32/Arduino firmware** for quadcopter control
- 🎯 **4-state extended Kalman filter** for attitude, with online gyro bias estimation and adaptive accelerometer rejection
- ⚖️ **PID stabilization** (pitch, roll, yaw) with gains derived from a plant model, not guessed
- 🔀 **Saturation-aware motor mixer** that sacrifices throttle rather than attitude authority
- 🛡️ **Latching failsafe state machine** with a documented land-versus-cut policy per fault
- 🧪 **90 host unit tests** on the exact flight headers, no board and no dependencies
- ✈️ **Software-in-the-loop harness** flying 9 scenarios with injected faults, plus an 800-run Monte Carlo campaign
- 🔁 **Hardware in the loop** over MAVLink: the ESP32 flies a simulated airframe from the browser over WebSerial, in lockstep, with a virtual board for CI
- 📡 **MAVLink v2 telemetry** that QGroundControl reads, checked byte for byte against pymavlink
- ⏱️ **Measured loop timing**: period jitter and missed deadlines reported from the board, a FreeRTOS control task on the ESP32
- 🛰️ **Go ground station** with a live dashboard, Prometheus metrics and Kubernetes manifests, deployed to a kind cluster in CI
- 🔌 **CAN telemetry frame encoding** with transfer counting and gap detection
- 📈 **Flight log output and analysis plots**
- 🤖 **Waypoint autopilot (simulator-only)**: cascaded guidance, velocity and attitude loops
- 🎮 **Interactive 3D web simulator** (Three.js)
- 📊 **Telemetry dashboard** with real-time gauges and an artificial horizon
- 🎛️ **Configurable PID tuning interface** with live controller output
- ⏱️ **Fixed-timestep physics**, so flight behaviour does not change with frame rate

## 🏗️ Architecture

Block diagrams of the control loop and of how the three test harnesses attach to the same source: [docs/architecture.md](docs/architecture.md).

```text
MPU6050 IMU → Sensor Fusion → PID Controller → Motor Mixer → ESC → Motors
                                           ↑
                                  Setpoint from RC in firmware
                                  or waypoints in the simulator
```

Waypoints and AUTO mode exist only in the browser simulator. The firmware has
manual RC setpoints and no firmware waypoint mission or AUTO flight mode.
In the simulator, AUTO takes waypoints from the browser autopilot rather than
sticks through the same three nested loops a production flight stack uses:

```text
waypoint  →  position error   →  velocity setpoint      (guidance, ~ once per step)
             velocity error   →  acceleration command   (velocity loop)
             acceleration cmd →  roll / pitch / thrust  (attitude mapping)
                              →  attitude PID → motor mixer
```

Only the outer two loops are autopilot-specific. The attitude loop is the same
PID stack a pilot flies through by hand, so both modes share one controller and
the tuning panel affects both. This waypoint implementation is simulator-only;
the firmware does not read GPS coordinates or accept firmware waypoint missions.

### Flying it yourself: Easy and Pro

Manual flight starts in **Easy**. The sticks (or W/S, A/D, Space/Shift, Q/E)
ask for a speed, not a bank angle. Let go and the drone brakes, holds its spot
and holds its height, the way DJI's P mode does. Easy is a simulator assist
built like the autopilot's outer loops, on top of the same attitude controller;
`npm run check` flies it headless (take off, dash in gusting wind, let go,
hand back to the autopilot) and fails if it drifts or loses height.

**Pro** (press G, or tap EASY on the HUD) is the controller as the board flies
it: the sticks set roll and pitch angles and the throttle sets thrust. On a
phone each stick centres wherever your thumb lands in its half of the screen.

## 🛠️ Tech Stack

| Layer | Technology |
| :--- | :--- |
| **Firmware** | C++, Arduino, ESP32, PlatformIO |
| **Sensors** | MPU6050 (IMU); BMP280 (Barometer) and GPS planned |
| **Estimation** | Extended Kalman filter, gyro bias estimation, innovation monitoring |
| **Control** | Cascaded PID, saturation-aware motor mixing, failsafe state machine |
| **Modelling** | MATLAB and Octave, plant identification, pole placement |
| **Verification** | Host unit tests, software-in-the-loop, MIL/SIL equivalence, fault injection, GitHub Actions |
| **Simulator & HUD** | TypeScript, React, Three.js (@react-three/fiber, @react-three/drei), WebGL |
| **Telemetry & HIL** | MAVLink v2, WebSerial, FreeRTOS, pymavlink cross-check |
| **Ground station** | Go (standard library only), Server-Sent Events, Prometheus, Docker, Kubernetes, kind |

## ⚙️ How It Works

### Flight Controller Loop
A fixed 250 Hz loop, in four steps: read the IMU and step the estimator, feed the estimate and the receiver into the flight state machine, run the attitude PIDs if and only if that machine allows it, then mix to four ESC outputs. The sequence lives once, in `flight_loop.h`, and the board, the SIL harness and the HIL build all call it. `main.cpp` is wiring and nothing else, because logic that lands there is logic that cannot be tested without a board and a flight.

On the ESP32 the step is a FreeRTOS task released every 4 ms by `vTaskDelayUntil`, at a higher priority than telemetry. On both boards `loop_timing.h` measures the period actually achieved and the board reports its jitter and missed deadlines over MAVLink. That measurement is why the receiver was rewritten: four sequential `pulseIn()` calls block for most of a 20 ms receiver frame, so the old loop could not have run at 250 Hz. It now decodes edges in pin interrupts.

### State Estimation
A four-state extended Kalman filter estimates roll, pitch and the gyro's two horizontal bias terms. The accelerometer is used as an observation of the gravity vector rather than pre-converted into angles, and `R` is inflated in proportion to how far the measured magnitude departs from 1 g, so a manoeuvring airframe de-weights the update instead of reading its own acceleration as tilt.

The interesting comparison is not the static one. With a clean accelerometer, the complementary filter this replaced settles only about 0.4 degrees off under a 2 deg/s gyro bias, and the tests say so rather than overstating the case. The difference appears when the accelerometer stops being usable: over ten seconds of gyro-only propagation the old filter walks off by about 20 degrees, while the EKF, carrying bias as a state, stays inside 3.

![Gyro bias estimation and attitude error](assets/sil-estimator.png)

Full derivation, tuning and the two sign errors that used to cancel each other: [docs/state_estimation.md](docs/state_estimation.md).

### PID Stabilization
Three PIDs, with derivative on measurement, a derivative low-pass expressed as a time constant so its cutoff does not move with the loop rate, and an integrator that is held whenever the mixer reports it could not deliver last step's torque.

The gains are derived from the plant rather than guessed. For the modelled airframe one microsecond of roll command produces about 13.3 deg/s² of angular acceleration, which sets `omega_n^2 = 13.3 Kp` and `2 zeta omega_n = 13.3 Kd + 1.8`; solving for 6 rad/s and a damping ratio of 0.75 gives the values in `config.h`.

![Roll step response](assets/sil-attitude.png)

### Motor Mixing
X configuration. The naive mix clamps each motor independently, and that clamp is where attitude authority quietly goes missing: once a motor hits the ceiling the extra command is discarded, the four outputs no longer differ by the torque the controller asked for, and the airframe stops responding in roll exactly at the high throttle where it is least forgiving.

This mixer treats the differential torques as the thing worth protecting and the common throttle as the thing that can give way. It computes the widest throttle window that keeps every motor in range, moves the requested throttle into it, and only scales the torques themselves if they cannot fit at any throttle, equally on all axes so the commanded direction survives even when its magnitude cannot. Sacrificing altitude to hold attitude is nearly always right, because a quadcopter that has lost attitude control cannot recover altitude either.

### Failsafes
A latching state machine with an explicit policy per fault, rather than an implicit one in the order of a few if statements:

| Fault | Response | Why |
| :--- | :--- | :--- |
| Signal loss | controlled descent from the last healthy throttle | still controllable and still knows its attitude |
| Low battery | controlled descent | known in advance; the remaining charge is for this |
| Excessive tilt | cut power | past this angle the controller cannot recover it |
| Estimator diverged | cut power | attitude unknown, so every command is a guess |

Failsafes latch. A receiver that recovers mid-descent does not silently hand control back, because that is how an airframe ends up climbing again while someone walks towards it.

![Failsafe descent after receiver loss](assets/sil-failsafe.png)

## 🧪 Verification

```bash
cd firmware/test && make run              # 90 unit tests, ~3 s, no dependencies
cd firmware/sil  && make run              # 9 SIL scenarios with fault injection, ~3 s
cd firmware/sil  && make monte-carlo      # 800 randomised airframes against fixed gains
cd firmware/sil  && make hil-loopback     # every scenario again, through the HIL MAVLink link
python3 tools/mavlink_crosscheck.py       # telemetry against pymavlink, both directions
cd simulator     && npm run hil-check     # browser HIL session against the firmware loop
cd groundstation && go test -race ./...   # ground station
cd matlab && octave-cli verify_mil_sil.m  # MATLAB model against the C++ flight code
cd firmware      && pio run               # nano, esp32 and esp32_hil builds
```

The control, estimation and safety headers carry no Arduino dependency, so the tests and the simulator link the same source the flight controller runs. A control law verified in a separate implementation has only been verified as a separate implementation.

**The harness rejected the gains this project shipped with.** Mean attitude looked fine, which is what makes the failure mode easy to miss; the actuators told the real story.

![ESC commands before and after retuning](assets/sil-gain-fix.png)

| | Before | After |
| :--- | :--- | :--- |
| Hover ESC range | 1000 to 2000 us | 1398 to 1419 us |
| Steady flight on an ESC rail | continuous | 0 of 2796 samples |
| Roll RMS in hover | unstable | 0.11 deg |
| Roll step, 15 deg commanded | not tracked | 15.0 deg, 15% overshoot, 0.38 s to 90% |
| One motor at 70% thrust | past 45 deg in 6 s | peak 0.7 deg |

The old gains are kept as a scenario that **passes by failing**, so if they are ever reintroduced and the harness stops objecting, CI turns red.

What the SIL model does not contain: blade flapping, ground effect, propeller inflow, battery sag under load, ESC nonlinearity, structural flex. It is good enough to catch a sign error, an unstable gain, a windup bug or a failsafe that does not fire. It is not good enough to predict flight time, and the gains above are tuned for the simulated airframe, not a substitute for bench tuning on real hardware.

### How far do those gains travel

Every document here says the gains are derived for one airframe, 1 kg with a 0.15 m arm and 6 N motors, and are a starting point rather than a substitute for bench tuning. That is honest as far as it goes, and it leaves the obvious question unanswered. `make monte-carlo` answers it: hold the gains fixed, randomise the airframe, and see what survives.

Over 800 draws spanning mass 0.4x to 3x, rotational inertia 0.25x to 5x, motor thrust 0.5x to 2.5x, arm length 0.5x to 2x and motor lag 10 to 150 ms, **97 percent held**.

![Monte Carlo robustness](assets/sil-monte-carlo.png)

The failures are not scattered. Five randomised parameters collapse into the one number the controller actually feels, the plant gain, proportional to `arm x thrust / inertia`:

| Plant gain vs design | Trials | Lost control |
| :--- | ---: | ---: |
| below 0.25 | 85 | 10.6% |
| 0.25 to 0.5 | 193 | 4.7% |
| 0.5 to 1.0 | 244 | 0% |
| above 1.0 | 278 | 2.2% |

Below half the design gain, which in practice means an airframe with three to five times the modelled inertia, the loop's bandwidth has dropped by the same factor and it can no longer reject the disturbance in time. Every one of those failures is an excessive-tilt cut, which is the symptom you would predict. The smaller cluster above 1.0 is the opposite problem: high gain against a slow actuator, all of them at motor lag beyond 80 ms, where the neglected actuator pole has moved close to the crossover.

CI fails the campaign below 90 percent, so a change that narrows the envelope is caught even when every named scenario still passes.

### Hardware in the loop

The ESP32 runs the real flight loop while a simulator owns its IMU and motors, over MAVLink (`HIL_SENSOR` in, `HIL_ACTUATOR_CONTROLS` out) in lockstep. Flash `pio run -e esp32_hil`, open the simulator in Chrome, and press **Connect ESP32**. The board flies a port of the SIL airframe, the one its gains were derived for, and the 3D scene draws it. With no board, `sil_flight --hil-board` stands in for one over a pipe, which is how CI tests the browser side. Details: [docs/hil.md](docs/hil.md).

**HIL found a real defect: losing the receiver in flight cut the motors instead of landing.** The state machine started its descent from the throttle on the failing step, and every receiver driver reports zero throttle with a lost signal, so the descent began at zero and went straight to a cut. The unit tests and the SIL scenario had both kept hover throttle on the lost step, which no receiver does. The HIL link loses the signal the way a real one is lost, and that exposed it. Fixed in `flight_state.h`, with a regression test that uses exactly the receiver's inputs; the full account is in [docs/verification.md](docs/verification.md#what-hil-found).

### Telemetry and the ground station

The board speaks MAVLink v2, so QGroundControl shows it as a quadrotor with attitude, battery and armed state ([docs/mavlink.md](docs/mavlink.md)). Every SIL scenario also writes the telemetry the board would have sent as a `.tlog`. [`groundstation/`](groundstation/) is a Go service that receives it over UDP, or replays a `.tlog`, and serves a live dashboard, JSON, Server-Sent Events and Prometheus metrics. It ships as a distroless container with Kubernetes manifests for the restricted Pod Security Standard, and CI deploys it to a kind cluster and checks it serves a vehicle.

### Model in the loop

[`matlab/`](matlab/) holds a second implementation of the same plant, estimator, controller and mixer, in plain `.m` files that run in Octave so CI needs no MATLAB licence. The firmware hand-rolls its matrix algebra into fixed-size arrays because it targets an ATmega328; this version is the readable one, where the EKF is four lines and a pole moves in one edit.

`tune_gains.m` makes the gain derivation executable: it identifies the plant numerically from the model, cross-checks that against the closed form, places the closed-loop poles, and prints the values that are in `config.h`. `verify_mil_sil.m` then checks the two implementations against each other, driving both from the same pseudo-random generator so they see identical noise and any divergence is a difference in the models rather than in the dice. They agree to 0.03 degrees RMS.

That check also found a real error on its first run, and a single scenario would have missed it. Details in [matlab/README.md](matlab/README.md).

Details of the rest, including the defect the unit tests found on their first run: [docs/verification.md](docs/verification.md).

## 🚀 Getting Started

### Prerequisites
- Node.js (v16+)
- PlatformIO IDE

### Hardware Setup
1. Connect the ESP32 to the MPU6050 IMU via I2C.
2. Wire the 4 ESC signal lines to the ESP32 pins in [docs/wiring_diagram.md](docs/wiring_diagram.md#esp32-devkit-pins) (not the Nano's: GPIO 6 to 11 are the ESP32's flash).
3. Ensure proper power distribution and grounding.

### Firmware Flash
1. Open the project in PlatformIO.
2. Connect your ESP32 via USB.
3. Build and upload the firmware.

### Simulator
To run the local 3D web simulator and telemetry dashboard:
```bash
cd simulator
npm install
npm run dev
```

The control law has a headless test that flies the full circuit with no browser
and no renderer, and fails if the autopilot cannot complete laps, drifts off
heading, or behaves differently at a different timestep:
```bash
cd simulator
npm run check
```

## 📂 Project Structure

```text
DroneCtrl/
├── firmware/          # ESP32 and Arduino C++ flight controller
│   ├── include/       # Estimator, control law, mixer, state machine, drivers
│   ├── src/           # main.cpp, which is wiring and nothing else
│   ├── test/          # Host unit tests, plain g++, no dependencies
│   ├── sil/           # Software-in-the-loop harness and flight logs
│   └── platformio.ini # Build configuration, plus a host environment
├── simulator/         # Three.js 3D web simulator + React telemetry HUD
│   ├── src/engine/    # Physics, PID controller, autopilot (no React, no renderer)
│   ├── src/components/# Scene and HUD
│   └── tools/         # Headless flight check
├── matlab/            # MATLAB/Octave model, gain derivation, MIL vs SIL check
├── tools/             # Flight log plotting
└── docs/              # Architecture, state estimation, verification, wiring
```

## 🎛️ PID Tuning Guide

The gains in `config.h` are derived from the airframe model in `firmware/sil`, not tuned by hand. If your airframe differs, redo the derivation in [docs/verification.md](docs/verification.md) with your own mass, arm length and motor thrust, then check the result with `cd firmware/sil && make run` before flying it.

If you would rather tune empirically:
1. **P (Proportional)**: Increase until the drone oscillates rapidly, then reduce by 20 to 30%. This provides the immediate corrective force.
2. **D (Derivative)**: Increase to dampen the P-term oscillations and soften the response to rapid changes. Too much D causes jitter, and past a point it stops being jitter and becomes the actuators chattering between their stops while mean attitude still looks acceptable. Watch the motor outputs, not just the attitude.
3. **I (Integral)**: Increase slowly to hold attitude against external forces such as wind or an off-centre CG.

## 🕹️ Simulator Controls

| Action | Control |
| :--- | :--- |
| **Throttle Up/Down** | `Space` / `Shift` |
| **Pitch Forward/Back** | `W` / `S` |
| **Roll Left/Right** | `A` / `D` |
| **Yaw Left/Right** | `Q` / `E` |
| **Toggle autopilot** | `M` |
| **Cycle camera** (chase / cinematic / FPV / top-down) | `C` |
| **Toggle wind** | `R` |
| **PID tuning panel** | `P` |
| **Toggle telemetry** | `T` |
| **Hide help** | `H` |

The simulator starts in **AUTO** and flies the circuit on its own. Touching any
flight control hands you the aircraft, exactly as a ground station drops out of
mission mode on manual input.

## 🗺️ Roadmap

- [x] Basic stabilization
- [x] 3D simulator
- [x] Waypoint circuit and autopilot in the 3D simulator
- [ ] Firmware GPS waypoint navigation
- [ ] BMP280 barometer integration
- [x] Extended Kalman filter with gyro bias estimation
- [x] Host unit tests and software-in-the-loop with fault injection
- [x] MATLAB model with executable gain derivation and a MIL/SIL equivalence check
- [x] Hardware in the loop: the real flight loop on the ESP32, driven by MAVLink over WebSerial ([docs/hil.md](docs/hil.md))
- [ ] Magnetometer, which is what would make a yaw state observable
- [ ] Optical flow integration
- [ ] Return to home (RTH) failsafe
- [ ] FPV camera feed streaming

## 📸 Screenshots

### Autopilot on final approach to a gate
![DroneCtrl simulator flying its circuit on autopilot](assets/simulator-flight.png)

### Cinematic camera
![DroneCtrl airframe banking mid-circuit](assets/simulator-hud.png)

The HUD shows live altitude, ground and vertical speed, heading, battery and
per-motor RPM, plus an artificial horizon. While the autopilot is engaged it
also reports its current phase, target gate, range and altitude error.

### Live Demo
**[drone-ctrl.vercel.app](https://drone-ctrl.vercel.app)** runs in the browser,
no install. It starts on autopilot, so you can watch it fly a lap before taking
over.

To run it locally instead:
```bash
cd simulator
npm install
npm run dev
```

## 🤝 Contributing
Contributions are welcome! Please feel free to submit a Pull Request. Make sure to read [CONTRIBUTING.md](CONTRIBUTING.md) before getting started.

## 📜 License
This project is licensed under the MIT License - see the LICENSE file for details.

## 🙏 Acknowledgments
- Inspired by MultiWii and Betaflight.
- Three.js community for excellent WebGL resources.
