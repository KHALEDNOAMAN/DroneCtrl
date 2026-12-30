# Easy Flight Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make manual flight easy by default (velocity and position hold), keep today's attitude mode as Pro, ramp keys, and fix the phone sticks and the landscape HUD.

**Architecture:** A pure `pilotAxes` layer turns keys and sticks into four axes in [-1, 1]. Keys ramp over time, and sticks get expo. Pro maps the axes exactly as today. A new `EasyAssist` maps them to velocity setpoints. From there it reuses the autopilot's cascade (velocity, then acceleration, then tilt, then the attitude PIDs). App picks between the two from `GameState.assist`.

**Tech Stack:** React Three Fiber, TypeScript, vitest, and the existing headless flight check.

**Spec:** docs/superpowers/specs/2026-12-30-easy-flight-design.md

## Global Constraints

- The physics, the attitude PIDs and the Autopilot are unchanged.
- Pro produces exactly today's `readManualInputs` output for the same unramped axes.
- Easy limits:

  | Setting | Value |
  |---|---|
  | Horizontal speed at full stick | 8 m/s |
  | Climb and sink rate | 3 m/s |
  | Yaw rate | 1.5 rad/s |
  | Tilt | AUTOPILOT.maxTilt |

- The key ramp reaches full deflection in 0.2 s.
- Stick expo is y = 0.65x + 0.35x³.
- Position hold latches once both horizontal axes are inside 0.08 and speed is under 0.5 m/s.
- UI copy: the badge shows "EASY" or "PRO". The help text says Easy is "a simulator assist on top of the same attitude controller".
- No em dashes in copy.

## Review Focus

1. **Switching Easy and Pro mid-flight:** no jump in thrust or attitude, and no stale hold point.
2. **Hand-back to AUTO from Easy and back again:** the autopilot resumes as before.
3. **Easy on the ground:** zero throttle with the drone on the pad does not dig the altitude target below the ground or wind up.
4. **Wind on:** a released Easy drone stays within about 1 m of its hold point.
5. **A floating stick started near the zone edge:** it still reaches full deflection.

---

### Task 1: pilot axes, key ramp, expo

**Files:**
- Create `simulator/src/input/pilotAxes.ts`.
- Test in `simulator/src/input/pilotAxes.test.ts`.

**Interfaces:**
- Produces the following.
  - `interface Axes { throttle: number; yaw: number; forward: number; right: number }`
    - forward +1 is nose down (W).
    - right +1 is roll right (D).
  - `class KeyRamp`, with `update(keys: Record<string, boolean>, dt: number): Axes`.
  - `expo(x: number): number`.
  - `pilotAxes(ramped: Axes, sticks: Sticks): Axes`. It sums the axes and clamps the result to ±1.
  - `proInputs(a: Axes): ControlInputs`. It gives the same numbers `readManualInputs` gives today.

- [ ] **Step 1: Write the failing tests in `pilotAxes.test.ts`.**
  - The ramp reaches 0.5 after 0.1 s of W, and 1 after 0.2 s.
  - The ramp returns to 0 within 0.2 s after release.
  - Opposite keys give 0.
  - `expo`:
    - `expo(0.5)` equals 0.36875.
    - `expo(1)` equals 1.
    - `expo(-1)` equals -1.
  - `pilotAxes` clamps the sum of key and stick to ±1.
  - `proInputs` at full forward equals `readManualInputs({w:true}, ZERO_STICKS)`.
- [ ] **Step 2: Run `npm test -- pilotAxes`.** Expected: FAIL, because the module is missing.
- [ ] **Step 3: Implement `pilotAxes.ts`.**
  - Make `readManualInputs` delegate to `proInputs`.
- [ ] **Step 4: Run `npm test`.** Expected: PASS, with all existing tests still green.
- [ ] **Step 5: Commit.**

### Task 2: EasyAssist

**Files:**
- Create `simulator/src/engine/EasyAssist.ts`.
- Test in `simulator/src/engine/EasyAssist.test.ts`.
- Modify `simulator/tools/flight-check.mjs`.

**Interfaces:**
- Produces `class EasyAssist` with these methods.
  - `reset(position: Vector3)`: latch the altitude and the hold point at the current state.
  - `update(a: Axes, position: Vector3, velocity: Vector3, yaw: number, dt: number): ControlInputs`.
- Consumes `PHYSICS`, `AUTOPILOT` and `PIDController`.

- [ ] **Step 1: Write the failing tests.** Each test flies the real `DroneSimulator` at 1/120 s.
  - **Release brakes:** start from hover at 8 m. Hold forward for 3 s, then release. Within 3 s the speed is under 0.5 m/s.
  - **Release holds height:** in the same run, the altitude stays within 0.5 m of 8 m throughout.
  - **Throttle climbs:** full throttle for 2 s gives a climb of 4 to 7 m, and the climb rate stays at or under 3.3 m/s.
  - **Hold against wind:** apply a constant wind force for 10 s with the sticks released. The drone ends within 1.2 m of the latch point.
  - **Ground:** on the pad with throttle -1 for 3 s, the thrust stays at or under hover. Then one second of full throttle lifts the drone over 1 m, so there is no wind-up.
- [ ] **Step 2: Run `npm test -- EasyAssist`.** Expected: FAIL.
- [ ] **Step 3: Implement `EasyAssist.ts`.**
  - **Horizontal velocity setpoint:** the heading-frame `(forward, right) × 8 m/s`, rotated to world.
    - When latched, the setpoint is instead `kp × (hold − position)`, clamped to 3 m/s.
  - **Velocity loop:** accel = `velKp × error`, clamped to `maxHorizontalAccel`.
  - **Tilt mapping:** use the autopilot's sign conventions, then the slew limit.
  - **Altitude:** the target moves at `throttle × 3` m/s. Clamp it to at least the current ground height and to within 2 m of the actual altitude. Then `altPID` gives the vertical accel, followed by tilt compensation.
  - **Yaw:** yaw rate = `yaw axis × 1.5`.
- [ ] **Step 4: Run `npm test`.** Expected: PASS.
- [ ] **Step 5: Add a headless scenario to `flight-check.mjs`.**
  - The scenario is "easy: forward 3 s, release, braked and holding".
  - Add it to the PASS gate.
- [ ] **Step 6: Run `npm run check`.** Expected: PASS.
- [ ] **Step 7: Commit.**

### Task 3: wire Easy and Pro into the app

**Files:**
- Modify the following.
  - `simulator/src/App.tsx`
  - `simulator/src/types/index.ts`
  - `simulator/src/components/FlightModeBadge.tsx`
  - `simulator/src/components/ControlsHelp.tsx`
- Test: extend `simulator/src/components/*.test.tsx` where there is a component test.

**Interfaces:**
- `GameState.assist: 'easy' | 'pro'`, with the default `'easy'`.
- The G key toggles the assist.
- FlightModeBadge takes `assist` and an `onToggleAssist` button.

- [ ] **Step 1: Write the failing tests.**
  - The badge in MANUAL shows EASY by default.
  - Clicking the assist button calls `onToggleAssist`.
  - The help text contains "a simulator assist on top of the same attitude controller".
- [ ] **Step 2: Run the tests.** Expected: FAIL.
- [ ] **Step 3: Implement the wiring.**
  - `step()` uses `keyRamp.update`, then `pilotAxes`, then either `easy.update` or `proInputs`.
  - Call `easy.reset(engine.position)` at these moments:
    - the takeover from AUTO,
    - the switch to easy,
    - Fly it.
- [ ] **Step 4: Run `npm test`, `npm run typecheck` and `npm run check`.** Expected: PASS.
- [ ] **Step 5: Commit.**

### Task 4: floating sticks and landscape HUD

**Files:**
- Modify the following.
  - `simulator/src/components/TouchSticks.tsx` and its test
  - `simulator/src/styles/index.css`
  - `simulator/tools/visual-check.mjs`

**Interfaces:** TouchSticks props are unchanged.

- [ ] **Step 1: Write the failing test.** A touch that lands 30 px off the pad centre reads (0, 0) at touch-down. Moving 60 px from that point gives full deflection.
- [ ] **Step 2: Run the test.** Expected: FAIL.
- [ ] **Step 3: Implement the sticks and the CSS.**
  - The origin is the touch-down point.
  - The knob base is drawn at the origin while held, and returns to rest on release.
  - Each zone is the bottom half of its side of the screen.
  - The sticks get safe-area padding on all sides.
  - The gate counter gets stronger contrast.
  - Call `navigator.vibrate?.(8)` on takeover.
- [ ] **Step 4: Run `npm test`, `npm run build` and `node tools/visual-check.mjs`.** Expected: PASS.
- [ ] **Step 5: Commit.**

### Task 5: README and push

- [ ] **Step 1: Document the modes.** Add Easy (default) and Pro to the simulator README controls section, with the honest assist note.
- [ ] **Step 2: Run the full suite.**
- [ ] **Step 3: Commit.**
- [ ] **Step 4: Push through the device and verify the live site.**
