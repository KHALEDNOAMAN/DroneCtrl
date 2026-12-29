# Simulator Redesign Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the DroneCtrl browser simulator look striking and realistic, add a start screen, a calmer HUD with a drawer, and touch flying on phones, without changing flight behaviour.

**Architecture:** Same React Three Fiber app in `simulator/`. Pure logic (input mixing, stick maths, device quality tier, on-screen facts) moves into small modules with unit tests. Visual work is verified by a headless Playwright check that screenshots desktop and phone views and compares frame time against `main`.

**Tech Stack:** React 18, @react-three/fiber 8, @react-three/drei 9, three 0.160, Vite 5, TypeScript 5. New dev deps: `vitest@1.6.1`. New dep: `@react-three/postprocessing@2.19.1`.

**Spec:** `docs/superpowers/specs/2026-12-29-simulator-redesign-design.md`

## Global Constraints

- All work on branch `redesign`. `main` and drone-ctrl.vercel.app untouched until Khaled approves the Vercel preview.
- Every task leaves `npm run typecheck`, `npm run build`, `npm run check` and `npm test` passing (run in `simulator/`).
- No downloaded 3D models, textures or HDR files. Everything is built in code.
- Do not change PID gains, `Autopilot`, `HilController` protocol, or the input magnitudes: throttle `HOVER_THRUST_PER_MOTOR ± 2.2`, pitch `∓0.45` (W negative), roll `±0.45` (A positive), yaw `±1.5` (Q positive).
- Every number shown on screen comes from `src/config/facts.ts`, and its test checks it against the repo.
- Phone frame time must be no worse than `main` on the same machine (Task 10).
- No em dashes in any UI copy.

## Review Focus

1. **Touch then keyboard, or both at once:** moving a stick hands control to the pilot exactly like a flight key (AUTO to MANUAL); key and stick on the same axis add and clamp. Test in Task 2.
2. **Start screen swallowing input:** flight keys pressed on the start screen must not move the drone or change mode. Test in Task 9.
3. **Phone rotated or resized:** sticks and HUD stay on screen in portrait 390x844 and landscape 844x390. Screenshots in Task 10.
4. **Weak device:** low tier turns off shadows, bloom and sun shafts and caps tree count. Test in Task 1.
5. **HIL on a phone:** the drawer still shows the HIL section, with the existing "Needs WebSerial" note, instead of hiding it. Test in Task 8.

---

### Task 1: Test harness, quality tier, and facts

**Files:**
- Modify: `simulator/package.json` (add `vitest@1.6.1`, script `"test": "vitest run"`)
- Create: `simulator/src/config/quality.ts`, `simulator/src/config/facts.ts`
- Test: `simulator/src/config/quality.test.ts`, `simulator/src/config/facts.test.ts`

**Interfaces:**
- Produces: `type Tier = 'low' | 'high'`; `interface Quality { tier: Tier; treeCount: number; grassCount: number; shadows: boolean; bloom: boolean; sunShafts: boolean; dpr: [number, number] }`; `detectTier(env: { touch: boolean; cores: number; dpr: number }): Tier`; `qualityFor(tier: Tier): Quality`; `FACTS: { loopHz: number; ekfStates: number; hostTests: number }`.

- [ ] **Step 1: Write failing tests**

```ts
// quality.test.ts
expect(detectTier({ touch: true,  cores: 8, dpr: 3 })).toBe('low');
expect(detectTier({ touch: false, cores: 2, dpr: 1 })).toBe('low');
expect(detectTier({ touch: false, cores: 8, dpr: 1 })).toBe('high');
const low = qualityFor('low');
expect(low).toMatchObject({ shadows: false, bloom: false, sunShafts: false });
expect(low.treeCount).toBeLessThanOrEqual(300);
expect(low.dpr[1]).toBeLessThanOrEqual(1.5);
expect(qualityFor('high')).toMatchObject({ shadows: true, bloom: true, sunShafts: true });
```

```ts
// facts.test.ts: read repo files with node:fs relative to simulator/
expect(FACTS.loopHz).toBe(Number(/LOOP_FREQUENCY_HZ = ([\d.]+)f/.exec(config_h)![1]));
expect(FACTS.ekfStates).toBe(Number(/State \((\d+)\)/.exec(attitude_ekf_h)![1]));
expect(FACTS.hostTests).toBe(countOf(/void test_[a-z0-9_]+\(/g, allFilesUnder('../firmware/test')));
```

- [ ] **Step 2:** `cd simulator && npm test`. Expected: FAIL, modules missing.
- [ ] **Step 3:** Implement. `detectTier`: low when `touch` or `cores <= 4`. High: trees 900, grass 4000, dpr `[1, 2]`. Low: trees 260, grass 0, dpr `[1, 1.5]`. `FACTS = { loopHz: 250, ekfStates: 4, hostTests: 90 }`.
- [ ] **Step 4:** `npm test`. Expected: PASS. Also run typecheck, build, check.
- [ ] **Step 5:** Commit `simulator: test harness, device quality tier, checked facts`.

### Task 2: Manual input module

**Files:**
- Create: `simulator/src/input/manualInputs.ts`
- Modify: `simulator/src/App.tsx` (`step()` uses it; the key list stays the source of `FLIGHT_KEYS`)
- Test: `simulator/src/input/manualInputs.test.ts`

**Interfaces:**
- Produces: `interface Sticks { throttle: number; yaw: number; pitch: number; roll: number }` (each in `[-1, 1]`, pitch `+1` = stick forward); `ZERO_STICKS: Sticks`; `readManualInputs(keys: Record<string, boolean>, sticks: Sticks): ControlInputs`; `sticksActive(s: Sticks): boolean` (any axis magnitude > 0.08).

- [ ] **Step 1: Failing tests** with the exact values from Global Constraints:

```ts
const H = HOVER_THRUST_PER_MOTOR;
expect(readManualInputs({}, ZERO_STICKS)).toEqual({ throttle: H, roll: 0, pitch: 0, yaw: 0 });
expect(readManualInputs({ ' ': true, w: true, a: true, q: true }, ZERO_STICKS))
  .toEqual({ throttle: H + 2.2, roll: 0.45, pitch: -0.45, yaw: 1.5 });
expect(readManualInputs({}, { throttle: 0.5, yaw: -1, pitch: 1, roll: -0.5 }))
  .toEqual({ throttle: H + 1.1, roll: 0.225, pitch: -0.45, yaw: -1.5 });
// same axis from key and stick adds, then clamps to the key range
expect(readManualInputs({ w: true }, { ...ZERO_STICKS, pitch: 1 }).pitch).toBe(-0.45);
expect(sticksActive({ ...ZERO_STICKS, roll: 0.05 })).toBe(false);
expect(sticksActive({ ...ZERO_STICKS, roll: 0.2 })).toBe(true);
```

- [ ] **Step 2:** `npm test`, expect FAIL.
- [ ] **Step 3:** Implement; in `App.tsx` keep a module-level `sticks: Sticks` object, pass it to `readManualInputs`, and in `step()` call `setFlightMode('MANUAL')` path when `sticksActive(sticks)` (same rule as flight keys).
- [ ] **Step 4:** `npm test && npm run check`. Expected: PASS, and the flight check output identical to before.
- [ ] **Step 5:** Commit `simulator: one input path for keys and sticks`.

### Task 3: Touch sticks

**Files:**
- Create: `simulator/src/input/stickMath.ts`, `simulator/src/components/TouchSticks.tsx`
- Modify: `simulator/src/App.tsx`, `simulator/src/styles/index.css`
- Test: `simulator/src/input/stickMath.test.ts`

**Interfaces:**
- Consumes: `Sticks` from Task 2.
- Produces: `stickVector(dx: number, dy: number, radius: number): { x: number; y: number }` (unit-circle clamp, deadzone 0.08, screen-down `dy` gives `y < 0`); `<TouchSticks sticks={Sticks} visible={boolean} />` that writes into the passed object.

- [ ] **Step 1: Failing tests:** `stickVector(0,0,60)` is `{0,0}`; `stickVector(3,0,60)` is `{0,0}` (deadzone); `stickVector(120,0,60)` is `{1,0}`; `stickVector(0,60,60).y` is `-1`; length of `stickVector(60,60,60)` is `1` within 1e-9.
- [ ] **Step 2:** `npm test`, expect FAIL.
- [ ] **Step 3:** Implement. Left stick: x to `yaw` (right = negative, matching E), y to `throttle`. Right stick: x to `roll` (right = negative, matching D), y to `pitch`. Pointer events with `setPointerCapture`; release resets that stick's axes to 0. Shown when `matchMedia('(pointer: coarse)')` matches.
- [ ] **Step 4:** `npm test`, typecheck, build.
- [ ] **Step 5:** Commit `simulator: two on-screen sticks for touch`.

### Task 4: Physical sky and environment light

**Files:**
- Create: `simulator/src/components/SkyAndLight.tsx`
- Modify: `simulator/src/components/Environment.tsx` (replace `<GradientSky>`; keep `GradientSky.tsx` in the repo, unused)
- Modify: `simulator/src/App.tsx` (Canvas `gl.toneMappingExposure`)

**Interfaces:**
- Consumes: `Quality` from Task 1.
- Produces: `<SkyAndLight sun={[number, number, number]} quality={Quality} />`, using drei `<Sky>` (Rayleigh) and drei `<Environment resolution={64}>` with the same `<Sky>` as its child, so the env map comes from the sky and nothing is downloaded. Sun stays `SUN_POSITION = [-150, 34, -240]`.

- [ ] **Step 1:** Implement; tune `rayleigh`, `turbidity`, `mieCoefficient` for a late-afternoon look; exposure in `[0.8, 1.2]`; directional light from the sun, shadows only when `quality.shadows`.
- [ ] **Step 2:** typecheck, build, check; then `node tools/visual-check.mjs` once it exists (Task 10). Until then, screenshot with the Task 10 script's capture function by hand.
- [ ] **Step 3:** Commit `simulator: Rayleigh sky and sky-lit environment map`.

### Task 5: Instanced forest and grass

**Files:**
- Modify: `simulator/src/components/Environment.tsx` (`Forest` becomes instanced; add `Grass`)

**Interfaces:**
- Consumes: `Quality.treeCount`, `Quality.grassCount`.
- Produces: `<Forest count={number} />`, `<Grass count={number} />`, each one `InstancedMesh` per part (trunk, two cone layers, grass blade), layout from the existing golden-angle spiral extended to `count`, deterministic (no `Math.random`).

- [ ] **Step 1:** Implement; keep trees clear of every gate and of the flight corridor (reuse the existing exclusion if present, else skip any tree within `GATE_RADIUS * 3` of a checkpoint in `CHECKPOINTS`).
- [ ] **Step 2:** typecheck, build, check, screenshot.
- [ ] **Step 3:** Commit `simulator: instanced forest and grass sized by device tier`.

### Task 6: Drone model

**Files:**
- Modify: `simulator/src/components/DroneModel.tsx`

**Interfaces:**
- Consumes: existing `motorSpeedsRef`.
- Produces: same component and props. Rounded body (drei `RoundedBox`), carbon arms, metal motor bells (`metalness >= 0.8`, lit by the Task 4 env map), arm LEDs with `emissive` (front pair green, rear pair red), prop blur discs whose opacity follows each motor's speed.

- [ ] **Step 1:** Implement.
- [ ] **Step 2:** typecheck, build, check, screenshot in chase and FPV cameras.
- [ ] **Step 3:** Commit `simulator: detailed drone with metal, LEDs and prop blur`.

### Task 7: Glow and sun shafts

**Files:**
- Create: `simulator/src/components/Effects.tsx`
- Modify: `simulator/package.json` (`@react-three/postprocessing@2.19.1`), `simulator/src/App.tsx`, `simulator/src/components/Environment.tsx` (gates get `emissive`, the active gate brighter)

**Interfaces:**
- Consumes: `Quality`.
- Produces: `<Effects quality={Quality} sunRef={RefObject<Mesh>} />`. `Bloom` when `quality.bloom`, `GodRays` from a sun mesh when `quality.sunShafts`, nothing at all on low tier (no `EffectComposer` mounted).

- [ ] **Step 1:** Implement.
- [ ] **Step 2:** typecheck, build, check, screenshot high and low tier.
- [ ] **Step 3:** Commit `simulator: bloom and sun shafts on capable devices`.

### Task 8: Compact HUD and drawer

**Files:**
- Create: `simulator/src/components/HudCompact.tsx`, `simulator/src/components/Drawer.tsx`
- Modify: `simulator/src/App.tsx`, `simulator/src/styles/index.css`, `simulator/src/types/index.ts` (`GameState.drawerOpen: boolean`)
- Test: `simulator/src/components/Drawer.test.tsx` (vitest + `@testing-library/react`, jsdom; add both as dev deps here)

**Interfaces:**
- Consumes: existing `TelemetryPanel`, `PIDTuningPanel`, `HilPanel`, `ControlsHelp`, `AttitudeIndicator`, `ScoreDisplay`, `FlightModeBadge`.
- Produces: `<HudCompact telemetry gameState status />` (attitude indicator, gate counter, altitude and speed only); `<Drawer open onClose sections={{ telemetry, pid, hil, help }} />`. Existing keys keep working: `T` opens the drawer on telemetry, `P` on PID, `H` on help; `Esc` closes.

- [ ] **Step 1: Failing tests:** drawer renders the four section titles when open; renders nothing interactive when closed; with `navigator.serial` undefined, the HIL section contains the text "Needs WebSerial".
- [ ] **Step 2:** `npm test`, expect FAIL.
- [ ] **Step 3:** Implement. Remove the `@media (max-width: 720px) { .hil-panel { display: none; } }` rule so phones see the note.
- [ ] **Step 4:** `npm test`, typecheck, build, check.
- [ ] **Step 5:** Commit `simulator: compact HUD, details in a drawer`.

### Task 9: Start screen

**Files:**
- Create: `simulator/src/components/StartScreen.tsx`
- Modify: `simulator/src/App.tsx`, `simulator/src/types/index.ts` (`GameState.uiPhase: 'start' | 'flying'`, initial `'start'`)
- Test: `simulator/src/components/StartScreen.test.tsx`

**Interfaces:**
- Consumes: `FACTS` (Task 1).
- Produces: `<StartScreen onFly={() => void} onWatch={() => void} />`. Copy, exactly: title `DroneCtrl`; line `Quadcopter flight controller. The same control code runs on an ESP32 and in this simulator.`; three facts rendered from `FACTS` as `${loopHz} Hz control loop`, `${ekfStates}-state EKF`, `${hostTests} host tests`; buttons `Fly it` (MANUAL) and `Watch autopilot` (AUTO); link `Fly it with a real ESP32` to `https://github.com/KHALEDNOAMAN/DroneCtrl/blob/main/docs/hil.md`. Behind it the scene renders with the drone hovering and the camera slowly orbiting.

- [ ] **Step 1: Failing tests:** the three facts render with values from `FACTS`; clicking each button calls its handler; the HIL link has the exact href.
- [ ] **Step 2:** Add an App-level test or a `step()` guard test: while `uiPhase === 'start'`, `readManualInputs` is not consulted and `FLIGHT_KEYS` do not call `setFlightMode` (Review Focus 2).
- [ ] **Step 3:** `npm test`, expect FAIL.
- [ ] **Step 4:** Implement.
- [ ] **Step 5:** `npm test`, typecheck, build, check.
- [ ] **Step 6:** Commit `simulator: start screen with checked numbers`.

### Task 10: Visual and performance check, preview

**Files:**
- Create: `simulator/tools/visual-check.mjs`; `package.json` script `"visual": "node tools/visual-check.mjs"`

**Interfaces:**
- Produces: a script that builds and serves `dist/` with `vite preview`, opens Chromium (software WebGL) at desktop 1280x800, phone portrait 390x844 and landscape 844x390 with touch emulation, clicks through start screen to flying, saves screenshots to `simulator/tools/out/`, fails on any page error, and measures mean frame time over 10 s of autopilot on the phone profile. Run it on `main` once to record the baseline in `tools/out/baseline.json`.

- [ ] **Step 1:** Implement and record the `main` baseline.
- [ ] **Step 2:** Run on `redesign`. Expected: no page errors; sticks and HUD inside the viewport in both phone orientations (assert element bounding boxes); phone mean frame time `<=` baseline.
- [ ] **Step 3:** Push `redesign`; open the Vercel preview link in a real browser; send Khaled the link and screenshots.
- [ ] **Step 4:** Commit `simulator: visual and performance check`.

### Task 11 (last, gated): Quaternion attitude

**Files:**
- Modify: `simulator/src/engine/DronePhysics.ts`

**Interfaces:**
- Produces: orientation stored as a `Quaternion` and integrated from body rates; `rotation` (`Vector3` of pitch, yaw, roll) kept as a derived read-only view so `Autopilot`, the PIDs, telemetry and HIL see the same values.

- [ ] **Step 1:** Record `npm run check` output on the current engine.
- [ ] **Step 2:** Implement.
- [ ] **Step 3:** `npm run check`. Gate: every reported metric within 1% of Step 1 and the circuit still completed. If not, revert this task entirely and report why.
- [ ] **Step 4:** Commit `engine: quaternion attitude integration`.
