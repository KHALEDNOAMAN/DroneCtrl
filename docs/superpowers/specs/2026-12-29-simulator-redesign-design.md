# Simulator redesign

Date: 2026-12-29. Approved by Khaled in chat.

## Why

The simulator at drone-ctrl.vercel.app is the link recruiters open from the GitHub profile,
the pinned repos and the CV. In the first 30 seconds it should look striking and make it
clear there is real engineering behind it, not a toy. Today it opens straight into the
sim with about 7 panels over the scene, the drone is built from boxes and cylinders, and
on a phone there is no way to fly it: input is keyboard only.

## Goals

1. **Look:** a "realistic but light" scene. Metal that reflects, a physical sky, glowing
   LEDs and gates, a dense forest, all running smoothly on a mid-range phone.
2. **Start screen:** what the project is, three real numbers, and two ways in.
3. **HUD:** less on screen while flying; detail one tap away.
4. **Mobile:** fly it with touch.

## Non-goals

- Changing the flight controller, PID gains, autopilot behaviour or the HIL protocol.
- New gameplay (scores, levels, multiplayer).
- Downloaded 3D models or textures that need a licence. Everything is built in code.

## Anti-goals (a failure even if it works)

- Slower or janky on a phone than today.
- The HIL link to a real ESP32 becomes hidden or harder to find. It is what sets this
  apart from a flight game.
- The live demo breaks while this is in progress.
- Any number on screen that the code does not back.

## Approach

Picked: **"realistic but light"**, on the existing React Three Fiber stack.

Considered and dropped:
- *Photoreal* (downloaded drone model, real terrain): impressive, heavy on phones, and a
  licence to manage.
- *Stylised low-poly polish only*: light, but misses the realism Khaled asked for.

Techniques, from the list Khaled shared:

| Technique | Use |
|---|---|
| PBR + environment map | Drone body and motors reflect the sky. Biggest single gain. |
| Rayleigh scattering | Physical sky and sun replace the gradient sky. |
| Emission + bloom | Arm LEDs, lit gates. |
| Instancing | Hundreds of trees and grass in a few draw calls. |
| ACES tone mapping | Already the R3F default; tune exposure for the new light. |
| Volumetric light | Sun shafts, desktop only, off on phones. |
| Motion blur | Propeller blur discs only, not full screen. |
| Quaternion rotation | Last step, only if the headless flight check gives the same result. |

Not used: ray tracing (not real time in a browser), subdivision surfaces (a modelling-time
tool; rounded geometry instead), feather groom and inverse kinematics (no place in a drone
scene).

## What Khaled will see

- **Start screen:** the drone hovering with spinning props. Title, one line on what it is,
  three numbers backed by the repo (250 Hz loop, 4-state EKF, 90 host tests), buttons
  "Fly it" and "Watch autopilot". A small link to the HIL docs.
- **Flying:** attitude indicator in a corner and two lines of key numbers. A drawer button
  opens telemetry, PID tuning and HIL.
- **Phone:** two on-screen sticks (throttle and yaw left, pitch and roll right), compact
  HUD, effects scaled down automatically.

## How it ships

- Work on branch `redesign`. Vercel builds a preview link for it; `main` and the live
  demo stay untouched until Khaled approves the preview.
- Every step must keep `npm run typecheck`, `npm run build` and `npm run check`
  (headless flight check) passing.
- Performance budget checked on a throttled mobile profile before merge.

## Left to the builder

Exact palette, drone proportions, tree count per device tier, and drawer layout, within
the rules above.
