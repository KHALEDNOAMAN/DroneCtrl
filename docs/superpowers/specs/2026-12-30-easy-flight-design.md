# Easy flight mode and friendlier controls

Date: 2026-12-30. Approved by Khaled ("تمام 1").

## Why

Khaled found manual flight hard on both the computer and the phone. The cause:
manual mode today is attitude mode. The sticks set bank angles and the throttle
sets thrust around hover. Let go of the sticks and the drone levels out but
keeps sliding, and its height creeps up or down. DJI's own simulator manual
calls this mode "significantly more difficult to control". DJI's default is
P mode, where the drone holds position and brakes automatically on release.
Keys are also all-or-nothing, so every press is a step input.

He also said that with the phone on its side, part of the screen is hard to
see. From a 844x390 screenshot: the gate counter text is faint, and the sticks
sit at fixed spots near the screen edge.

## Goals

- **Easy is the default manual mode.**
  - Sticks and keys command velocity in the drone's heading frame: forward/back, left/right, climb/sink, yaw rate.
  - Centred sticks mean: brake to a stop, hold that spot, and hold that altitude.
- **Pro is today's attitude mode, unchanged.**
  - It is selectable from a toggle on the HUD and with the G key.
- **Keyboard input ramps.** A key reaches full deflection over about 0.2 s and recentres the same way. This applies in both modes.
- **Phone sticks float.** A stick's centre is where the thumb lands inside that stick's zone, as Apple's HIG recommends. Its resting position stays visible so people know where to touch.
- **Landscape phone.** The gate counter is readable, and the sticks clear the notch and the screen edges (safe-area insets).
- **Honest labelling.**
  - Easy is a simulator assist layered above the same attitude PIDs, like the autopilot. The UI and README say so.
  - The claim "same control code runs on an ESP32" refers to the attitude controller and stays true.

## Non-goals

- No change to physics, the attitude PIDs or the autopilot.
- No tutorial or training levels. That was option 3 and was not picked.
- No acro mode.

## Anti-goals

These would make the work a failure even if it ran:

- Easy mode drifts away when the sticks are released.
- Pro mode behaves differently from today.
- The autopilot hand-back breaks.
- Any number on screen that the code does not back.

## Approaches considered

1. **Easy as default plus Pro (picked):** a velocity and position-hold assist, plus key ramps and the phone fixes. This fixes the root cause on every device.
2. Altitude hold, key ramps and phone fixes only. The drone would still slide on release.
3. Option 1 plus a guided first-flight tutorial. Bigger scope.

## Decided

- The assist reuses the autopilot's structure: velocity error, then acceleration, then tilt (a = g·tilt), then slew-limited attitude setpoints, then the existing attitude PIDs. Altitude uses a target that the throttle stick moves at the climb rate.
- Limits:

  | Setting | Value |
  |---|---|
  | Horizontal speed at full stick | 8 m/s |
  | Climb and sink rate | 3 m/s |
  | Yaw | the existing ±1.5 rad/s |
  | Tilt | autopilot maxTilt |

- **Position hold:** once the horizontal sticks are centred and speed is under 0.5 m/s, latch the spot and steer back to it.
- **Sticks get a mild expo curve:** y = 0.65x + 0.35x³.
- Pressing the G key in AUTO only switches the assist setting; it does not take control. The assist (easy or pro) is shown on the mode badge.

## Left to the builder

Gains for the hold loops (start from the autopilot's), CSS details, and the exact contrast values.
