import { Vector3 } from 'three';
import { PIDController } from './PIDController';
import { ControlInputs } from '../types';
import { Axes } from '../input/pilotAxes';
import { AUTOPILOT, PHYSICS } from '../utils/constants';
import { clamp } from '../utils/helpers';

/**
 * Easy flight: the sticks ask for a velocity, not a bank angle, and centred
 * sticks mean "stop here and stay". This is the beginner mode DJI ships as P
 * mode. It is a simulator assist layered on top of the same attitude PIDs the
 * board runs, built like the autopilot's outer loops:
 *
 *   sticks -> velocity setpoint -> acceleration -> tilt -> attitude PIDs
 *   throttle stick -> climb rate; centred -> altitude hold
 */
export const EASY = {
  /** Horizontal speed at full stick. */
  maxSpeed: 8, // m/s
  /** Climb or sink rate at full throttle stick. */
  maxClimb: 3, // m/s
  /** Yaw rate at full stick, the same as Pro. */
  maxYawRate: 1.5, // rad/s
  /** Inside this the horizontal sticks count as centred. */
  deadzone: 0.08,
  /** Below this speed with the sticks centred, the drone latches a hold point. */
  latchSpeed: 0.5, // m/s
  /** Position hold: metres off the spot -> metres per second back to it. */
  holdKp: 1.2,
  holdMaxSpeed: 3, // m/s
  /** Velocity loop. The integral only runs while holding: it learns the wind. */
  velKp: 2.0,
  velKi: 0.8,
  velIntegralMax: 3, // m/s^2 of wind it can cancel
  /** Climb-rate loop: vertical speed error -> vertical acceleration. */
  climbKp: 3.0,
};

export class EasyAssist {
  private rollCmd = 0;
  private pitchCmd = 0;
  private holding = false;
  private hold = new Vector3();
  private windEstimate = new Vector3();
  private altTarget = 0;
  private climbing = false;
  private altPID = new PIDController(
    AUTOPILOT.altKp,
    AUTOPILOT.altKi,
    AUTOPILOT.altKd,
    -AUTOPILOT.maxVerticalAccel,
    AUTOPILOT.maxVerticalAccel,
    AUTOPILOT.altIntegralMax,
  );
  // Scratch vectors, so the 120 Hz loop allocates nothing.
  private vSet = new Vector3();
  private accel = new Vector3();

  /** Start fresh at the current spot: hold this altitude, brake, then latch. */
  reset(position: Vector3) {
    this.rollCmd = 0;
    this.pitchCmd = 0;
    this.holding = false;
    this.windEstimate.set(0, 0, 0);
    this.altTarget = position.y;
    this.climbing = false;
    this.altPID.reset();
  }

  update(a: Axes, position: Vector3, velocity: Vector3, yaw: number, dt: number): ControlInputs {
    const sinYaw = Math.sin(yaw);
    const cosYaw = Math.cos(yaw);

    // --- Horizontal: what speed do we want? -----------------------------------
    const sticksCentred = Math.abs(a.forward) < EASY.deadzone && Math.abs(a.right) < EASY.deadzone;
    const speed = Math.hypot(velocity.x, velocity.z);
    if (!sticksCentred) {
      this.holding = false;
      // Nose is -Z in the body frame: forward is (-sin, -cos), right is (cos, -sin).
      this.vSet.set(
        (-a.forward * sinYaw + a.right * cosYaw) * EASY.maxSpeed,
        0,
        (-a.forward * cosYaw - a.right * sinYaw) * EASY.maxSpeed,
      );
    } else {
      if (!this.holding && speed < EASY.latchSpeed) {
        this.holding = true;
        this.hold.copy(position);
      }
      if (this.holding) {
        this.vSet.set(this.hold.x - position.x, 0, this.hold.z - position.z).multiplyScalar(EASY.holdKp);
        const l = this.vSet.length();
        if (l > EASY.holdMaxSpeed) this.vSet.multiplyScalar(EASY.holdMaxSpeed / l);
      } else {
        this.vSet.set(0, 0, 0); // braking
      }
    }

    // --- Velocity loop -> acceleration ----------------------------------------
    const ex = this.vSet.x - velocity.x;
    const ez = this.vSet.z - velocity.z;
    if (this.holding) {
      this.windEstimate.x = clamp(this.windEstimate.x + ex * EASY.velKi * dt, -EASY.velIntegralMax, EASY.velIntegralMax);
      this.windEstimate.z = clamp(this.windEstimate.z + ez * EASY.velKi * dt, -EASY.velIntegralMax, EASY.velIntegralMax);
    }
    this.accel.set(ex * EASY.velKp + this.windEstimate.x, 0, ez * EASY.velKp + this.windEstimate.z);
    const am = this.accel.length();
    if (am > AUTOPILOT.maxHorizontalAccel) this.accel.multiplyScalar(AUTOPILOT.maxHorizontalAccel / am);

    // --- Acceleration -> tilt, the same mapping as the autopilot ---------------
    const accelForward = this.accel.x * sinYaw + this.accel.z * cosYaw;
    const accelRight = this.accel.x * cosYaw - this.accel.z * sinYaw;
    const rollTarget = clamp(-accelRight / PHYSICS.gravity, -AUTOPILOT.maxTilt, AUTOPILOT.maxTilt);
    const pitchTarget = clamp(accelForward / PHYSICS.gravity, -AUTOPILOT.maxTilt, AUTOPILOT.maxTilt);
    const maxStep = AUTOPILOT.attitudeSlewRate * dt;
    this.rollCmd += clamp(rollTarget - this.rollCmd, -maxStep, maxStep);
    this.pitchCmd += clamp(pitchTarget - this.pitchCmd, -maxStep, maxStep);

    // --- Vertical: climb rate while the stick is off centre, else hold height --
    let verticalAccel: number;
    if (Math.abs(a.throttle) >= EASY.deadzone) {
      this.climbing = true;
      verticalAccel = clamp(
        (a.throttle * EASY.maxClimb - velocity.y) * EASY.climbKp,
        -AUTOPILOT.maxVerticalAccel,
        AUTOPILOT.maxVerticalAccel,
      );
      this.altTarget = position.y;
    } else {
      if (this.climbing) {
        // Just let go: hold the height reached, from a clean loop.
        this.climbing = false;
        this.altTarget = position.y;
        this.altPID.reset();
      }
      verticalAccel = this.altPID.compute(this.altTarget, position.y, dt);
    }

    const tiltCompensation = Math.max(0.5, Math.cos(this.rollCmd) * Math.cos(this.pitchCmd));
    const throttle = clamp(
      (PHYSICS.mass * (PHYSICS.gravity + verticalAccel)) / 4 / tiltCompensation,
      0,
      PHYSICS.maxThrustPerMotor,
    );

    return {
      throttle,
      roll: this.rollCmd,
      pitch: this.pitchCmd,
      // E (+1) yaws the same way as in Pro.
      yaw: (0 - a.yaw) * EASY.maxYawRate,
    };
  }
}
