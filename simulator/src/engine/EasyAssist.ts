import { Euler, Vector3 } from 'three';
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
  /** Velocity loop: speed error -> acceleration. */
  velKp: 2.0,
  /**
   * Wind observer: the acceleration the drone actually shows, minus what its
   * thrust and drag explain, is wind. Smoothed over this time constant and
   * cancelled as feedforward, so it works while braking as well as holding.
   */
  windTau: 0.3, // s
  windMax: 6, // m/s^2 of wind it will cancel
  /** Below this the drone is on the pad: no horizontal moves, no wind estimate. */
  groundHeight: 0.3, // m
  /** Pushing a horizontal stick on the pad lifts off to this height first. */
  liftOffHeight: 1.5, // m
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
  private lastThrottle = 0;
  private prevVelocity = new Vector3();
  private havePrev = false;
  // Scratch, so the 120 Hz loop allocates no vectors.
  private vSet = new Vector3();
  private accel = new Vector3();
  private thrustAccel = new Vector3();
  private attitude = new Euler(0, 0, 0, 'YXZ');

  /**
   * Start fresh at the current spot: hold this altitude, brake, then latch.
   * Seeding from the current attitude means a mid-bank switch ramps from where
   * the airframe is instead of snapping the setpoint to level.
   */
  reset(position: Vector3, rotation?: Vector3) {
    this.rollCmd = rotation ? rotation.z : 0;
    this.pitchCmd = rotation ? rotation.x : 0;
    this.havePrev = false;
    this.lastThrottle = 0;
    this.holding = false;
    this.windEstimate.set(0, 0, 0);
    this.altTarget = position.y;
    this.climbing = false;
    this.altPID.reset();
  }

  /**
   * @param rotation the airframe's actual attitude (pitch x, yaw y, roll z).
   *   With it the assist estimates the wind; without it, it flies without.
   */
  update(a: Axes, position: Vector3, velocity: Vector3, yaw: number, dt: number, rotation?: Vector3): ControlInputs {
    const sinYaw = Math.sin(yaw);
    const cosYaw = Math.cos(yaw);
    const grounded = position.y < EASY.groundHeight;

    // --- Wind observer ---------------------------------------------------------
    // On the pad, ground friction would read as wind, so it starts from zero
    // once airborne.
    if (grounded || !rotation) {
      this.windEstimate.set(0, 0, 0);
    } else if (this.havePrev && this.lastThrottle > 0) {
      this.attitude.set(rotation.x, rotation.y, rotation.z, 'YXZ');
      this.thrustAccel.set(0, (4 * this.lastThrottle) / PHYSICS.mass, 0).applyEuler(this.attitude);
      const k = Math.min(1, dt / EASY.windTau);
      const wx = (velocity.x - this.prevVelocity.x) / dt - this.thrustAccel.x + PHYSICS.drag * velocity.x;
      const wz = (velocity.z - this.prevVelocity.z) / dt - this.thrustAccel.z + PHYSICS.drag * velocity.z;
      this.windEstimate.x += (wx - this.windEstimate.x) * k;
      this.windEstimate.z += (wz - this.windEstimate.z) * k;
      const wm = Math.hypot(this.windEstimate.x, this.windEstimate.z);
      if (wm > EASY.windMax) this.windEstimate.multiplyScalar(EASY.windMax / wm);
    }
    this.prevVelocity.copy(velocity);
    this.havePrev = true;

    // --- Horizontal: what speed do we want? -----------------------------------
    const sticksCentred = Math.abs(a.forward) < EASY.deadzone && Math.abs(a.right) < EASY.deadzone;
    const speed = Math.hypot(velocity.x, velocity.z);
    if (grounded) {
      // On the pad tilting only drags the drone along the grass. Stay level;
      // a horizontal stick means "take off first", as a real app does.
      this.holding = false;
      this.vSet.set(velocity.x, 0, velocity.z); // no horizontal correction at all
      if (!sticksCentred && Math.abs(a.throttle) < EASY.deadzone) {
        this.altTarget = Math.max(this.altTarget, EASY.liftOffHeight);
      }
    } else if (!sticksCentred) {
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
    // Cancel the estimated wind as feedforward.
    this.accel.set(ex * EASY.velKp - this.windEstimate.x, 0, ez * EASY.velKp - this.windEstimate.z);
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

    this.lastThrottle = throttle;
    return {
      throttle,
      roll: this.rollCmd,
      pitch: this.pitchCmd,
      // E (+1) yaws the same way as in Pro.
      yaw: (0 - a.yaw) * EASY.maxYawRate,
    };
  }
}
