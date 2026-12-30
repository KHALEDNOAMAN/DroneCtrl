import React, { useState, useEffect, useRef, useCallback } from 'react';
import { Canvas, useFrame } from '@react-three/fiber';
import { Group, Vector3 } from 'three';
import { DroneModel } from './components/DroneModel';
import { SUN_POSITION, WorldEnvironment } from './components/Environment';
import { Effects } from './components/Effects';
import { CameraController } from './components/CameraController';
import { TelemetryPanel } from './components/TelemetryPanel';
import { PIDTuningPanel } from './components/PIDTuningPanel';
import { ScoreDisplay } from './components/ScoreDisplay';
import { ControlsHelp } from './components/ControlsHelp';
import { FlightModeBadge } from './components/FlightModeBadge';
import { AttitudeIndicator } from './components/AttitudeIndicator';
import { HilPanel } from './components/HilPanel';
import { TouchSticks } from './components/TouchSticks';
import { Drawer } from './components/Drawer';
import { HudCompact } from './components/HudCompact';
import { HilChip } from './components/HilChip';
import { StartScreen } from './components/StartScreen';
import { flightInputEnabled } from './input/phase';
import { keyName } from './input/keyName';
import { currentQuality } from './config/quality';
import { HilController } from './hil/HilController';
import { DroneSimulator } from './engine/DronePhysics';
import { Sticks, ZERO_STICKS } from './input/manualInputs';
import { KeyRamp, pilotAxes, proInputs } from './input/pilotAxes';
import { Autopilot } from './engine/Autopilot';
import { WindSystem } from './engine/WindSystem';
import { EasyAssist } from './engine/EasyAssist';
import { LapTracker } from './game/laps';
import {
  AutopilotStatus,
  ControlInputs,
  DroneState,
  FlightMode,
  GameState,
  PIDGains,
  TelemetryData,
} from './types';
import {
  DEFAULT_ROLL_PID,
  DEFAULT_PITCH_PID,
  DEFAULT_YAW_PID,
  CHECKPOINTS,
  GATE_RADIUS,
  HOVER_THRUST_PER_MOTOR,
} from './utils/constants';

const engine = new DroneSimulator(DEFAULT_ROLL_PID, DEFAULT_PITCH_PID, DEFAULT_YAW_PID);
const autopilot = new Autopilot(CHECKPOINTS);
const wind = new WindSystem();
const easy = new EasyAssist();
const keyRamp = new KeyRamp();
/** Laps and their times, on the simulated clock below. */
const laps = new LapTracker(CHECKPOINTS.length);
/** Simulated seconds of flight: advances only when the physics steps. */
let simTime = 0;

/** Fresh manual control: ramps at centre, Easy holding where the drone is now. */
function startManual() {
  keyRamp.reset();
  easy.reset(engine.position, engine.rotation);
}

const keys: Record<string, boolean> = {};
/** On-screen stick positions, written by the touch sticks, read every physics step. */
const sticks: Sticks = { ...ZERO_STICKS };

/** Hardware in the loop. While a board is connected it flies, not the engine. */
const hil = new HilController(keys);

/** Keys that mean "the pilot is flying", so the autopilot should stand down. */
/** Props turning on the start screen, slow enough to read as idle. */
const START_IDLE_RPM = 2600;

const FLIGHT_KEYS = new Set([' ', 'shift', 'w', 'a', 's', 'd', 'q', 'e']);

const CAMERA_CYCLE: GameState['cameraMode'][] = ['chase', 'cinematic', 'fpv', 'top-down'];

/**
 * The control loops are tuned for this rate and go unstable if they are handed
 * a long frame, so physics runs on a fixed step and the renderer takes as many
 * substeps as the elapsed frame time pays for. Without this the drone flies
 * fine at 120 fps and falls out of the sky on a slow machine.
 */
const FIXED_DT = 1 / 120;
/** Never run more than this much simulated time in one frame, so a backgrounded
 *  tab does not come back and try to catch up on minutes of physics at once. */
const MAX_FRAME_TIME = 0.25;

interface SceneProps {
  gameStateRef: React.MutableRefObject<GameState>;
  cameraMode: GameState['cameraMode'];
  currentGate: number;
  onTelemetry: (t: TelemetryData, a: AutopilotStatus) => void;
  onGate: (index: number, lap: number) => void;
  onCrash: () => void;
}

/**
 * Memoised so the 14 Hz telemetry updates that re-render the HUD do not also
 * re-render the 3D tree. Its props are a stable ref plus stable callbacks, so
 * it only re-renders when the camera or the active gate actually changes.
 */
const Scene = React.memo<SceneProps>(({
  gameStateRef,
  cameraMode,
  currentGate,
  onTelemetry,
  onGate,
  onCrash,
}) => {
  const droneRef = useRef<Group>(null);
  const motorSpeedsRef = useRef<[number, number, number, number]>([0, 0, 0, 0]);
  const posRef = useRef(new Vector3(0, 0.1, 0));
  const rotRef = useRef(new Vector3(0, 0, 0));
  const trailRef = useRef<Vector3[]>([]);

  // HUD only needs to be readable, not frame-accurate. Pushing 60 React
  // renders a second through the whole tree is what made the old build stutter.
  const hudTimer = useRef(0);
  const trailTimer = useRef(0);
  const gateIndexRef = useRef(0);

  const accumulator = useRef(0);

  useFrame((state, delta) => {
    const gs = gameStateRef.current;

    // A board is flying. Its plant is stepped by the HIL session in lockstep
    // with the board; all this does is draw it.
    if (hil.active && hil.session) {
      const plant = hil.session.plant;
      const { position, rotation } = plant.sceneTransform();
      posRef.current.set(...position);
      rotRef.current.set(...rotation);
      const rpm = plant.thrust.map((t) => Math.sqrt(Math.max(t, 0) / plant.cfg.maxThrust) * 11000) as
        [number, number, number, number];
      motorSpeedsRef.current = rpm;
      if (droneRef.current) {
        droneRef.current.position.copy(posRef.current);
        droneRef.current.rotation.set(rotation[0], rotation[1], rotation[2], 'YXZ');
      }
      hudTimer.current += delta;
      if (hudTimer.current > 0.07) {
        hudTimer.current = 0;
        onTelemetry({
          altitude: plant.z,
          verticalSpeed: plant.vz,
          speed: Math.hypot(plant.vx, plant.vy, plant.vz),
          heading: (-plant.yaw * 180) / Math.PI,
          battery: 100,
          roll: rotation[2],
          pitch: rotation[0],
          motorRPMs: rpm,
          pidOutputs: { roll: 0, pitch: 0, yaw: 0 },
        }, autopilot.status);
      }
      return;
    }

    // Start screen: the drone sits on the pad exactly where the physics starts
    // it, props idling, and the camera orbits it. No hover, so nothing jumps
    // when the visitor picks a way in.
    if (gs.uiPhase === 'start') {
      posRef.current.copy(engine.position);
      rotRef.current.set(0, 0, 0);
      motorSpeedsRef.current = [START_IDLE_RPM, START_IDLE_RPM, START_IDLE_RPM, START_IDLE_RPM];
      if (droneRef.current) {
        droneRef.current.position.copy(posRef.current);
        droneRef.current.rotation.set(rotRef.current.x, rotRef.current.y, rotRef.current.z, 'YXZ');
      }
      accumulator.current = 0;
      return;
    }

    accumulator.current = Math.min(accumulator.current + delta, MAX_FRAME_TIME);

    let droneState: DroneState | null = null;
    let telemetry: TelemetryData | null = null;

    while (accumulator.current >= FIXED_DT) {
      accumulator.current -= FIXED_DT;
      const stepped = step(gs, state.clock.elapsedTime);
      simTime += FIXED_DT;
      droneState = stepped.droneState;
      telemetry = stepped.telemetry;
    }

    if (!droneState || !telemetry) return;

    // Drive the 3D transform straight off the physics, no React round trip.
    posRef.current.copy(droneState.position);
    rotRef.current.copy(droneState.rotation);
    motorSpeedsRef.current = droneState.motorSpeeds;

    if (droneRef.current) {
      droneRef.current.position.copy(droneState.position);
      droneRef.current.rotation.set(
        droneState.rotation.x,
        droneState.rotation.y,
        droneState.rotation.z,
        'YXZ',
      );
    }

    // The lap clock starts the first time the drone leaves the pad.
    if (!laps.running && droneState.position.y > 0.5) laps.start(simTime);

    // Gate capture. In AUTO the autopilot owns sequencing, so mirror its index
    // rather than running a second, slightly different test against the rings.
    // Either way the lap tracker sees every move, so laps count in both modes.
    if (gs.flightMode === 'AUTO') {
      const idx = autopilot.waypointIndex;
      if (idx !== gateIndexRef.current) {
        const prev = gateIndexRef.current;
        gateIndexRef.current = idx;
        laps.gate(prev, idx, simTime);
        onGate(idx, laps.snapshot(simTime).lap - 1);
      }
    } else {
      const idx = gateIndexRef.current;
      if (droneState.position.distanceTo(CHECKPOINTS[idx]) < GATE_RADIUS) {
        const next = (idx + 1) % CHECKPOINTS.length;
        gateIndexRef.current = next;
        laps.gate(idx, next, simTime);
        onGate(next, laps.snapshot(simTime).lap - 1);
      }
    }

    // Crash: hitting the ground with real vertical speed.
    if (droneState.position.y <= 0.15 && droneState.velocity.length() > 6) {
      onCrash();
      engine.position.y = 0.3;
      engine.velocity.multiplyScalar(0.2);
    }

    // Motion trail, sampled on a timer so its length is frame-rate independent.
    trailTimer.current += delta;
    if (trailTimer.current > 0.045) {
      trailTimer.current = 0;
      trailRef.current.push(droneState.position.clone());
      if (trailRef.current.length > 90) trailRef.current.shift();
    }

    hudTimer.current += delta;
    if (hudTimer.current > 0.07) {
      hudTimer.current = 0;
      onTelemetry(telemetry, autopilot.status);
    }
  });

  /** One fixed-size physics step: guidance or sticks, then the airframe. */
  function step(gs: GameState, elapsed: number) {
    let inputs: ControlInputs;

    if (gs.flightMode === 'AUTO') {
      inputs = autopilot.update(engine.position, engine.velocity, engine.rotation.y, FIXED_DT);
    } else {
      // Manual: keys ease in, sticks get expo, then the pilot's chosen feel.
      // Easy turns them into velocity and position hold; Pro sends them
      // straight to the attitude loop as bank angles, as the board does.
      const axes = pilotAxes(keyRamp.update(keys, FIXED_DT), sticks);
      inputs = gs.assist === 'easy'
        ? easy.update(axes, engine.position, engine.velocity, engine.rotation.y, FIXED_DT, engine.rotation)
        : proInputs(axes);
    }

    const windForce = wind.getWindForce(elapsed);
    return engine.update(FIXED_DT, inputs, windForce, gs.flightMode);
  }

  return (
    <>
      <WorldEnvironment currentGate={currentGate} trailRef={trailRef} quality={QUALITY} />
      <group ref={droneRef}>
        <DroneModel motorSpeedsRef={motorSpeedsRef} />
      </group>
      <CameraController posRef={posRef} rotRef={rotRef} mode={cameraMode} />
    </>
  );
});
Scene.displayName = 'Scene';

/** Picked once at load: how much this device should draw. */
const QUALITY = currentQuality();

/** Phones and tablets: show the on-screen sticks. */
const coarsePointer = typeof window !== 'undefined' && window.matchMedia?.('(pointer: coarse)').matches === true;

export default function App() {
  const [telemetry, setTelemetry] = useState<TelemetryData | null>(null);
  const [apStatus, setApStatus] = useState<AutopilotStatus>(autopilot.status);

  const [gameState, setGameState] = useState<GameState>({
    score: 0,
    checkpointsHit: 0,
    lap: 0,
    crashCount: 0,
    windEnabled: false,
    uiPhase: 'start',
    drawerOpen: false,
    drawerSection: 'telemetry',
    flightMode: 'AUTO',
    assist: 'easy',
    cameraMode: 'chase',
  });

  // useFrame closes over whatever render it was created in, so the loop reads
  // game state through a ref instead of a stale captured value.
  const gameStateRef = useRef(gameState);
  gameStateRef.current = gameState;

  const [rollPID, setRollPID] = useState<PIDGains>(DEFAULT_ROLL_PID);
  const [pitchPID, setPitchPID] = useState<PIDGains>(DEFAULT_PITCH_PID);
  const [yawPID, setYawPID] = useState<PIDGains>(DEFAULT_YAW_PID);

  const handleTelemetry = useCallback((t: TelemetryData, a: AutopilotStatus) => {
    setTelemetry(t);
    setApStatus(a);
  }, []);

  const handleGate = useCallback((index: number, lap: number) => {
    setGameState(prev => ({
      ...prev,
      checkpointsHit: index,
      lap,
      score: prev.score + 100,
    }));
  }, []);

  const handleCrash = useCallback(() => {
    setGameState(prev => ({ ...prev, crashCount: prev.crashCount + 1 }));
  }, []);

  /** Open the drawer on a section; the same key again closes it. */
  const openDrawer = useCallback((section: GameState['drawerSection']) => {
    setGameState(prev =>
      prev.drawerOpen && prev.drawerSection === section
        ? { ...prev, drawerOpen: false }
        : { ...prev, drawerOpen: true, drawerSection: section },
    );
  }, []);

  const setFlightMode = useCallback((mode: FlightMode) => {
    setGameState(prev => {
      if (prev.flightMode === mode) return prev;
      if (mode === 'AUTO') {
        autopilot.resume(engine.position);
      } else {
        autopilot.disengage();
        startManual();
      }
      return { ...prev, flightMode: mode };
    });
  }, []);

  /** Easy <-> Pro. Mid-flight the new mode picks up from where the drone is. */
  const toggleAssist = useCallback(() => {
    startManual();
    setGameState(prev => ({ ...prev, assist: prev.assist === 'easy' ? 'pro' : 'easy' }));
  }, []);

  useEffect(() => {
    const handleKeyDown = (e: KeyboardEvent) => {
      const key = keyName(e);
      // Nothing behind the start screen may move: no sticks, no mode changes.
      if (!flightInputEnabled(gameStateRef.current.uiPhase)) return;
      keys[key] = true;

      // Touching the sticks hands control back to the pilot, the way a real
      // ground station drops out of mission mode on manual input.
      if (FLIGHT_KEYS.has(key)) {
        e.preventDefault();
        setFlightMode('MANUAL');
      }

      if (key === 'l' && hil.active) hil.toggleLink();

      if (key === 'c') {
        setGameState(prev => {
          const i = CAMERA_CYCLE.indexOf(prev.cameraMode);
          return { ...prev, cameraMode: CAMERA_CYCLE[(i + 1) % CAMERA_CYCLE.length] };
        });
      }
      if (key === 'm') {
        setGameState(prev => {
          const next: FlightMode = prev.flightMode === 'AUTO' ? 'MANUAL' : 'AUTO';
          if (next === 'AUTO') autopilot.resume(engine.position);
          else {
            autopilot.disengage();
            startManual();
          }
          return { ...prev, flightMode: next };
        });
      }
      if (key === 'g') toggleAssist();
      if (key === 'r') {
        setGameState(prev => {
          const w = !prev.windEnabled;
          wind.setIntensity(w ? 1 : 0);
          return { ...prev, windEnabled: w };
        });
      }
      if (key === 'p') openDrawer('pid');
      if (key === 'h' || key === '?' || key === '/') openDrawer('help');
      if (key === 't') openDrawer('telemetry');
      if (key === 'escape') setGameState(prev => ({ ...prev, drawerOpen: false }));
    };

    const handleKeyUp = (e: KeyboardEvent) => {
      keys[keyName(e)] = false;
    };

    // Alt-tab away with a key down and its keyup never arrives: release all.
    const releaseAll = () => {
      for (const k of Object.keys(keys)) keys[k] = false;
    };

    window.addEventListener('keydown', handleKeyDown);
    window.addEventListener('keyup', handleKeyUp);
    window.addEventListener('blur', releaseAll);
    return () => {
      window.removeEventListener('keydown', handleKeyDown);
      window.removeEventListener('keyup', handleKeyUp);
      window.removeEventListener('blur', releaseAll);
    };
  }, [setFlightMode, toggleAssist]);

  const handlePIDChange = (axis: 'roll' | 'pitch' | 'yaw', gains: PIDGains) => {
    if (axis === 'roll') { setRollPID(gains); engine.rollPID.setGains(gains.kp, gains.ki, gains.kd); }
    if (axis === 'pitch') { setPitchPID(gains); engine.pitchPID.setGains(gains.kp, gains.ki, gains.kd); }
    if (axis === 'yaw') { setYawPID(gains); engine.yawPID.setGains(gains.kp, gains.ki, gains.kd); }
  };

  const resetPID = () => {
    setRollPID(DEFAULT_ROLL_PID); engine.rollPID.setGains(DEFAULT_ROLL_PID.kp, DEFAULT_ROLL_PID.ki, DEFAULT_ROLL_PID.kd);
    setPitchPID(DEFAULT_PITCH_PID); engine.pitchPID.setGains(DEFAULT_PITCH_PID.kp, DEFAULT_PITCH_PID.ki, DEFAULT_PITCH_PID.kd);
    setYawPID(DEFAULT_YAW_PID); engine.yawPID.setGains(DEFAULT_YAW_PID.kp, DEFAULT_YAW_PID.ki, DEFAULT_YAW_PID.kd);
  };

  return (
    <>
      <Canvas
        camera={{ fov: 62, near: 0.1, far: 1000 }}
        gl={{ antialias: true, powerPreference: 'high-performance' }}
        onCreated={({ gl }) => { gl.toneMappingExposure = 0.95; }}
        dpr={QUALITY.dpr}
        shadows={QUALITY.shadows}
      >
        <Effects quality={QUALITY} sun={SUN_POSITION} />
        <Scene
          gameStateRef={gameStateRef}
          cameraMode={gameState.uiPhase === 'start' ? 'cinematic' : gameState.cameraMode}
          currentGate={gameState.checkpointsHit}
          onTelemetry={handleTelemetry}
          onGate={handleGate}
          onCrash={handleCrash}
        />
      </Canvas>

      {gameState.uiPhase === 'start' ? (
        <StartScreen
          onFly={() => {
            autopilot.disengage();
            startManual();
            laps.reset();
            setGameState(p => ({ ...p, uiPhase: 'flying', flightMode: 'MANUAL' }));
          }}
          onWatch={() => {
            autopilot.reset();
            laps.reset();
            setGameState(p => ({ ...p, uiPhase: 'flying', flightMode: 'AUTO' }));
          }}
        />
      ) : (
      <div className="hud-overlay">
        <div className="hud-scanline" />

        <FlightModeBadge
          mode={gameState.flightMode}
          assist={gameState.assist}
          onToggleAssist={toggleAssist}
          status={apStatus}
          windEnabled={gameState.windEnabled}
          cameraMode={gameState.cameraMode}
          onToggleMode={() => setFlightMode(gameState.flightMode === 'AUTO' ? 'MANUAL' : 'AUTO')}
          onTogglePID={() => openDrawer('pid')}
          showPID={gameState.drawerOpen && gameState.drawerSection === 'pid'}
          compact
        />

        <ScoreDisplay
          gameState={gameState}
          status={apStatus}
          totalGates={CHECKPOINTS.length}
          laps={laps.snapshot(simTime)}
          now={simTime}
        />

        <HudCompact
          telemetry={telemetry}
          drawerOpen={gameState.drawerOpen}
          onDetails={() => openDrawer(gameState.drawerSection)}
        />

        {telemetry && <AttitudeIndicator telemetry={telemetry} />}

        <HilChip hil={hil} />

        <Drawer
          open={gameState.drawerOpen}
          section={gameState.drawerSection}
          onSection={(drawerSection) => setGameState(p => ({ ...p, drawerSection }))}
          onClose={() => setGameState(p => ({ ...p, drawerOpen: false }))}
          sections={{
            telemetry: telemetry ? (
              <TelemetryPanel telemetry={telemetry} status={apStatus} mode={gameState.flightMode} />
            ) : null,
            pid: (
              <PIDTuningPanel
                rollPID={rollPID} pitchPID={pitchPID} yawPID={yawPID}
                onChange={handlePIDChange} onReset={resetPID}
                telemetry={telemetry}
              />
            ),
            hil: <HilPanel hil={hil} />,
            help: <ControlsHelp mode={gameState.flightMode} />,
          }}
        />

        <TouchSticks sticks={sticks} visible={coarsePointer && !gameState.drawerOpen} onTakeover={() => setFlightMode('MANUAL')} />
      </div>
      )}
    </>
  );
}
