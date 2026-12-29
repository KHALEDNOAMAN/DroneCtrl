import React, { useLayoutEffect, useRef, useMemo } from 'react';
import { forestLayout, grassLayout } from '../scene/layout';
import { useFrame } from '@react-three/fiber';
import { SkyAndLight } from './SkyAndLight';
import { Quality } from '../config/quality';
import {
  AdditiveBlending,
  BufferAttribute,
  BufferGeometry,
  Color,
  InstancedMesh,
  Matrix4,
  Quaternion,
  Line as ThreeLine,
  LineBasicMaterial,
  Mesh,
  Vector3,
} from 'three';
import { CHECKPOINTS, GATE_RADIUS } from '../utils/constants';

const TRAIL_POINTS = 90;

/** Shared by the sky gradient and the key light, so the shading agrees with
 *  where the sun is actually drawn. */
export const SUN_POSITION: [number, number, number] = [-150, 16, -240];

/**
 * Face each gate along the track. A torus's hole points down +Z, so aligning
 * +Z with the direction from the previous gate to the next one leaves the drone
 * flying through the hoop rather than sliding past its edge.
 */
const GATE_HEADINGS: number[] = CHECKPOINTS.map((_, i) => {
  const n = CHECKPOINTS.length;
  const previous = CHECKPOINTS[(i - 1 + n) % n];
  const next = CHECKPOINTS[(i + 1) % n];
  return Math.atan2(next.x - previous.x, next.z - previous.z);
});

/**
 * Ribbon of recent positions behind the drone. Written straight into a
 * preallocated buffer from the render loop, so it costs no React renders.
 */
const FlightTrail: React.FC<{ trailRef: React.MutableRefObject<Vector3[]> }> = ({ trailRef }) => {
  const line = useMemo(() => {
    const geometry = new BufferGeometry();
    geometry.setAttribute('position', new BufferAttribute(new Float32Array(TRAIL_POINTS * 3), 3));
    geometry.setDrawRange(0, 0);
    const material = new LineBasicMaterial({
      color: new Color('#67e8f9'),
      transparent: true,
      opacity: 0.9,
      blending: AdditiveBlending,
      depthWrite: false,
    });
    const l = new ThreeLine(geometry, material);
    l.frustumCulled = false;
    return l;
  }, []);

  useFrame(() => {
    const points = trailRef.current;
    if (points.length < 2) return;

    const attribute = line.geometry.getAttribute('position') as BufferAttribute;
    const array = attribute.array as Float32Array;
    const count = Math.min(points.length, TRAIL_POINTS);
    const offset = points.length - count;

    for (let i = 0; i < count; i++) {
      const p = points[offset + i];
      array[i * 3] = p.x;
      array[i * 3 + 1] = p.y;
      array[i * 3 + 2] = p.z;
    }

    attribute.needsUpdate = true;
    line.geometry.setDrawRange(0, count);
  });

  return <primitive object={line} />;
};

interface GateProps {
  position: Vector3;
  /** Heading the gate faces, so the drone flies through the hole not past it. */
  yaw: number;
  state: 'passed' | 'current' | 'upcoming';
}

const Gate: React.FC<GateProps> = ({ position, yaw, state }) => {
  const ringRef = useRef<Mesh>(null);
  const glowRef = useRef<Mesh>(null);

  const palette = {
    // Emissive stays modest on purpose: push it past ~2 and the material
    // saturates to white and the colour coding stops reading.
    passed: { color: '#10b981', emissive: 0.9 },
    current: { color: '#22d3ee', emissive: 2.4 },
    upcoming: { color: '#a855f7', emissive: 0.8 },
  }[state];

  useFrame((frame) => {
    const t = frame.clock.elapsedTime;
    if (state === 'current') {
      const pulse = 1 + Math.sin(t * 4) * 0.045;
      if (ringRef.current) ringRef.current.scale.setScalar(pulse);
      if (glowRef.current) {
        glowRef.current.scale.setScalar(pulse * 1.06);
        (glowRef.current.material as any).opacity = 0.16 + Math.sin(t * 4) * 0.07;
      }
    }
  });

  return (
    <group position={position} rotation={[0, yaw, 0]}>
      {/* The gate itself, standing upright so the drone flies through it. */}
      <mesh ref={ringRef}>
        <torusGeometry args={[GATE_RADIUS, 0.22, 20, 64]} />
        <meshStandardMaterial
          color={palette.color}
          emissive={palette.color}
          emissiveIntensity={palette.emissive}
          roughness={0.25}
          metalness={0.4}
          // The live gate goes past 1.0 so bloom picks it up; the rest stay below the threshold.
          toneMapped={state !== 'current'}
        />
      </mesh>

      {/* Soft disc so the gate reads as lit rather than as a wire hoop. */}
      <mesh ref={glowRef}>
        <circleGeometry args={[GATE_RADIUS, 48]} />
        <meshBasicMaterial
          color={palette.color}
          transparent
          opacity={state === 'current' ? 0.18 : 0.05}
          depthWrite={false}
        />
      </mesh>

      {/* Posts, so a gate reads as a structure rather than a floating hoop. */}
      {state !== 'passed' && (
        <>
          <mesh position={[GATE_RADIUS * 0.94, -GATE_RADIUS * 0.5, 0]}>
            <cylinderGeometry args={[0.13, 0.2, GATE_RADIUS, 6]} />
            <meshStandardMaterial color="#1e293b" roughness={0.8} />
          </mesh>
          <mesh position={[-GATE_RADIUS * 0.94, -GATE_RADIUS * 0.5, 0]}>
            <cylinderGeometry args={[0.13, 0.2, GATE_RADIUS, 6]} />
            <meshStandardMaterial color="#1e293b" roughness={0.8} />
          </mesh>
        </>
      )}
    </group>
  );
};

/**
 * The forest as three instanced meshes (trunks, lower and upper crowns): a
 * thousand trees cost three draw calls. Layout comes from forestLayout, which
 * keeps the corridor around every gate clear.
 */
const Forest: React.FC<{ count: number; shadows: boolean }> = React.memo(({ count, shadows }) => {
  const trunks = useRef<InstancedMesh>(null);
  const lower = useRef<InstancedMesh>(null);
  const upper = useRef<InstancedMesh>(null);
  const spots = useMemo(() => forestLayout(count, CHECKPOINTS, GATE_RADIUS), [count]);

  useLayoutEffect(() => {
    const m = new Matrix4();
    const q = new Quaternion();
    const up = new Vector3(0, 1, 0);
    const dark = new Color('#24401f');
    const light = new Color('#4f7233');
    const c = new Color();
    spots.forEach((t, i) => {
      q.setFromAxisAngle(up, t.turn);
      const place = (mesh: InstancedMesh | null, y: number) => {
        if (!mesh) return;
        m.compose(new Vector3(t.x, y * t.scale, t.z), q, new Vector3(t.scale, t.scale, t.scale));
        mesh.setMatrixAt(i, m);
      };
      place(trunks.current, 1.8);
      place(lower.current, 6.2);
      place(upper.current, 9.4);
      c.copy(dark).lerp(light, t.shade);
      lower.current?.setColorAt(i, c);
      upper.current?.setColorAt(i, c.clone().offsetHSL(0, 0, 0.03));
    });
    [trunks, lower, upper].forEach((r) => {
      if (!r.current) return;
      r.current.instanceMatrix.needsUpdate = true;
      if (r.current.instanceColor) r.current.instanceColor.needsUpdate = true;
    });
  }, [spots]);

  return (
    <>
      <instancedMesh ref={trunks} args={[undefined, undefined, spots.length]} castShadow={shadows}>
        <cylinderGeometry args={[0.35, 0.5, 3.6, 6]} />
        <meshStandardMaterial color="#3b2618" roughness={1} />
      </instancedMesh>
      <instancedMesh ref={lower} args={[undefined, undefined, spots.length]} castShadow={shadows}>
        <coneGeometry args={[2.6, 7.5, 8]} />
        <meshStandardMaterial roughness={0.92} />
      </instancedMesh>
      <instancedMesh ref={upper} args={[undefined, undefined, spots.length]} castShadow={shadows}>
        <coneGeometry args={[1.7, 4.5, 8]} />
        <meshStandardMaterial roughness={0.92} />
      </instancedMesh>
    </>
  );
});
Forest.displayName = 'Forest';

/** Grass tufts near the course, one instanced mesh. Off on low-tier devices. */
const Grass: React.FC<{ count: number }> = React.memo(({ count }) => {
  const ref = useRef<InstancedMesh>(null);
  const spots = useMemo(() => grassLayout(count), [count]);
  useLayoutEffect(() => {
    const mesh = ref.current;
    if (!mesh) return;
    const m = new Matrix4();
    const q = new Quaternion();
    const up = new Vector3(0, 1, 0);
    const c = new Color();
    spots.forEach((g, i) => {
      q.setFromAxisAngle(up, g.turn);
      m.compose(new Vector3(g.x, 0.25 * g.scale, g.z), q, new Vector3(g.scale, g.scale, g.scale));
      mesh.setMatrixAt(i, m);
      mesh.setColorAt(i, c.set('#4a6a2c').offsetHSL(0, 0, ((i * 13) % 10) / 100 - 0.05));
    });
    mesh.instanceMatrix.needsUpdate = true;
    if (mesh.instanceColor) mesh.instanceColor.needsUpdate = true;
  }, [spots]);
  if (count === 0) return null;
  return (
    <instancedMesh ref={ref} args={[undefined, undefined, spots.length]}>
      <coneGeometry args={[0.12, 0.5, 3]} />
      <meshStandardMaterial roughness={1} />
    </instancedMesh>
  );
});
Grass.displayName = 'Grass';

/** Low hills on the horizon so the world does not end in a flat line. */
const Horizon: React.FC = React.memo(() => {
  const hills = useMemo(() => {
    const result: { x: number; z: number; r: number; h: number }[] = [];
    for (let i = 0; i < 14; i++) {
      const angle = (i / 14) * Math.PI * 2 + 0.4;
      const radius = 260 + ((i * 53) % 90);
      result.push({
        x: Math.cos(angle) * radius,
        z: Math.sin(angle) * radius,
        r: 55 + ((i * 29) % 45),
        h: 45 + ((i * 41) % 60),
      });
    }
    return result;
  }, []);

  return (
    <>
      {hills.map((hill, i) => (
        <mesh key={`hill-${i}`} position={[hill.x, -2, hill.z]}>
          <coneGeometry args={[hill.r, hill.h, 6]} />
          <meshStandardMaterial color="#0f2a2e" roughness={1} flatShading />
        </mesh>
      ))}
    </>
  );
});
Horizon.displayName = 'Horizon';

interface Props {
  currentGate: number;
  trailRef: React.MutableRefObject<Vector3[]>;
  quality: Quality;
}

export const WorldEnvironment: React.FC<Props> = ({ currentGate, trailRef, quality }) => {
  return (
    <>
      <SkyAndLight sun={SUN_POSITION} quality={quality} />

      {/* Ground */}
      <mesh rotation={[-Math.PI / 2, 0, 0]} position={[0, -0.02, 0]} receiveShadow>
        <planeGeometry args={[1400, 1400]} />
        <meshStandardMaterial color="#3d5a2a" roughness={0.97} />
      </mesh>

      <Horizon />
      <Forest count={quality.treeCount} shadows={quality.shadows} />
      <Grass count={quality.grassCount} />

      {CHECKPOINTS.map((pos, i) => (
        <Gate
          key={i}
          position={pos}
          yaw={GATE_HEADINGS[i]}
          state={i === currentGate ? 'current' : i < currentGate ? 'passed' : 'upcoming'}
        />
      ))}

      <FlightTrail trailRef={trailRef} />
    </>
  );
};
