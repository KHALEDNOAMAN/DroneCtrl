import React, { useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import { RoundedBox } from '@react-three/drei';
import { Group, Mesh, MeshBasicMaterial } from 'three';
import { PHYSICS } from '../utils/constants';

interface Props {
  /**
   * Motor RPMs, read through a ref so prop speed changes never trigger a React
   * render. At 60 fps this is the difference between a smooth sim and a stuttery one.
   */
  motorSpeedsRef: React.MutableRefObject<[number, number, number, number]>;
}

const ARM_COLOR_FRONT = '#22d3ee';
const ARM_COLOR_REAR = '#f43f5e';

/** Centre-to-motor distance for an X frame with arms at (+-L, +-L). */
const ARM_SPAN = PHYSICS.armLength * Math.SQRT2;

/**
 * Yaw of each boom. A group rotated by theta about Y points its -Z axis at
 * (-sin theta, 0, -cos theta), which is how these angles were picked.
 */
const ARMS = [
  { key: 'fl', yaw: -Math.PI / 4, color: ARM_COLOR_FRONT },
  { key: 'fr', yaw: Math.PI / 4, color: ARM_COLOR_FRONT },
  { key: 'rl', yaw: (-3 * Math.PI) / 4, color: ARM_COLOR_REAR },
  { key: 'rr', yaw: (3 * Math.PI) / 4, color: ARM_COLOR_REAR },
];

/** One motor: a bell, a spinning prop disc and an LED under the boom. */
const MotorPod: React.FC<{
  position: [number, number, number];
  spin: 1 | -1;
  ledColor: string;
  keyColor: string;
  index: number;
  motorSpeedsRef: Props['motorSpeedsRef'];
}> = ({ position, spin, ledColor, keyColor, index, motorSpeedsRef }) => {
  const propRef = useRef<Group>(null);
  const discRef = useRef<Mesh>(null);

  useFrame((_, delta) => {
    const rpm = motorSpeedsRef.current[index] ?? 0;
    const radiansPerSecond = (rpm / 60) * Math.PI * 2;

    if (propRef.current) {
      // Deliberately under-sampled so the blades read as spinning rather than
      // strobing at 60 fps, the same way a camera shutter renders a real prop.
      propRef.current.rotation.y += spin * radiansPerSecond * delta * 0.02;
    }
    if (discRef.current) {
      // The blur disc fades in with RPM, so a spooled-down motor is visible.
      const material = discRef.current.material as MeshBasicMaterial;
      material.opacity = Math.min(0.28, (rpm / 11000) * 0.32);
    }
  });

  return (
    <group position={position}>
      {/* Motor bell: machined aluminium, so it picks up the sky reflection. */}
      <mesh castShadow>
        <cylinderGeometry args={[0.03, 0.034, 0.038, 24]} />
        <meshStandardMaterial color="#c9ced4" metalness={1} roughness={0.22} />
      </mesh>
      {/* Thin ring in the motor's telemetry colour, so the panel's key still reads on the model. */}
      <mesh position={[0, -0.012, 0]} rotation={[Math.PI / 2, 0, 0]}>
        <torusGeometry args={[0.034, 0.004, 8, 32]} />
        <meshStandardMaterial color={keyColor} emissive={keyColor} emissiveIntensity={0.6} />
      </mesh>
      {/* Stator cap */}
      <mesh position={[0, 0.022, 0]}>
        <cylinderGeometry args={[0.012, 0.012, 0.008, 16]} />
        <meshStandardMaterial color="#1f2328" metalness={0.9} roughness={0.3} />
      </mesh>

      {/* Two blades, smoked polycarbonate */}
      <group ref={propRef} position={[0, 0.03, 0]}>
        {[0, Math.PI / 2].map((r) => (
          <mesh key={r} rotation={[0, r, 0.14]}>
            <boxGeometry args={[0.27, 0.003, 0.028]} />
            <meshPhysicalMaterial color="#1b1f24" roughness={0.2} transmission={0.2} thickness={0.01} />
          </mesh>
        ))}
      </group>

      {/* Motion-blur disc: the only blur in the scene, as a camera shutter would show a prop. */}
      <mesh ref={discRef} position={[0, 0.03, 0]} rotation={[-Math.PI / 2, 0, 0]}>
        <circleGeometry args={[0.14, 40]} />
        <meshBasicMaterial color="#d8dee4" transparent opacity={0.12} depthWrite={false} />
      </mesh>

      {/* Navigation LED under the arm. toneMapped off so bloom picks it up. */}
      <mesh position={[0, -0.03, 0]}>
        <sphereGeometry args={[0.014, 12, 12]} />
        <meshStandardMaterial color={ledColor} emissive={ledColor} emissiveIntensity={4} toneMapped={false} />
      </mesh>
    </group>
  );
};

export const DroneModel: React.FC<Props> = ({ motorSpeedsRef }) => {
  const groupRef = useRef<Group>(null);
  const L = PHYSICS.armLength;

  return (
    <group ref={groupRef}>
      {/* Carbon frame plate */}
      <RoundedBox args={[0.14, 0.012, 0.22]} radius={0.005} smoothness={3} castShadow>
        <meshPhysicalMaterial color="#15181c" metalness={0.35} roughness={0.38} clearcoat={0.8} clearcoatRoughness={0.25} />
      </RoundedBox>
      {/* Canopy over the flight controller, rounded and glossy */}
      <RoundedBox args={[0.11, 0.045, 0.16]} radius={0.02} smoothness={4} position={[0, 0.03, -0.01]} castShadow>
        <meshPhysicalMaterial color="#e9edf1" metalness={0.1} roughness={0.25} clearcoat={1} clearcoatRoughness={0.1} />
      </RoundedBox>
      {/* Accent stripe so the nose direction reads from any camera */}
      <mesh position={[0, 0.0535, -0.03]}>
        <boxGeometry args={[0.02, 0.001, 0.1]} />
        <meshStandardMaterial color="#4493f8" emissive="#4493f8" emissiveIntensity={0.8} />
      </mesh>
      {/* Battery pack strapped underneath */}
      <RoundedBox args={[0.07, 0.03, 0.12]} radius={0.008} smoothness={3} position={[0, -0.024, 0.01]} castShadow>
        <meshStandardMaterial color="#2a2f36" roughness={0.6} />
      </RoundedBox>
      {/* Gimbal camera at the nose */}
      <group position={[0, -0.01, -0.115]}>
        <RoundedBox args={[0.034, 0.03, 0.03]} radius={0.006} smoothness={3}>
          <meshStandardMaterial color="#1f2328" metalness={0.7} roughness={0.3} />
        </RoundedBox>
        <mesh position={[0, 0, -0.016]} rotation={[Math.PI / 2, 0, 0]}>
          <cylinderGeometry args={[0.009, 0.009, 0.006, 20]} />
          <meshPhysicalMaterial color="#0a0c10" metalness={1} roughness={0.05} clearcoat={1} />
        </mesh>
      </group>

      {/* Arms, X configuration: carbon tubes. Each is a box along -Z inside a
          group yawed toward its motor; a bare cylinder runs along +Y and would
          stand upright when yawed. */}
      {ARMS.map((arm) => (
        <group key={arm.key} rotation={[0, arm.yaw, 0]}>
          <RoundedBox args={[0.026, 0.016, ARM_SPAN]} radius={0.006} smoothness={2} position={[0, 0, -ARM_SPAN / 2]} castShadow>
            <meshPhysicalMaterial color="#1a1d21" metalness={0.3} roughness={0.35} clearcoat={0.6} />
          </RoundedBox>
        </group>
      ))}

      {/* Landing legs */}
      {[0.06, -0.06].map((x) => (
        <mesh key={x} position={[x, -0.05, 0]}>
          <boxGeometry args={[0.01, 0.045, 0.012]} />
          <meshStandardMaterial color="#1f2328" roughness={0.7} />
        </mesh>
      ))}

      {/* FL, FR, RL, RR, the same order the motor mixer uses. */}
      <MotorPod position={[L, 0.02, -L]} spin={1} ledColor="#3fb950" keyColor="#22d3ee" index={0} motorSpeedsRef={motorSpeedsRef} />
      <MotorPod position={[-L, 0.02, -L]} spin={-1} ledColor="#3fb950" keyColor="#34d399" index={1} motorSpeedsRef={motorSpeedsRef} />
      <MotorPod position={[L, 0.02, L]} spin={-1} ledColor="#f85149" keyColor="#fbbf24" index={2} motorSpeedsRef={motorSpeedsRef} />
      <MotorPod position={[-L, 0.02, L]} spin={1} ledColor="#f85149" keyColor="#f43f5e" index={3} motorSpeedsRef={motorSpeedsRef} />
    </group>
  );
};
