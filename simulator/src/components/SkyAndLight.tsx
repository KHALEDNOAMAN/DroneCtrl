import React from 'react';
import { Environment, Sky } from '@react-three/drei';
import { Quality } from '../config/quality';

interface Props {
  sun: [number, number, number];
  quality: Quality;
}

// One sky definition, used twice: drawn as the backdrop, and rendered once
// into a small cube map that every PBR material reflects. Nothing is
// downloaded, so the reflections always match the sky the viewer sees.
const sky = (sun: [number, number, number]) => (
  <Sky
    distance={450000}
    sunPosition={sun}
    turbidity={9}
    rayleigh={3.2}
    mieCoefficient={0.012}
    mieDirectionalG={0.86}
  />
);

export const SkyAndLight: React.FC<Props> = ({ sun, quality }) => (
  <>
    {sky(sun)}
    <Environment resolution={64} frames={1}>
      {sky(sun)}
    </Environment>
    {/* Warm haze toward the low sun, so distant hills fade into the sky. */}
    <fog attach="fog" args={['#b98e72', 140, 620]} />
    <hemisphereLight args={['#bcd7ef', '#2a2416', 0.45]} />
    <directionalLight
      position={[sun[0] * 0.5, sun[1] * 1.2, sun[2] * 0.5]}
      intensity={2.6}
      color="#ffd2a1"
      castShadow={quality.shadows}
      shadow-mapSize={[2048, 2048]}
      shadow-camera-left={-90}
      shadow-camera-right={90}
      shadow-camera-top={90}
      shadow-camera-bottom={-90}
      shadow-camera-far={300}
      shadow-bias={-0.0004}
    />
  </>
);
