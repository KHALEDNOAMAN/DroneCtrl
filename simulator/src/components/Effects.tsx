import React, { useMemo, useState } from 'react';
import { Bloom, EffectComposer, GodRays, ToneMapping } from '@react-three/postprocessing';
import { ToneMappingMode } from 'postprocessing';
import { Mesh, Vector3 } from 'three';
import { Quality } from '../config/quality';

interface Props {
  quality: Quality;
  /** Same sun the sky is drawn with, so the shafts come from where the sun is. */
  sun: [number, number, number];
}

/**
 * Full-screen passes, only on devices that can afford them. On a phone nothing
 * here mounts, so there is no composer and no extra render target at all.
 */
export const Effects: React.FC<Props> = ({ quality, sun }) => {
  const [sunMesh, setSunMesh] = useState<Mesh | null>(null);
  // Inside the camera's far plane, in the sky's sun direction.
  const sunAt = useMemo(() => new Vector3(...sun).normalize().multiplyScalar(800), [sun]);

  if (!quality.bloom && !quality.sunShafts) return null;

  return (
    <>
      {quality.sunShafts && (
        <mesh ref={setSunMesh} position={sunAt}>
          <sphereGeometry args={[22, 24, 24]} />
          <meshBasicMaterial color="#ffd9a8" transparent opacity={0.9} fog={false} />
        </mesh>
      )}
      <EffectComposer multisampling={0}>
        <>
          {quality.bloom && (
            // Threshold above 1, so only HDR emissives (LEDs, the live gate)
            // glow and the sky does not wash out.
            <Bloom mipmapBlur intensity={0.6} luminanceThreshold={1.1} luminanceSmoothing={0.15} />
          )}
          {quality.sunShafts && sunMesh && (
            <GodRays sun={sunMesh} samples={40} density={0.8} decay={0.9} weight={0.12} exposure={0.25} clampMax={1} blur />
          )}
          {/* The composer renders in linear HDR, so ACES has to be applied here,
              last, or the frame comes out washed to white. */}
          <ToneMapping mode={ToneMappingMode.ACES_FILMIC} />
        </>
      </EffectComposer>
    </>
  );
};
