/**
 * Numbers the simulator shows about the flight controller. facts.test.ts reads
 * them back out of the firmware, so a number here cannot drift from the code.
 */
export const FACTS = {
  loopHz: 250,
  ekfStates: 4,
  hostTests: 90,
} as const;
