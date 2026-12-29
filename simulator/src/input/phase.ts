export type UiPhase = 'start' | 'flying';

/** On the start screen nothing behind it may move, so flight input is off. */
export function flightInputEnabled(phase: UiPhase): boolean {
  return phase === 'flying';
}
