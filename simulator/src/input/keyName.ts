/**
 * The name the flight inputs use for a key press. It comes from the physical
 * key (e.code), not the character it types (e.key), so WASD flies on an
 * Arabic or any other layout, and a key pressed with Shift is released under
 * the same name instead of sticking.
 */
export function keyName(e: { key: string; code: string }): string {
  const { code } = e;
  if (/^Key[A-Z]$/.test(code)) return code.slice(3).toLowerCase();
  if (/^Digit[0-9]$/.test(code)) return code.slice(5);
  switch (code) {
    case 'Space':
      return ' ';
    case 'ShiftLeft':
    case 'ShiftRight':
      return 'shift';
    case 'Slash':
      return '/';
  }
  return e.key.toLowerCase();
}
