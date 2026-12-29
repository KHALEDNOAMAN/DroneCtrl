import { describe, expect, it } from 'vitest';
import { keyName } from './keyName';

describe('keyName', () => {
  it('reads the physical key, so an Arabic layout still flies on WASD', () => {
    expect(keyName({ key: 'ص', code: 'KeyW' })).toBe('w');
    expect(keyName({ key: 'ش', code: 'KeyA' })).toBe('a');
    expect(keyName({ key: 'ض', code: 'KeyQ' })).toBe('q');
  });
  it('gives the same name with Shift or Caps Lock on, so a key never sticks on release', () => {
    expect(keyName({ key: 'W', code: 'KeyW' })).toBe('w');
  });
  it('names Space and both Shift keys the way the inputs read them', () => {
    expect(keyName({ key: ' ', code: 'Space' })).toBe(' ');
    expect(keyName({ key: 'Shift', code: 'ShiftLeft' })).toBe('shift');
    expect(keyName({ key: 'Shift', code: 'ShiftRight' })).toBe('shift');
  });
  it('keeps named keys like Escape', () => {
    expect(keyName({ key: 'Escape', code: 'Escape' })).toBe('escape');
  });
  it('maps the help key on any layout', () => {
    expect(keyName({ key: 'ظ', code: 'Slash' })).toBe('/');
  });
});
