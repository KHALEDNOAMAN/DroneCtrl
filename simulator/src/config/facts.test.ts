import { readFileSync, readdirSync, statSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { describe, expect, it } from 'vitest';
import { FACTS } from './facts';

// Every number the start screen shows is checked against the firmware it describes.
const repo = resolve(__dirname, '../../..');
const read = (p: string) => readFileSync(join(repo, p), 'utf8');
const filesUnder = (dir: string): string[] =>
  readdirSync(join(repo, dir)).flatMap((name) => {
    const rel = join(dir, name);
    return statSync(join(repo, rel)).isDirectory() ? filesUnder(rel) : [rel];
  });

describe('FACTS', () => {
  it('loop rate matches firmware config.h', () => {
    const m = /LOOP_FREQUENCY_HZ = ([\d.]+)f/.exec(read('firmware/include/config.h'));
    expect(FACTS.loopHz).toBe(Number(m![1]));
  });
  it('EKF state count matches attitude_ekf.h', () => {
    const m = /State \((\d+)\)/.exec(read('firmware/include/attitude_ekf.h'));
    expect(FACTS.ekfStates).toBe(Number(m![1]));
  });
  it('host test count matches the test functions in firmware/test', () => {
    const count = filesUnder('firmware/test')
      .filter((f) => /\.(cpp|h)$/.test(f))
      .reduce((n, f) => n + (read(f).match(/void test_[a-z0-9_]+\(/g)?.length ?? 0), 0);
    expect(FACTS.hostTests).toBe(count);
  });
});
