import { describe, expect, it } from 'vitest';

import type { FrameResult } from '../engine/types';
import { telemetryLines } from './annotate';

const solved = {
  width: 1024,
  height: 768,
  solve: {
    attitude: { pointing: { raDeg: 83.8221, decDeg: -5.3911, rollDeg: 12 }, matches: new Array(31).fill(null), rmsArcsec: 2.46 },
    intrinsics: { fovXDeg: 14 },
  },
  rso: { objects: [null] },
} as unknown as FrameResult;

describe('telemetryLines', () => {
  it('writes the pointing, the field and what was found', () => {
    const [first, second] = telemetryLines(solved, 'orion');
    expect(first).toBe('RA 83.8221°  DEC −5.3911°  ROLL 12.000°  FOV 14.00°');
    expect(second).toBe('orion · 1024 × 768 · 31 stars · 2.5″ RMS · 1 object · ASTEROPE');
  });

  it('says so when there is no solution', () => {
    const unsolved = { ...solved, solve: { ...solved.solve, attitude: null }, rso: null } as unknown as FrameResult;
    expect(telemetryLines(unsolved, 'frame')).toEqual(['NO LOCK', 'frame · 1024 × 768 · ASTEROPE']);
  });
});
