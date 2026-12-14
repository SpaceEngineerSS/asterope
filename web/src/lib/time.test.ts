import { describe, expect, it } from 'vitest';

import { julianDateUtc } from './time';

describe('julianDateUtc', () => {
  it('reads a time with or without seconds, a fraction and a Z', () => {
    expect(julianDateUtc('2000-01-01T12:00:00')).toBe(2451545);
    expect(julianDateUtc('2000-01-01 12:00')).toBe(2451545);
    expect(julianDateUtc('2000-01-01T12:00:00Z')).toBe(2451545);
    expect(julianDateUtc(' 2026-03-04T05:06:07.250 ')).toBeCloseTo(2461103.712583912, 8);
  });

  it('refuses what is not a time', () => {
    for (const text of ['', 'yesterday', '2026-03-04', '2026-13-04T05:06:07', '2026-03-04T25:06:07', '2026-03-04T05:61:07']) {
      expect(julianDateUtc(text)).toBeNull();
    }
  });
});
