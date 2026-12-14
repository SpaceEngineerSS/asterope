import { describe, expect, it } from 'vitest';

import { elementSet, julianDate, missionSpec, orbitalPeriod } from './mission';

describe('mission setup', () => {
  it('turns calendar dates into Julian dates', () => {
    expect(julianDate(2000, 1, 1)).toBe(2451545);
    expect(julianDate(2024, 3, 31)).toBe(2460401);
    expect(julianDate(1990, 12, 31)).toBe(2448257);
  });

  it('gives the period of a low orbit', () => {
    expect(orbitalPeriod(400) / 60).toBeCloseTo(92.56, 1);
    expect(orbitalPeriod(35786) / 3600).toBeCloseTo(23.93, 1);
  });

  it('points the boresight by tilt and direction', () => {
    const base = {
      altitudeKm: 550, inclinationDeg: 53, nodeDeg: 0, year: 2026, month: 3, day: 20,
      tiltDeg: 0, azimuthDeg: 90, tumbleDeg: 0, sunExclusionDeg: 35, earthLimbExclusionDeg: 25, moonExclusionDeg: 10, orbits: 1,
      tle: '', heads: [],
    };
    expect(missionSpec(base).boresight[2]).toBeCloseTo(1, 12);
    const normal = missionSpec({ ...base, tiltDeg: 90 }).boresight;
    expect(normal[0]).toBeCloseTo(0, 12);
    expect(normal[1]).toBeCloseTo(1, 12);
    expect(missionSpec({ ...base, tiltDeg: 180 }).boresight[2]).toBeCloseTo(-1, 12);
    expect(missionSpec(base).spinDeg).toEqual([0, 0, 0]);
    expect(Math.hypot(...missionSpec({ ...base, tumbleDeg: 0.5 }).spinDeg)).toBeCloseTo(0.5, 12);

    const two = missionSpec({ ...base, heads: [{ tiltDeg: 90, azimuthDeg: 0 }] });
    expect(two.heads).toHaveLength(1);
    expect(two.heads[0]?.[0]).toBeCloseTo(1, 12);
    expect(missionSpec(base).tle).toBeNull();
  });

  it('finds an element set in pasted text', () => {
    const text = [
      'ISS (ZARYA)',
      '1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927',
      '2 25544  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563537',
    ].join('\r\n');
    const found = elementSet(text);
    expect(found?.lines[0].startsWith('1 25544U')).toBe(true);
    expect((found?.periodSeconds ?? 0) / 60).toBeCloseTo(91.6, 1);
    expect(elementSet('')).toBeNull();
    expect(elementSet('1 25544U 98067A')).toBeNull();
    const base = {
      altitudeKm: 550, inclinationDeg: 53, nodeDeg: 0, year: 2008, month: 9, day: 20,
      tiltDeg: 0, azimuthDeg: 90, tumbleDeg: 0, sunExclusionDeg: 35, earthLimbExclusionDeg: 25, moonExclusionDeg: 10, orbits: 1,
      tle: text, heads: [],
    };
    const spec = missionSpec(base);
    expect(spec.tle?.[1].startsWith('2 25544')).toBe(true);
    expect(spec.stepSeconds * 720).toBeCloseTo(found?.periodSeconds ?? 0, 6);
  });
});
