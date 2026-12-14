import type { MissionSpec } from '../engine/types';

/** How the camera is carried, as the bench asks for it. */
export interface MissionSetup {
  altitudeKm: number;
  inclinationDeg: number;
  nodeDeg: number;
  year: number;
  month: number;
  day: number;
  /** Angle of the boresight from the direction away from the Earth. */
  tiltDeg: number;
  /** Direction of the tilt, from along the track toward the orbit normal. */
  azimuthDeg: number;
  /** Tumbling rate; zero keeps the camera fixed to the orbit. */
  tumbleDeg: number;
  sunExclusionDeg: number;
  earthLimbExclusionDeg: number;
  moonExclusionDeg: number;
  orbits: number;
  /** A two-line element set as pasted; empty for the circular orbit above. */
  tle: string;
  /** Further heads on the same body, pointed as the first one is. */
  heads: readonly HeadSetup[];
}

export interface HeadSetup {
  tiltDeg: number;
  azimuthDeg: number;
}

/** Most heads a mission follows, the first included. */
export const MAX_HEADS = 4;

/** The two lines of an element set found in pasted text, and its period. */
export interface ElementSet {
  lines: readonly [string, string];
  periodSeconds: number;
}

/**
 * Finds the two lines of an element set in pasted text, with or without a
 * name line above them. Only their shape is checked here; the engine checks
 * the sums and refuses a set it cannot propagate.
 */
export function elementSet(text: string): ElementSet | null {
  const lines = text.split(/\r?\n/).map((line) => line.trimEnd());
  const first = lines.find((line) => /^1 [ 0-9A-Z]{5}/.test(line) && line.length >= 68);
  const second = lines.find((line) => /^2 [ 0-9A-Z]{5}/.test(line) && line.length >= 68);
  if (!first || !second) {
    return null;
  }
  // Revolutions a day, columns 53 to 63 of the second line.
  const perDay = Number(second.slice(52, 63));
  return perDay > 0 ? { lines: [first, second], periodSeconds: 86400 / perDay } : null;
}

function direction(tiltDeg: number, azimuthDeg: number): [number, number, number] {
  const tilt = tiltDeg * DEG;
  const azimuth = azimuthDeg * DEG;
  return [Math.sin(tilt) * Math.cos(azimuth), Math.sin(tilt) * Math.sin(azimuth), Math.cos(tilt)];
}

const DEG = Math.PI / 180;
/** Moments a mission is sampled at. */
const SAMPLES = 720;

/** Julian date at noon of a Gregorian calendar date (Fliegel and Van Flandern 1968). */
export function julianDate(year: number, month: number, day: number): number {
  const a = Math.trunc((month - 14) / 12);
  return (
    day -
    32075 +
    Math.trunc((1461 * (year + 4800 + a)) / 4) +
    Math.trunc((367 * (month - 2 - 12 * a)) / 12) -
    Math.trunc((3 * Math.trunc((year + 4900 + a) / 100)) / 4)
  );
}

/** Seconds of one revolution on a circular orbit at this altitude. */
export function orbitalPeriod(altitudeKm: number): number {
  const radius = 6378.137 + altitudeKm;
  return 2 * Math.PI * Math.sqrt(radius ** 3 / 398600.4418);
}

export function missionSpec(setup: MissionSetup): MissionSpec {
  const elements = elementSet(setup.tle);
  const period = elements?.periodSeconds ?? orbitalPeriod(setup.altitudeKm);
  return {
    altitudeKm: setup.altitudeKm,
    inclinationDeg: setup.inclinationDeg,
    nodeDeg: setup.nodeDeg,
    julianDate: julianDate(setup.year, setup.month, setup.day),
    boresight: direction(setup.tiltDeg, setup.azimuthDeg),
    spinDeg: [0.8 * setup.tumbleDeg, 0.6 * setup.tumbleDeg, 0],
    sunExclusionDeg: setup.sunExclusionDeg,
    earthLimbExclusionDeg: setup.earthLimbExclusionDeg,
    moonExclusionDeg: setup.moonExclusionDeg,
    orbits: setup.orbits,
    stepSeconds: (period * setup.orbits) / SAMPLES,
    tle: elements?.lines ?? null,
    heads: setup.heads.slice(0, MAX_HEADS - 1).map((head) => direction(head.tiltDeg, head.azimuthDeg)),
  };
}
