import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

import { describe, expect, it } from 'vitest';

import type { FrameResult, Quaternion } from '../engine/types';
import { initSync, pointingQuaternion, wcsText as engineWcs } from '../wasm/asterope_wasm.js';
import { frameFits, matchesCsv, solutionJson, wcsText } from './export';

// Frames are built while the tests are collected, so the engine is loaded first.
initSync({ module: readFileSync(fileURLToPath(new URL('../wasm/asterope_wasm_bg.wasm', import.meta.url))) });

const DEG = Math.PI / 180;
const intrinsics = { fx: 4200, fy: 4200, cx: 511.5, cy: 383.5, k1: 0, k2: 0, fovXDeg: 13.9, equidistant: false };

type Lens = Partial<typeof intrinsics>;

/** The keywords the worker attaches to a solved frame. */
function keywords(q: Quaternion, lens: typeof intrinsics): FrameResult['wcs'] {
  const camera = Float64Array.of(lens.fx, lens.fy, lens.cx, lens.cy, lens.k1, lens.equidistant ? 1 : 0, lens.k2);
  return {
    top: engineWcs(Float64Array.from(q), camera, 1024, 768, false),
    bottom: engineWcs(Float64Array.from(q), camera, 1024, 768, true),
  };
}

function frame(pointing: { raDeg: number; decDeg: number; rollDeg: number } | null, lens: Lens = {}): FrameResult {
  const q = pointing ? (Array.from(pointingQuaternion(pointing.raDeg, pointing.decDeg, pointing.rollDeg)) as unknown as Quaternion) : null;
  const camera = { ...intrinsics, ...lens };
  return {
    width: 1024,
    height: 768,
    pixels: new Uint16Array(1024 * 768).fill(100),
    index: { stars: 0, pairs: 0, magLimit: 6, fovXDeg: 13.9, fovYDeg: 10.4, pixelScaleArcsec: 49, rebuilt: false },
    detect: {
      detections: [{ x: 600.25, y: 300.5, flux: 9000, peak: 800, snr: 90, area: 20, saturated: false, sigma: 1.2, stellarity: 1 }],
      rejected: [],
      background: 100,
      noise: 1.4,
      blobs: 1,
      noiseBlobs: 0,
      hotPixels: 0,
      cosmicRays: 0,
      tooLarge: 0,
      edge: 0,
    },
    solve: {
      attitude: pointing && {
        q: q ?? [0, 0, 0, 1],
        pointing,
        rmsArcsec: 2.5,
        lambdaMax: 1,
        questQMethodRad: 0,
        questSvdRad: 0,
        chanceProbability: 1e-12,
        sigmaArcsec: [1, 1, 9],
        pyramid: null,
        matches: [
          { detection: 0, hip: 27989, mag: 0.45, residualArcsec: 1.5, predictedX: 600.2, predictedY: 300.6, catalogIndex: 9 },
        ],
      },
      triads: 1,
      pyramids: 1,
      scalesTried: 1,
      refined: false,
      intrinsics: camera,
    },
    field: [],
    wcs: q && keywords(q, camera),
    rso: null,
    truth: [],
    truthPointing: null,
    truthQ: null,
    error: null,
    timing: { renderMs: 0, detectMs: 1, identifyMs: 1, indexMs: 0 },
    stopped: false,
    track: null,
  stack: null,
  };
}

/** Pixel of a sky position from the conventions in docs/conventions.md, without quaternions. */
function project(pointing: { raDeg: number; decDeg: number; rollDeg: number }, raDeg: number, decDeg: number): [number, number] {
  const [a, d, r] = [pointing.raDeg * DEG, pointing.decDeg * DEG, pointing.rollDeg * DEG];
  const boresight = [Math.cos(d) * Math.cos(a), Math.cos(d) * Math.sin(a), Math.sin(d)];
  const north = [-Math.sin(d) * Math.cos(a), -Math.sin(d) * Math.sin(a), Math.cos(d)];
  const east = [-Math.sin(a), Math.cos(a), 0];
  const up = north.map((n, i) => n * Math.cos(r) + (east[i] ?? 0) * Math.sin(r));
  const yAxis = up.map((v) => -v);
  const xAxis = [
    (yAxis[1] ?? 0) * (boresight[2] ?? 0) - (yAxis[2] ?? 0) * (boresight[1] ?? 0),
    (yAxis[2] ?? 0) * (boresight[0] ?? 0) - (yAxis[0] ?? 0) * (boresight[2] ?? 0),
    (yAxis[0] ?? 0) * (boresight[1] ?? 0) - (yAxis[1] ?? 0) * (boresight[0] ?? 0),
  ];
  const [ra, dec] = [raDeg * DEG, decDeg * DEG];
  const star = [Math.cos(dec) * Math.cos(ra), Math.cos(dec) * Math.sin(ra), Math.sin(dec)];
  const dot = (axis: number[]) => axis.reduce((sum, v, i) => sum + v * (star[i] ?? 0), 0);
  return [(intrinsics.fx * dot(xAxis)) / dot(boresight) + intrinsics.cx, (intrinsics.fy * dot(yAxis)) / dot(boresight) + intrinsics.cy];
}

function parse(text: string): Map<string, number> {
  return new Map(
    text
      .split('\n')
      .map((c) => [c.slice(0, 8).trim(), Number(c.slice(10, 30))] as const)
      .filter(([, v]) => Number.isFinite(v)),
  );
}

/** RA / Dec (degrees) of a pixel according to a set of TAN keywords, the standard read here independently. */
function tanPixelToSky(k: Map<string, number>, x: number, y: number): [number, number] {
  const value = (name: string) => k.get(name) ?? NaN;
  const du = x + 1 - value('CRPIX1');
  const dv = y + 1 - value('CRPIX2');
  const xi = (value('CD1_1') * du + value('CD1_2') * dv) * DEG;
  const eta = (value('CD2_1') * du + value('CD2_2') * dv) * DEG;
  const ra0 = value('CRVAL1') * DEG;
  const dec0 = value('CRVAL2') * DEG;
  const denominator = Math.cos(dec0) - eta * Math.sin(dec0);
  const ra = ra0 + Math.atan2(xi, denominator);
  const dec = Math.atan2(Math.sin(dec0) + eta * Math.cos(dec0), Math.hypot(xi, denominator));
  return [((ra / DEG) % 360 + 360) % 360, dec / DEG];
}

describe('wcsText', () => {
  it.each([
    { raDeg: 83.8, decDeg: -5.4, rollDeg: 0 },
    { raDeg: 200, decDeg: 61, rollDeg: 37 },
    { raDeg: 359.5, decDeg: -70, rollDeg: 215 },
  ])('agrees with the camera model at $raDeg, $decDeg, roll $rollDeg', (pointing) => {
    const text = wcsText(frame(pointing));
    expect(text).toContain("'RA---TAN'");
    expect(text?.endsWith('END\n')).toBe(true);
    const k = parse(text ?? '');
    for (const [dRa, dDec] of [[0, 0], [2.5, 1], [-3, -2], [1, -3.5]] as const) {
      const ra = pointing.raDeg + dRa / Math.cos(pointing.decDeg * DEG);
      const dec = pointing.decDeg + dDec;
      const [x, y] = project(pointing, ra, dec);
      const [raBack, decBack] = tanPixelToSky(k, x, y);
      expect(((raBack - ra + 540) % 360) - 180).toBeCloseTo(0, 8);
      expect(decBack).toBeCloseTo(dec, 8);
    }
  });

  it('carries the lens as polynomials', () => {
    const text = wcsText(frame({ raDeg: 10, decDeg: 20, rollDeg: 30 }, { k1: -0.08, k2: 0.02 })) ?? '';
    expect(text).toContain("'RA---TAN-SIP'");
    expect(text).toMatch(/^A_ORDER *=/m);
    expect(text).toMatch(/^BP_ORDER=/m);
    const wide = wcsText(frame({ raDeg: 10, decDeg: 20, rollDeg: 30 }, { fx: 700, fy: 700, equidistant: true })) ?? '';
    expect(wide).toContain("'RA---ARC'");
  });

  it('is absent without a solution', () => {
    expect(wcsText(frame(null))).toBeNull();
  });
});

describe('text exports', () => {
  const solved = frame({ raDeg: 88.8, decDeg: 7.4, rollDeg: 10 });

  it('writes JSON with names and convention', () => {
    const data = JSON.parse(solutionJson(solved, 'orion.jpg')) as {
      solved: boolean;
      quaternion: { convention: string };
      matches: { hip: number; name: string | null; x: number }[];
    };
    expect(data.solved).toBe(true);
    expect(data.quaternion.convention).toContain('scalar last');
    expect(data.matches).toEqual([expect.objectContaining({ hip: 27989, name: 'Betelgeuse', x: 600.25 })]);
    expect((JSON.parse(solutionJson(frame(null), null)) as { solved: boolean }).solved).toBe(false);
  });

  it('writes CSV rows', () => {
    expect(matchesCsv(solved).trim().split('\n')).toEqual([
      'hip,name,magnitude,x,y,predicted_x,predicted_y,residual_arcsec',
      '27989,Betelgeuse,0.450,600.250,300.500,600.200,300.600,1.50',
    ]);
  });
});

describe('frameFits', () => {
  it('writes a block-aligned unsigned 16-bit image, bottom row first', () => {
    const source = frame({ raDeg: 10, decDeg: 20, rollDeg: 30 });
    source.pixels[0] = 65535;
    source.pixels[1024 * 767] = 7;
    const bytes = frameFits(source);
    expect(bytes.length % 2880).toBe(0);
    const header = new TextDecoder().decode(bytes.subarray(0, 2880));
    expect(header.startsWith('SIMPLE  =                    T')).toBe(true);
    expect(header).toContain('NAXIS1  =                 1024');
    expect(header).toContain("CTYPE1  = 'RA---TAN'");
    expect(header).toContain('CRPIX2  =');
    const dataStart = header.includes('END     ') ? 2880 : NaN;
    const view = new DataView(bytes.buffer);
    // First stored row is the bottom image row.
    expect(view.getInt16(dataStart, false) + 32768).toBe(7);
    expect(view.getInt16(dataStart + 1024 * 767 * 2, false) + 32768).toBe(65535);
  });
});
