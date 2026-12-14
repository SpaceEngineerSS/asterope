import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

import { describe, expect, it } from 'vitest';

import {
  initSync,
  multiheadParityDigest,
  parityDigest,
  patternParityDigest,
  sgp4ParityDigest,
} from '../wasm/asterope_wasm.js';

const wasmPath = fileURLToPath(new URL('../wasm/asterope_wasm_bg.wasm', import.meta.url));
const recordedPath = fileURLToPath(new URL('../../../data/parity.txt', import.meta.url));
const recorded = (name: string): string =>
  readFileSync(fileURLToPath(new URL(`../../../data/parity/${name}.txt`, import.meta.url)), 'utf8').trim();

describe('WebAssembly build', () => {
  it('reproduces the native frame and solution bit for bit', () => {
    initSync({ module: readFileSync(wasmPath) });
    expect(parityDigest()).toBe(readFileSync(recordedPath, 'utf8').trim());
  });

  it('solves through a pattern table to the bits of the native build', () => {
    initSync({ module: readFileSync(wasmPath) });
    expect(patternParityDigest()).toBe(recorded('pattern'));
  });

  it('joins two heads, filters and gathers trails to the bits of the native build', () => {
    initSync({ module: readFileSync(wasmPath) });
    expect(multiheadParityDigest()).toBe(recorded('multihead'));
  });

  it('propagates an orbit to the bits of the native build', () => {
    initSync({ module: readFileSync(wasmPath) });
    expect(sgp4ParityDigest()).toBe(recorded('sgp4'));
  });
});
