import { describe, expect, it } from 'vitest';

import { focalLength35mm, fovAcrossLongSide, fovFromFocal35mm, readExif, swapsSides, upright } from './exif';

function jpegWithFocal(focal: number, little: boolean): ArrayBuffer {
  const tiff = new DataView(new ArrayBuffer(8 + 2 + 12 + 4 + 2 + 12 + 4));
  tiff.setUint16(0, little ? 0x4949 : 0x4d4d);
  tiff.setUint16(2, 42, little);
  tiff.setUint32(4, 8, little);
  tiff.setUint16(8, 1, little);
  tiff.setUint16(10, 0x8769, little);
  tiff.setUint16(12, 4, little);
  tiff.setUint32(14, 1, little);
  tiff.setUint32(18, 26, little);
  tiff.setUint16(26, 1, little);
  tiff.setUint16(28, 0xa405, little);
  tiff.setUint16(30, 3, little);
  tiff.setUint32(32, 1, little);
  tiff.setUint16(36, focal, little);

  const out = new DataView(new ArrayBuffer(2 + 4 + 6 + tiff.byteLength + 2));
  out.setUint16(0, 0xffd8);
  out.setUint16(2, 0xffe1);
  out.setUint16(4, 2 + 6 + tiff.byteLength);
  out.setUint32(6, 0x45786966);
  out.setUint16(10, 0);
  new Uint8Array(out.buffer).set(new Uint8Array(tiff.buffer), 12);
  out.setUint16(12 + tiff.byteLength, 0xffd9);
  return out.buffer;
}

describe('focalLength35mm', () => {
  it('reads both byte orders', () => {
    expect(focalLength35mm(jpegWithFocal(24, true))).toBe(24);
    expect(focalLength35mm(jpegWithFocal(85, false))).toBe(85);
  });

  it('returns null for non-JPEG or truncated data', () => {
    expect(focalLength35mm(new ArrayBuffer(0))).toBeNull();
    expect(focalLength35mm(Uint8Array.of(0x89, 0x50, 0x4e, 0x47).buffer)).toBeNull();
    expect(focalLength35mm(jpegWithFocal(24, true).slice(0, 20))).toBeNull();
  });
});

describe('fovFromFocal35mm', () => {
  it('matches the full-frame field of view', () => {
    expect(fovFromFocal35mm(50)).toBeCloseTo(39.6, 1);
    expect(fovFromFocal35mm(135)).toBeCloseTo(15.19, 1);
  });
});

/** A JPEG whose EXIF holds an orientation, a focal length as a RATIONAL and the focal-plane resolution. */
function jpegWithLens(little: boolean, orientation: number, focal: [number, number], perUnit: [number, number], unit: number): ArrayBuffer {
  // IFD0: orientation and the pointer to the EXIF IFD; then the EXIF IFD of five entries, then the two rationals.
  const exifIfd = 8 + 2 + 2 * 12 + 4;
  const values = exifIfd + 2 + 5 * 12 + 4;
  const tiff = new DataView(new ArrayBuffer(values + 16));
  tiff.setUint16(0, little ? 0x4949 : 0x4d4d);
  tiff.setUint16(2, 42, little);
  tiff.setUint32(4, 8, little);
  const entry = (at: number, tag: number, type: number, value: number) => {
    tiff.setUint16(at, tag, little);
    tiff.setUint16(at + 2, type, little);
    tiff.setUint32(at + 4, 1, little);
    if (type === 3) {
      tiff.setUint16(at + 8, value, little);
    } else {
      tiff.setUint32(at + 8, value, little);
    }
  };
  tiff.setUint16(8, 2, little);
  entry(10, 0x0112, 3, orientation);
  entry(22, 0x8769, 4, exifIfd);
  tiff.setUint16(exifIfd, 5, little);
  entry(exifIfd + 2, 0x920a, 5, values);
  entry(exifIfd + 14, 0xa002, 4, 6000);
  entry(exifIfd + 26, 0xa003, 4, 4000);
  entry(exifIfd + 38, 0xa20e, 5, values + 8);
  entry(exifIfd + 50, 0xa210, 3, unit);
  tiff.setUint32(values, focal[0], little);
  tiff.setUint32(values + 4, focal[1], little);
  tiff.setUint32(values + 8, perUnit[0], little);
  tiff.setUint32(values + 12, perUnit[1], little);

  const out = new DataView(new ArrayBuffer(2 + 4 + 6 + tiff.byteLength + 2));
  out.setUint16(0, 0xffd8);
  out.setUint16(2, 0xffe1);
  out.setUint16(4, 2 + 6 + tiff.byteLength);
  out.setUint32(6, 0x45786966);
  out.setUint16(10, 0);
  new Uint8Array(out.buffer).set(new Uint8Array(tiff.buffer), 12);
  out.setUint16(12 + tiff.byteLength, 0xffd9);
  return out.buffer;
}

describe('readExif', () => {
  it('reads a focal length stored as a fraction, not its offset', () => {
    // 50 mm as 500/10; a 6000-pixel detector 36 mm wide has 6000/3.6 pixels a centimetre.
    for (const little of [true, false]) {
      const exif = readExif(jpegWithLens(little, 6, [500, 10], [60000, 36], 3));
      expect(exif?.focalLengthMm).toBe(50);
      expect(exif?.orientation).toBe(6);
      expect(exif?.pixelMm).toBeCloseTo(0.006, 12);
      expect(exif?.focalLength35mm).toBeNull();
      expect(fovAcrossLongSide(exif ?? null)).toBeCloseTo(39.6, 1);
    }
  });

  it('takes a resolution without a unit, or in inches, as pixels an inch', () => {
    const exif = readExif(jpegWithLens(true, 1, [24, 1], [6000 * 254, 360], 2));
    expect(exif?.pixelMm).toBeCloseTo(0.006, 12);
    expect(fovAcrossLongSide(exif ?? null)).toBeCloseTo(73.74, 1);
  });

  it('prefers the 35 mm equivalent, and has no field without either', () => {
    expect(fovAcrossLongSide(readExif(jpegWithFocal(50, true)))).toBeCloseTo(39.6, 1);
    expect(fovAcrossLongSide(null)).toBeNull();
    expect(fovAcrossLongSide({ orientation: 1, focalLength35mm: null, focalLengthMm: 50, pixelMm: null, pixelWidth: 6000, pixelHeight: 4000 })).toBeNull();
    expect(readExif(jpegWithLens(true, 1, [50, 0], [1, 1], 2))?.focalLengthMm).toBeNull();
  });
});

describe('upright', () => {
  // A 3 x 2 image whose pixels are numbered along the rows:  1 2 3 / 4 5 6.
  const stored = Uint16Array.of(1, 2, 3, 4, 5, 6);
  // What a camera stores for each orientation is the upright image put through the inverse; these are the upright results.
  const expected: Record<number, { size: [number, number]; pixels: number[] }> = {
    1: { size: [3, 2], pixels: [1, 2, 3, 4, 5, 6] },
    2: { size: [3, 2], pixels: [3, 2, 1, 6, 5, 4] },
    3: { size: [3, 2], pixels: [6, 5, 4, 3, 2, 1] },
    4: { size: [3, 2], pixels: [4, 5, 6, 1, 2, 3] },
    5: { size: [2, 3], pixels: [1, 4, 2, 5, 3, 6] },
    6: { size: [2, 3], pixels: [4, 1, 5, 2, 6, 3] },
    7: { size: [2, 3], pixels: [6, 3, 5, 2, 4, 1] },
    8: { size: [2, 3], pixels: [3, 6, 2, 5, 1, 4] },
  };

  it.each([1, 2, 3, 4, 5, 6, 7, 8])('turns orientation %i upright', (orientation) => {
    const result = upright(stored, 3, 2, orientation);
    expect([result.width, result.height]).toEqual(expected[orientation]?.size);
    expect(Array.from(result.pixels)).toEqual(expected[orientation]?.pixels);
    expect(swapsSides(orientation)).toBe(orientation >= 5);
  });

  it('undoes itself: 6 and 8 are opposite turns, the others their own inverse', () => {
    const inverse: Record<number, number> = { 1: 1, 2: 2, 3: 3, 4: 4, 5: 5, 6: 8, 7: 7, 8: 6 };
    for (let orientation = 1; orientation <= 8; orientation += 1) {
      const once = upright(stored, 3, 2, orientation);
      const back = upright(once.pixels, once.width, once.height, inverse[orientation] ?? 1);
      expect(Array.from(back.pixels)).toEqual(Array.from(stored));
    }
  });

  it('keeps the channels of a colour image together, and leaves nonsense alone', () => {
    const rgba = Uint8ClampedArray.of(1, 1, 1, 1, 2, 2, 2, 2);
    expect(Array.from(upright(rgba, 2, 1, 3, 4).pixels)).toEqual([2, 2, 2, 2, 1, 1, 1, 1]);
    expect(upright(stored, 3, 2, 9).pixels).toBe(stored);
    expect(upright(stored, 3, 2, 0).pixels).toBe(stored);
  });
});
