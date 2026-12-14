const TAG_ORIENTATION = 0x0112;
const TAG_EXIF_IFD = 0x8769;
const TAG_FOCAL_LENGTH = 0x920a;
const TAG_PIXEL_X_DIMENSION = 0xa002;
const TAG_PIXEL_Y_DIMENSION = 0xa003;
const TAG_FOCAL_PLANE_X_RESOLUTION = 0xa20e;
const TAG_FOCAL_PLANE_RESOLUTION_UNIT = 0xa210;
const TAG_FOCAL_LENGTH_35MM = 0xa405;
const FULL_FRAME_LONG_SIDE_MM = 36;

/** Bytes of one value of each TIFF field type; 0 for types that are not numbers. */
const TYPE_SIZE = [0, 1, 0, 2, 4, 8, 1, 0, 2, 4, 8, 4, 8] as const;

interface Tiff {
  view: DataView;
  start: number;
  little: boolean;
}

/**
 * First value of a tag in an image file directory, or null. A value that
 * does not fit in the entry's four bytes is stored elsewhere and the entry
 * holds its offset: a RATIONAL, which every focal length is, always is.
 */
function findTag(tiff: Tiff, ifdOffset: number, tag: number): number | null {
  const { view, start, little } = tiff;
  const base = start + ifdOffset;
  if (base + 2 > view.byteLength) {
    return null;
  }
  const entries = view.getUint16(base, little);
  for (let i = 0; i < entries; i += 1) {
    const entry = base + 2 + i * 12;
    if (entry + 12 > view.byteLength) {
      return null;
    }
    if (view.getUint16(entry, little) !== tag) {
      continue;
    }
    const type = view.getUint16(entry + 2, little);
    const count = view.getUint32(entry + 4, little);
    const size = TYPE_SIZE[type] ?? 0;
    if (size === 0 || count === 0) {
      return null;
    }
    const at = size * count <= 4 ? entry + 8 : start + view.getUint32(entry + 8, little);
    if (at + size > view.byteLength) {
      return null;
    }
    switch (type) {
      case 1:
        return view.getUint8(at);
      case 6:
        return view.getInt8(at);
      case 3:
        return view.getUint16(at, little);
      case 8:
        return view.getInt16(at, little);
      case 4:
        return view.getUint32(at, little);
      case 9:
        return view.getInt32(at, little);
      case 5: {
        const denominator = view.getUint32(at + 4, little);
        return denominator === 0 ? null : view.getUint32(at, little) / denominator;
      }
      case 10: {
        const denominator = view.getInt32(at + 4, little);
        return denominator === 0 ? null : view.getInt32(at, little) / denominator;
      }
      case 11:
        return view.getFloat32(at, little);
      default:
        return view.getFloat64(at, little);
    }
  }
  return null;
}

/** The TIFF block of a JPEG's EXIF segment, or null. */
function exifBlock(bytes: ArrayBuffer): Tiff | null {
  const view = new DataView(bytes);
  if (view.byteLength < 4 || view.getUint16(0) !== 0xffd8) {
    return null;
  }
  let offset = 2;
  while (offset + 4 <= view.byteLength) {
    const marker = view.getUint16(offset);
    const length = view.getUint16(offset + 2);
    if ((marker & 0xff00) !== 0xff00 || length < 2) {
      return null;
    }
    const isExif =
      marker === 0xffe1 &&
      offset + 10 <= view.byteLength &&
      view.getUint32(offset + 4) === 0x45786966 &&
      view.getUint16(offset + 8) === 0;
    if (isExif) {
      const start = offset + 10;
      if (start + 8 > view.byteLength) {
        return null;
      }
      const order = view.getUint16(start);
      if (order !== 0x4949 && order !== 0x4d4d) {
        return null;
      }
      return { view, start, little: order === 0x4949 };
    }
    if (marker === 0xffda) {
      return null;
    }
    offset += 2 + length;
  }
  return null;
}

/** What a JPEG says about the camera that took it. Every part may be missing. */
export interface ExifCamera {
  /** 1 to 8, as the standard counts the eight ways an image can lie. */
  orientation: number | null;
  focalLength35mm: number | null;
  /** Focal length of the lens, millimetres. */
  focalLengthMm: number | null;
  /** Width of a pixel on the detector, millimetres, from the focal-plane resolution. */
  pixelMm: number | null;
  /** Size of the image as stored, before any turning. */
  pixelWidth: number | null;
  pixelHeight: number | null;
}

export function readExif(bytes: ArrayBuffer): ExifCamera | null {
  const tiff = exifBlock(bytes);
  if (!tiff) {
    return null;
  }
  const first = tiff.view.getUint32(tiff.start + 4, tiff.little);
  const exifIfd = findTag(tiff, first, TAG_EXIF_IFD);
  const inExif = (tag: number) => (exifIfd === null ? null : findTag(tiff, exifIfd, tag));
  const positive = (value: number | null) => (value !== null && value > 0 && Number.isFinite(value) ? value : null);
  const orientation = findTag(tiff, first, TAG_ORIENTATION);
  const resolution = positive(inExif(TAG_FOCAL_PLANE_X_RESOLUTION));
  // 2 is inches, which is also what a missing unit means; 3 is centimetres.
  const unit = inExif(TAG_FOCAL_PLANE_RESOLUTION_UNIT) ?? 2;
  const unitMm = unit === 3 ? 10 : unit === 4 ? 1 : unit === 5 ? 0.001 : 25.4;
  return {
    orientation: orientation !== null && orientation >= 1 && orientation <= 8 ? orientation : null,
    focalLength35mm: positive(inExif(TAG_FOCAL_LENGTH_35MM)),
    focalLengthMm: positive(inExif(TAG_FOCAL_LENGTH)),
    pixelMm: resolution === null ? null : unitMm / resolution,
    pixelWidth: positive(inExif(TAG_PIXEL_X_DIMENSION)),
    pixelHeight: positive(inExif(TAG_PIXEL_Y_DIMENSION)),
  };
}

/** 35 mm-equivalent focal length from a JPEG's EXIF block, if present. */
export function focalLength35mm(bytes: ArrayBuffer): number | null {
  return readExif(bytes)?.focalLength35mm ?? null;
}

/** Field of view (degrees) across the long image side for a 35 mm-equivalent focal length. */
export function fovFromFocal35mm(focalMm: number): number {
  return (2 * Math.atan(FULL_FRAME_LONG_SIDE_MM / (2 * focalMm)) * 180) / Math.PI;
}

/**
 * Field of view (degrees) across the long side of the image, from whatever
 * the file holds: the 35 mm-equivalent focal length, or else the focal
 * length with the size of a pixel on the detector.
 */
export function fovAcrossLongSide(exif: ExifCamera | null): number | null {
  if (!exif) {
    return null;
  }
  if (exif.focalLength35mm !== null) {
    return fovFromFocal35mm(exif.focalLength35mm);
  }
  const longSide = Math.max(exif.pixelWidth ?? 0, exif.pixelHeight ?? 0);
  if (exif.focalLengthMm !== null && exif.pixelMm !== null && longSide > 0) {
    return (2 * Math.atan((longSide * exif.pixelMm) / (2 * exif.focalLengthMm)) * 180) / Math.PI;
  }
  return null;
}

/** Whether an orientation turns the image onto its side. */
export function swapsSides(orientation: number): boolean {
  return orientation >= 5 && orientation <= 8;
}

/**
 * The pixels of an image stored in `orientation`, put upright: row-major,
 * `width` by `height` in, and the size out. Orientation 1 and anything that
 * is not an orientation return the input.
 */
export function upright<T extends Uint8ClampedArray | Uint16Array>(
  pixels: T,
  width: number,
  height: number,
  orientation: number,
  channels = 1,
): { pixels: T; width: number; height: number } {
  if (!Number.isInteger(orientation) || orientation <= 1 || orientation > 8) {
    return { pixels, width, height };
  }
  const swap = swapsSides(orientation);
  const outWidth = swap ? height : width;
  const outHeight = swap ? width : height;
  const out = new (pixels.constructor as new (length: number) => T)(pixels.length);
  for (let y = 0; y < outHeight; y += 1) {
    for (let x = 0; x < outWidth; x += 1) {
      // Where the upright pixel (x, y) lies in the stored image.
      let sx: number;
      let sy: number;
      switch (orientation) {
        case 2:
          [sx, sy] = [width - 1 - x, y];
          break;
        case 3:
          [sx, sy] = [width - 1 - x, height - 1 - y];
          break;
        case 4:
          [sx, sy] = [x, height - 1 - y];
          break;
        case 5:
          [sx, sy] = [y, x];
          break;
        case 6:
          [sx, sy] = [y, height - 1 - x];
          break;
        case 7:
          [sx, sy] = [width - 1 - y, height - 1 - x];
          break;
        default:
          [sx, sy] = [width - 1 - y, x];
          break;
      }
      const from = (sy * width + sx) * channels;
      const to = (y * outWidth + x) * channels;
      for (let c = 0; c < channels; c += 1) {
        out[to + c] = pixels[from + c] ?? 0;
      }
    }
  }
  return { pixels: out, width: outWidth, height: outHeight };
}
