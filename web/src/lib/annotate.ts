import type { FrameResult } from '../engine/types';
import { COLORS, drawOverlay } from '../overlay/draw';
import type { OverlayContext } from '../overlay/draw';
import type { OverlayOptions } from '../state/store';
import { fixed } from './format';
import { buildLut, maximumOf, paint } from './stretch';
import type { Stretch } from './stretch';

/** Height of the strip of text under the image, pixels. */
export const TELEMETRY_HEIGHT = 44;
const GROUND = '#0b0c0c';

/** The two lines written under an annotated frame. */
export function telemetryLines(frame: FrameResult, source: string): [string, string] {
  const attitude = frame.solve.attitude;
  const k = frame.solve.intrinsics;
  const first = attitude
    ? `RA ${fixed(attitude.pointing.raDeg, 4)}°  DEC ${fixed(attitude.pointing.decDeg, 4)}°  ROLL ${fixed(attitude.pointing.rollDeg, 3)}°  FOV ${fixed(k.fovXDeg, 2)}°`
    : 'NO LOCK';
  const parts = [source, `${frame.width} × ${frame.height}`];
  if (attitude) {
    parts.push(`${attitude.matches.length} stars`, `${fixed(attitude.rmsArcsec, 1)}″ RMS`);
  }
  if (frame.rso) {
    parts.push(`${frame.rso.objects.length} object${frame.rso.objects.length === 1 ? '' : 's'}`);
  }
  parts.push('ASTEROPE');
  return [first, parts.join(' · ')];
}

/**
 * Draws the frame at its own size with the layers that are switched on and
 * a strip of telemetry under it, on a canvas the caller supplies.
 */
export function drawAnnotated(
  canvas: HTMLCanvasElement | OffscreenCanvas,
  frame: FrameResult,
  overlay: OverlayOptions,
  stretch: Stretch,
  context: OverlayContext,
  source: string,
): void {
  canvas.width = frame.width;
  canvas.height = frame.height + TELEMETRY_HEIGHT;
  const ctx = canvas.getContext('2d') as CanvasRenderingContext2D | null;
  if (!ctx) {
    throw new Error('2D canvas is unavailable');
  }
  const image = ctx.createImageData(frame.width, frame.height);
  const lut = buildLut(stretch, {
    background: frame.detect.background,
    noise: frame.detect.noise,
    maximum: maximumOf(frame.pixels),
  });
  paint(frame.pixels, lut, image.data);
  ctx.putImageData(image, 0, 0);
  ctx.save();
  ctx.beginPath();
  ctx.rect(0, 0, frame.width, frame.height);
  ctx.clip();
  drawOverlay(
    ctx,
    { centerX: (frame.width - 1) / 2, centerY: (frame.height - 1) / 2, zoom: 1, width: frame.width, height: frame.height },
    frame,
    overlay,
    context,
  );
  ctx.restore();

  ctx.fillStyle = GROUND;
  ctx.fillRect(0, frame.height, frame.width, TELEMETRY_HEIGHT);
  ctx.font = '12px "IBM Plex Mono", ui-monospace, monospace';
  ctx.textBaseline = 'middle';
  const [first, second] = telemetryLines(frame, source);
  ctx.fillStyle = frame.solve.attitude ? COLORS.match : COLORS.unmatched;
  ctx.fillText(first, 10, frame.height + 14, frame.width - 20);
  ctx.fillStyle = COLORS.label;
  ctx.fillText(second, 10, frame.height + 31, frame.width - 20);
}

/** The annotated frame as a PNG. */
export function annotatedPng(
  frame: FrameResult,
  overlay: OverlayOptions,
  stretch: Stretch,
  context: OverlayContext,
  source: string,
): Promise<Blob> {
  const canvas = document.createElement('canvas');
  drawAnnotated(canvas, frame, overlay, stretch, context, source);
  return new Promise((resolve, reject) => {
    canvas.toBlob((blob) => {
      if (blob) {
        resolve(blob);
      } else {
        reject(new Error('the frame could not be encoded'));
      }
    }, 'image/png');
  });
}
