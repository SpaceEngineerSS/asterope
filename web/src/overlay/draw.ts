import { starLabel } from '../data/star-names';
import { CONSTELLATION_LINES, MESSIER } from '../data/sky-layers';
import type { FrameResult, Pointing, Quaternion } from '../engine/types';
import { attitudeMatrix, directionFromRaDec, graticule, projectDirection } from '../lib/sky';
import type { Mat3, Projection, Vec3 } from '../lib/sky';
import type { OverlayOptions } from '../state/store';

export interface Viewport {
  /** Image coordinates shown at the canvas center. */
  centerX: number;
  centerY: number;
  /** Screen pixels per image pixel. */
  zoom: number;
  width: number;
  height: number;
}

export const COLORS = {
  match: '#7bd88f',
  unmatched: '#e0a030',
  rejected: '#dc674e',
  catalog: '#7d8784',
  grid: 'rgba(200, 205, 199, 0.16)',
  reticle: 'rgba(200, 205, 199, 0.55)',
  label: '#c8cdc7',
  /** What moved against the stars: the one colour that is not a star's. */
  object: '#5fd3e0',
  figure: 'rgba(200, 205, 199, 0.42)',
  deepSky: '#a9b0ab',
} as const;

export function toScreen(view: Viewport, x: number, y: number): [number, number] {
  return [(x - view.centerX) * view.zoom + view.width / 2, (y - view.centerY) * view.zoom + view.height / 2];
}

export function toImage(view: Viewport, sx: number, sy: number): [number, number] {
  return [(sx - view.width / 2) / view.zoom + view.centerX, (sy - view.height / 2) / view.zoom + view.centerY];
}

function crisp(value: number): number {
  return Math.round(value) + 0.5;
}

function cross(ctx: CanvasRenderingContext2D, x: number, y: number, arm: number, gap: number): void {
  const cx = crisp(x);
  const cy = crisp(y);
  ctx.beginPath();
  ctx.moveTo(cx - arm, cy);
  ctx.lineTo(cx - gap, cy);
  ctx.moveTo(cx + gap, cy);
  ctx.lineTo(cx + arm, cy);
  ctx.moveTo(cx, cy - arm);
  ctx.lineTo(cx, cy - gap);
  ctx.moveTo(cx, cy + gap);
  ctx.lineTo(cx, cy + arm);
  ctx.stroke();
}

function saltire(ctx: CanvasRenderingContext2D, x: number, y: number, arm: number): void {
  ctx.beginPath();
  ctx.moveTo(x - arm, y - arm);
  ctx.lineTo(x + arm, y + arm);
  ctx.moveTo(x - arm, y + arm);
  ctx.lineTo(x + arm, y - arm);
  ctx.stroke();
}

function ring(ctx: CanvasRenderingContext2D, x: number, y: number, radius: number): void {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, 2 * Math.PI);
  ctx.stroke();
}

function drawGraticule(
  ctx: CanvasRenderingContext2D,
  view: Viewport,
  frame: FrameResult,
  q: Quaternion,
  center: Pointing,
  projection: Projection,
): void {
  ctx.strokeStyle = COLORS.grid;
  ctx.lineWidth = 1;
  const lines = graticule(attitudeMatrix(q), projection, center, frame.index.fovXDeg, frame.width, frame.height);
  for (const line of lines) {
    for (const segment of line.points) {
      ctx.beginPath();
      segment.forEach(([x, y], i) => {
        const [sx, sy] = toScreen(view, x, y);
        if (i === 0) {
          ctx.moveTo(sx, sy);
        } else {
          ctx.lineTo(sx, sy);
        }
      });
      ctx.stroke();
    }
  }
}

function drawReticle(ctx: CanvasRenderingContext2D, view: Viewport, frame: FrameResult): void {
  const [x, y] = toScreen(view, (frame.width - 1) / 2, (frame.height - 1) / 2);
  ctx.strokeStyle = COLORS.reticle;
  ctx.lineWidth = 1;
  cross(ctx, x, y, 22, 7);
  ring(ctx, crisp(x), crisp(y), 14);
}

/** Pieces a figure's line is drawn in, so that it bends as the lens bends it. */
const FIGURE_PIECES = 6;

function slerp(a: Vec3, b: Vec3, t: number): Vec3 {
  const x = a[0] + (b[0] - a[0]) * t;
  const y = a[1] + (b[1] - a[1]) * t;
  const z = a[2] + (b[2] - a[2]) * t;
  const norm = Math.hypot(x, y, z) || 1;
  return [x / norm, y / norm, z / norm];
}

/** Whether a pixel is in the frame or within `margin` of it. */
function near(frame: FrameResult, x: number, y: number, margin: number): boolean {
  return x >= -margin && y >= -margin && x <= frame.width - 1 + margin && y <= frame.height - 1 + margin;
}

function drawConstellations(ctx: CanvasRenderingContext2D, view: Viewport, frame: FrameResult, a: Mat3, projection: Projection): void {
  const boresight: Vec3 = [a[2][0], a[2][1], a[2][2]];
  // Nothing farther from the boresight than the corner, and a little, can show.
  const reach = Math.cos(Math.min(Math.PI, ((frame.index.fovXDeg + frame.index.fovYDeg) * Math.PI) / 180 / 1.2));
  const margin = 0.25 * Math.max(frame.width, frame.height);
  ctx.strokeStyle = COLORS.figure;
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (const [ra0, dec0, ra1, dec1] of CONSTELLATION_LINES) {
    const from = directionFromRaDec(ra0, dec0);
    const to = directionFromRaDec(ra1, dec1);
    const facing = (d: Vec3) => d[0] * boresight[0] + d[1] * boresight[1] + d[2] * boresight[2];
    if (facing(from) < reach && facing(to) < reach) {
      continue;
    }
    let previous: [number, number] | null = null;
    for (let piece = 0; piece <= FIGURE_PIECES; piece += 1) {
      const at = projectDirection(a, slerp(from, to, piece / FIGURE_PIECES), projection);
      const shown = at !== null && near(frame, at[0], at[1], margin) ? at : null;
      if (shown && previous) {
        const [x0, y0] = toScreen(view, previous[0], previous[1]);
        const [x1, y1] = toScreen(view, shown[0], shown[1]);
        ctx.moveTo(x0, y0);
        ctx.lineTo(x1, y1);
      }
      previous = shown;
    }
  }
  ctx.stroke();
}

function drawDeepSky(ctx: CanvasRenderingContext2D, view: Viewport, frame: FrameResult, a: Mat3, projection: Projection): void {
  ctx.strokeStyle = COLORS.deepSky;
  ctx.fillStyle = COLORS.deepSky;
  ctx.lineWidth = 1;
  for (const object of MESSIER) {
    const at = projectDirection(a, directionFromRaDec(object.raDeg, object.decDeg), projection);
    if (!at || !near(frame, at[0], at[1], 0)) {
      continue;
    }
    const [x, y] = toScreen(view, at[0], at[1]);
    // A lozenge, which no star marker is.
    const half = 6;
    ctx.beginPath();
    ctx.moveTo(crisp(x), crisp(y) - half);
    ctx.lineTo(crisp(x) + half, crisp(y));
    ctx.lineTo(crisp(x), crisp(y) + half);
    ctx.lineTo(crisp(x) - half, crisp(y));
    ctx.closePath();
    ctx.stroke();
    ctx.fillText(object.name, x + 10, y + 10);
  }
}

function drawObjects(ctx: CanvasRenderingContext2D, view: Viewport, frame: FrameResult): void {
  ctx.strokeStyle = COLORS.object;
  ctx.fillStyle = COLORS.object;
  frame.rso?.objects.forEach((object, index) => {
    const [[ax, ay], [bx, by]] = object.endsPx;
    const [x0, y0] = toScreen(view, ax, ay);
    const [x1, y1] = toScreen(view, bx, by);
    const length = Math.hypot(x1 - x0, y1 - y0) || 1;
    // Offset to one side, so that the streak itself stays in view.
    const [nx, ny] = [(-(y1 - y0) / length) * 7, ((x1 - x0) / length) * 7];
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(x0 + nx, y0 + ny);
    ctx.lineTo(x1 + nx, y1 + ny);
    ctx.stroke();
    cross(ctx, x0, y0, 11, 4);
    cross(ctx, x1, y1, 11, 4);
    ctx.fillText(`OBJ ${index + 1}`, Math.max(x0, x1) + 14, (x0 > x1 ? y0 : y1) + 12);
  });
}

export interface OverlayContext {
  /** Lens distortion of the camera that produced the frame (k1 is taken from the solution). */
  distortion: readonly [number, number, number, number, number];
  /** Detection index emphasized by the star table, or null. */
  highlight: number | null;
}

export function drawOverlay(
  ctx: CanvasRenderingContext2D,
  view: Viewport,
  frame: FrameResult,
  options: OverlayOptions,
  context: OverlayContext,
): void {
  const { detect, solve } = frame;
  const attitude = solve.attitude;
  const k = solve.intrinsics;
  const projection: Projection = {
    fx: k.fx,
    fy: k.fy,
    cx: k.cx,
    cy: k.cy,
    distortion: [k.k1, k.k2 !== 0 ? k.k2 : context.distortion[1], context.distortion[2], context.distortion[3], context.distortion[4]],
    equidistant: k.equidistant,
  };
  ctx.lineWidth = 1;
  ctx.font = '11px "IBM Plex Mono", ui-monospace, monospace';
  ctx.textBaseline = 'middle';

  const gridQ = attitude?.q ?? frame.truthQ;
  const gridCenter = attitude?.pointing ?? frame.truthPointing;
  if (options.graticule && gridQ && gridCenter) {
    drawGraticule(ctx, view, frame, gridQ, gridCenter, projection);
  }
  if (options.reticle) {
    drawReticle(ctx, view, frame);
  }
  if (gridQ && (options.constellations || options.deepSky)) {
    const matrix = attitudeMatrix(gridQ);
    if (options.constellations) {
      drawConstellations(ctx, view, frame, matrix, projection);
    }
    if (options.deepSky) {
      drawDeepSky(ctx, view, frame, matrix, projection);
    }
  }

  const matchByDetection = new Map(attitude?.matches.map((m) => [m.detection, m]) ?? []);

  if (options.catalog) {
    const matchedHips = new Set(attitude?.matches.map((m) => m.hip) ?? []);
    ctx.strokeStyle = COLORS.catalog;
    for (const star of frame.field) {
      if (matchedHips.has(star.hip)) {
        continue;
      }
      const [x, y] = toScreen(view, star.x, star.y);
      const half = Math.max(3, 7 - star.mag * 0.6);
      ctx.strokeRect(crisp(x) - half, crisp(y) - half, 2 * half, 2 * half);
    }
  }

  if (options.rejected) {
    ctx.strokeStyle = COLORS.rejected;
    ctx.globalAlpha = 0.7;
    for (const blob of detect.rejected) {
      const [x, y] = toScreen(view, blob.x, blob.y);
      saltire(ctx, crisp(x), crisp(y), 4);
    }
    ctx.globalAlpha = 1;
  }

  if (options.pyramid && attitude?.pyramid) {
    ctx.strokeStyle = COLORS.match;
    ctx.globalAlpha = 0.55;
    const corners = attitude.pyramid
      .map((index) => detect.detections[index])
      .filter((d) => d !== undefined)
      .map((d) => toScreen(view, d.x, d.y));
    ctx.beginPath();
    corners.forEach((a, i) => {
      corners.slice(i + 1).forEach((b) => {
        ctx.moveTo(a[0], a[1]);
        ctx.lineTo(b[0], b[1]);
      });
    });
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  if (options.residuals && attitude) {
    ctx.strokeStyle = COLORS.unmatched;
    for (const match of attitude.matches) {
      const detection = detect.detections[match.detection];
      if (!detection || !Number.isFinite(match.predictedX)) {
        continue;
      }
      const [x, y] = toScreen(view, detection.x, detection.y);
      const dx = (detection.x - match.predictedX) * view.zoom * options.residualScale;
      const dy = (detection.y - match.predictedY) * view.zoom * options.residualScale;
      ctx.beginPath();
      ctx.moveTo(x, y);
      ctx.lineTo(x + dx, y + dy);
      ctx.stroke();
    }
  }

  const labelBudget = view.zoom >= 1.5 ? Infinity : 28;
  let labels = 0;
  const placed: { left: number; top: number; right: number; bottom: number }[] = [];
  detect.detections.forEach((detection, index) => {
    const match = matchByDetection.get(index);
    const [x, y] = toScreen(view, detection.x, detection.y);
    if (x < -40 || y < -40 || x > view.width + 40 || y > view.height + 40) {
      return;
    }
    const color = match ? COLORS.match : COLORS.unmatched;
    ctx.strokeStyle = color;
    if (options.centroids) {
      cross(ctx, x, y, 9, 3);
    }
    if (options.matches) {
      if (match) {
        ring(ctx, x, y, 12);
      } else if (!options.centroids) {
        ring(ctx, x, y, 6);
      }
    }
    if (context.highlight === index) {
      ctx.lineWidth = 2;
      ring(ctx, x, y, 17);
      ctx.lineWidth = 1;
    }
    if (options.labels && match && labels < labelBudget) {
      // Detections come brightest first, so a label yields to a brighter star's.
      const text = starLabel(match.hip);
      const box = { left: x + 14, top: y - 17, right: x + 18 + ctx.measureText(text).width, bottom: y - 3 };
      const collides = placed.some(
        (other) => box.left < other.right && box.right > other.left && box.top < other.bottom && box.bottom > other.top,
      );
      if (!collides) {
        placed.push(box);
        labels += 1;
        ctx.fillStyle = COLORS.match;
        ctx.fillText(text, x + 16, y - 10);
      }
    }
  });

  if (options.objects) {
    drawObjects(ctx, view, frame);
  }
}
