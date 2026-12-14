// Ray check of the baffle section. [NOT HARDWARE-VERIFIED]
//
// Repeats the vane placement of baffle.scad, then traces rays through the
// section: every ray at the exclusion angle or beyond that enters the front
// opening is followed to its first surface. A ray that reaches the lens, or
// that lands on a stretch of wall some point of the lens can see, is counted.
// Both counts should be zero.
//
//   node check-baffle.mjs <fov_deg> <aperture_mm> <exclusion_deg> [vane_depth_mm]

const [fov, aperture, exclusion, depthArg] = process.argv.slice(2).map(Number);
if (![fov, aperture, exclusion].every(Number.isFinite)) {
  console.error('usage: node check-baffle.mjs <fov_deg> <aperture_mm> <exclusion_deg> [vane_depth_mm]');
  process.exit(2);
}

const rad = Math.PI / 180;
const clearance = 1.0;
const depth = Number.isFinite(depthArg) ? depthArg : 6;
const minRing = 1.2 + 0.8;
const a = aperture / 2;
const tt = Math.tan((fov / 2) * rad);
const te = Math.tan(exclusion * rad);
if (!(te > tt)) {
  console.error('exclusion_deg must exceed half the field of view');
  process.exit(2);
}

const L = (2 * a + clearance) / (te - tt);
const vaneR = (z) => a + clearance + z * tt;
const Re = vaneR(L);
const Rw = Re + depth;
const litBelow = (z) => z - ((Rw - vaneR(z)) * (L - z)) / (vaneR(z) + Re);
const needed = (zl) => (zl * (2 * a + clearance)) / (Rw + a - zl * tt);

const zs = [L];
for (;;) {
  const z = zs[zs.length - 1];
  if (litBelow(z) <= 0 || zs.length >= 24) break;
  const next = Math.max(needed(litBelow(z)), minRing);
  if (next > z - minRing) break;
  zs.push(next);
}

const visible = (zw) => {
  for (let j = 0; j <= 200; j += 1) {
    const y = -a + (2 * a * j) / 200;
    let clear = true;
    for (const z of zs) {
      if (z >= zw) continue;
      const at = y + ((Rw - y) * z) / zw;
      if (Math.abs(at) >= vaneR(z)) {
        clear = false;
        break;
      }
    }
    if (clear) return true;
  }
  return false;
};

let rays = 0;
let direct = 0;
let oneBounce = 0;
let onWall = 0;
let vignetted = 0;

for (const z of zs) {
  if (vaneR(z) < a + z * tt) vignetted += 1;
}

for (let i = 0; i <= 2000; i += 1) {
  const y0 = -Re + (2 * Re * i) / 2000;
  for (let k = 0; k <= 1000; k += 1) {
    const phi = exclusion + ((89.9 - exclusion) * k) / 1000;
    const slope = Math.tan(phi * rad);
    rays += 1;
    const yAt = (z) => y0 + (L - z) * slope;
    let stopped = false;
    let from = L;
    for (const z of zs.slice(1).concat([0])) {
      const zWall = L - (Rw - y0) / slope;
      if (zWall > z && zWall <= from) {
        onWall += 1;
        if (visible(zWall)) oneBounce += 1;
        stopped = true;
        break;
      }
      if (z > 0 && Math.abs(yAt(z)) >= vaneR(z)) {
        stopped = true;
        break;
      }
      from = z;
    }
    if (!stopped && Math.abs(yAt(0)) < a - 1e-9) direct += 1;
  }
}

console.log(
  JSON.stringify({
    fov_deg: fov,
    aperture_mm: aperture,
    exclusion_deg: exclusion,
    length_mm: Number(L.toFixed(3)),
    front_opening_mm: Number((2 * Re).toFixed(3)),
    inner_mm: Number((2 * Rw).toFixed(3)),
    vanes: zs.length,
    lit_wall_left_mm: Number(Math.max(0, litBelow(zs[zs.length - 1])).toFixed(3)),
    z_mm: zs.map((z) => Number(z.toFixed(3))),
    rays,
    on_wall: onWall,
    direct_on_lens: direct,
    one_bounce_in_sight: oneBounce,
    vanes_inside_field: vignetted,
  }),
);
process.exit(direct === 0 && oneBounce === 0 && vignetted === 0 ? 0 : 1);
