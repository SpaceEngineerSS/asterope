import { describe, expect, it } from 'vitest';

import { CONSTELLATION_LINES, MESSIER } from './sky-layers';

const near = (a: number, b: number, tolerance: number) => Math.abs(a - b) < tolerance;

describe('sky layers', () => {
  it('hold the figures and the Messier objects the generator announced', () => {
    expect(CONSTELLATION_LINES).toHaveLength(657);
    expect(MESSIER).toHaveLength(109);
    expect(MESSIER.some((object) => object.name === 'M102')).toBe(false);
  });

  it('join the belt of Orion', () => {
    // Alnitak to Alnilam, and Alnilam to Mintaka.
    const joins = (ra0: number, dec0: number, ra1: number, dec1: number) =>
      CONSTELLATION_LINES.some(
        ([a, b, c, d]) =>
          (near(a, ra0, 0.05) && near(b, dec0, 0.05) && near(c, ra1, 0.05) && near(d, dec1, 0.05)) ||
          (near(a, ra1, 0.05) && near(b, dec1, 0.05) && near(c, ra0, 0.05) && near(d, dec0, 0.05)),
      );
    expect(joins(85.19, -1.943, 84.053, -1.202)).toBe(true);
    expect(joins(84.053, -1.202, 83.002, -0.299)).toBe(true);
  });

  it('keep every position on the sphere and put Andromeda where it is', () => {
    for (const [ra0, dec0, ra1, dec1] of CONSTELLATION_LINES) {
      expect(ra0 >= 0 && ra0 < 360 && ra1 >= 0 && ra1 < 360 && Math.abs(dec0) <= 90 && Math.abs(dec1) <= 90).toBe(true);
    }
    const m31 = MESSIER.find((object) => object.name === 'M31');
    expect(m31?.kind).toBe('galaxy');
    expect(near(m31?.raDeg ?? 0, 10.68, 0.05) && near(m31?.decDeg ?? 0, 41.27, 0.05)).toBe(true);
  });
});
