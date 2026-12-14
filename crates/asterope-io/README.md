# asterope-io

Files around [Asterope](https://github.com/SpaceEngineerSS/asterope), a star tracker. `no_std` with `alloc`.

- FITS images read and written: 8, 16 and 32 bit integer and
  floating-point, extensions by name.
- `Wcs`: the world coordinates of a solved frame as FITS keywords, `TAN`
  or `ARC`, with the lens distortion as SIP polynomials.
- `Tdm`: CCSDS tracking data messages of right ascension and
  declination, written and read.
- `IodObservation`: IOD observation lines, written and read.
