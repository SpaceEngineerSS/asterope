# Live daemon: draft specification

**[NOT HARDWARE-VERIFIED]** This program does not exist. Nothing below has
been implemented, run on a Raspberry Pi or received by anything. It is a
draft to argue with before writing code.

## Purpose

One process on the kit's computer: take raw frames from the camera, solve
each with the Asterope tracker, send the attitude to whoever listens.

```
camera --raw frame, time--> solve --attitude--> packet --UDP--> listener
```

## Capture

- Raw sensor data, one channel, before any image processing: no
  demosaicing, no noise reduction, no lens shading, no compression. Ten-bit
  samples go to the solver as 16-bit values.
- Exposure and gain fixed by the configuration. Automatic exposure and
  gain are off; a tracker that changes its own exposure changes its own
  noise model.
- Each frame carries the time of the middle of its exposure. The sensor
  timestamp is on the computer's monotonic clock; the daemon keeps the
  offset to UTC and reports it as a quality flag when the clock is not
  disciplined. A Raspberry Pi has no clock that survives power-off.
- A frame that arrives late is dropped, not queued: the newest frame is
  always the one solved.
- A dark frame and a bad-pixel list, if the configuration names them, are
  applied by the solver (`Preprocess`), not here.

A colour sensor delivers a Bayer mosaic. What to do with it (one colour
plane, or 2 x 2 sums) is open and changes the pixel scale by two.

## Solve

The tracker is the one in this repository, through its Python package or
its C interface.

- First frame, and any frame after lock is lost: lost-in-space.
- After that: `update(frame, dt)`, which follows the stars from the last
  attitude and falls back to lost-in-space by itself.
- Camera model from a calibration made beforehand (`asterope calibrate`),
  not from the lens's nominal focal length.
- The solver's own scratch memory is allocated once at start.

The frame rate the kit's computers reach is not known. The daemon measures
the time of each stage and reports it.

## Output

The attitude is the solver's: a quaternion that turns ICRS vectors into the
sensor frame, scalar last, scalar part not negative, with +Z the boresight.
A mounting quaternion in the configuration, if given, turns it into a body
frame before it is sent.

### Native packet

One UDP datagram per solved frame, also when there is no lock. Big-endian.
The first six bytes are a CCSDS space packet primary header, so the packet
can be carried by anything that carries space packets; the secondary header
is this draft's own and not a CCSDS time code.

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | Version 0, type 0 (telemetry), secondary header flag 1, APID (11 bits, configured) |
| 2 | 2 | Sequence flags 3 (unsegmented), sequence count (14 bits) |
| 4 | 2 | Packet data length: 85 |
| 6 | 4 | Middle of exposure, seconds since 1970-01-01 UTC |
| 10 | 4 | Nanoseconds |
| 14 | 1 | Status: 0 no lock, 1 lost-in-space lock, 2 tracking |
| 15 | 1 | Matched stars |
| 16 | 2 | Flags: bit 0 clock not disciplined, bit 1 frames were dropped, bit 2 body frame |
| 18 | 32 | Quaternion x, y, z, w, four IEEE 754 doubles |
| 50 | 24 | Covariance, upper triangle xx, xy, xz, yy, yz, zz, six floats, rad^2 |
| 74 | 12 | Angular rate x, y, z, three floats, rad/s; NaN when not estimated |
| 86 | 4 | Residual RMS, float, arcseconds |
| 90 | 2 | CRC-16/CCITT-FALSE over bytes 0 to 89 |

92 bytes. Without lock the quaternion, covariance and residual are NaN.

### MAVLink

For an autopilot, `ATTITUDE_QUATERNION` (message 31 of the common set):
`time_boot_ms`, `q1` to `q4` with the scalar first, and three body rates.

Two things have to be settled before this is useful, and neither is:

- That message describes the vehicle against a local north-east-down
  frame, not against the stars. Sending it needs the place and the time,
  to turn ICRS into that frame, and the daemon then has to be given both.
  Sending the inertial quaternion in it unchanged would be wrong.
- Its fields are single precision. One unit in the last place of a float
  near 1 is about 0.02 arcseconds of angle, which is below what this kit
  can measure, so nothing is lost; it is stated so that nobody has to
  wonder.

The field list above was written from memory of the message set. Check it
against the current `common.xml` before implementing.

## Configuration

One file: camera device, frame size, exposure, gain, calibration file,
catalog and index files, optional dark frame and bad-pixel list, optional
mounting quaternion, destination address and port, packet kinds to send,
APID.

## Not in this draft

- Authentication or encryption of the packets.
- Commands to the daemon over the network.
- Several cameras into one attitude, which the core supports
  (`MultiHeadTracker`) and this draft does not use.
- A gyro.
- Any claim about latency, rate or accuracy.
