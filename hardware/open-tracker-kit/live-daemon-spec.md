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

For an autopilot, `ATTITUDE_QUATERNION`, message 31 of the common set. Its
definition, read on 2026-12-15 in `message_definitions/v1.0/common.xml` on
the master branch of `mavlink/mavlink`:

| Field | Type | Meaning |
|---|---|---|
| `time_boot_ms` | `uint32_t` | Time since system boot, ms |
| `q1` | `float` | w, 1 in the null rotation |
| `q2` | `float` | x |
| `q3` | `float` | y |
| `q4` | `float` | z |
| `rollspeed` | `float` | Rate about body X, rad/s |
| `pitchspeed` | `float` | Rate about body Y, rad/s |
| `yawspeed` | `float` | Rate about body Z, rad/s |
| `repr_offset_q` | `float[4]` | Extension; `[0, 0, 0, 0]` when there is no offset |

The message is a Hamilton quaternion in the order w, x, y, z that rotates
vectors from the vehicle body frame (X front, Y right, Z down) to the local
north-east-down frame: `v_NED = q v_body q^-1`.

That is not what the solver gives, in four ways.

| | Asterope | `ATTITUDE_QUATERNION` |
|---|---|---|
| Order | `[q1, q2, q3, q4]`, scalar last, `q4 >= 0` | `q1` is the scalar |
| Sense | Turns reference vectors into the sensor frame, `b = A(q) r` with `A(q) = (q4^2 - v.v) I + 2 v v^T - 2 q4 [v x]` | Rotates body vectors into the reference frame |
| Reference | ICRS | North-east-down at the vehicle |
| Body | Sensor: +Z boresight, +X image right, +Y image down | X front, Y right, Z down |

The first two cancel into a reordering. The Hamilton rotation matrix of
`(w, v)` is `(w^2 - v.v) I + 2 v v^T + 2 w [v x]`, the transpose of `A` for
the same four numbers. So the Hamilton quaternion `w = q4`, `(x, y, z) =
(q1, q2, q3)` rotates sensor vectors into ICRS, with no sign changed.

The other two are rotations the daemon has to be given:

```
q_mav = q(NED from ICRS) * q(ICRS from sensor) * q(sensor from body)
```

as Hamilton products, each factor rotating vectors from the frame on its
right to the frame on its left.

- `q(ICRS from sensor)` is the reordering above.
- `q(sensor from body)` is the mounting, fixed, from the configuration. A
  camera that looks along the vehicle's X with the image upright has its
  +Z on body X, its +X on body Y and its +Y on body Z.
- `q(NED from ICRS)` needs the time and the place: precession and nutation
  to the equator of date, the Earth's rotation angle, then latitude and
  longitude. Precession alone is about a third of a degree since J2000, so
  it cannot be left out. The solver has none of this; a time error of one
  second is 15 arcseconds of attitude.

`rollspeed`, `pitchspeed` and `yawspeed` are the solver's rate turned by
the mounting. The solver's rate is against the stars, which differs from a
rate against the Earth by the Earth's own 15 arcseconds per second.
`repr_offset_q` is sent as zeros.

The fields are single precision. One unit in the last place of a float near
1 is about 0.02 arcseconds of angle, below what this kit can measure.

Sending the solver's quaternion in this message without the three
rotations would be wrong, and an autopilot would not notice. None of the
conversion is written or tested.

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
