# asterope-ffi

The C interface to [Asterope](https://github.com/SpaceEngineerSS/asterope), a star tracker: a header
(`include/asterope.h`) and a static or shared library. A frame goes in, an
attitude quaternion comes out.

`cargo build --release -p asterope-ffi` builds the library;
`examples/solve.c` is a complete program. The guide is
[docs/integration.md](https://github.com/SpaceEngineerSS/asterope/blob/main/docs/integration.md).

## Without an operating system

```
cargo build --release -p asterope-ffi --no-default-features \
    --features bare-metal,panic-halt --target thumbv7em-none-eabihf
```

builds the library `no_std` and without an allocator. Firmware defines
`ASTEROPE_BARE_METAL` before including the header and makes the tracker
with `asterope_tracker_init` in a buffer of its own, of the size
`asterope_tracker_size` reports; the catalog and the index are read where
they are. Leave `panic-halt` out when the firmware has a panic handler of
its own. `asterope_tracker_rso`, which measures the streaks of a solved
frame and reports what moved against the stars, is in the build with
`std` only. A complete image for a Cortex-M7 is in
[`examples/bare-metal-c`](https://github.com/SpaceEngineerSS/asterope/tree/main/examples/bare-metal-c).
