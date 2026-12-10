# The tracker in C firmware

A C program that runs the star tracker with no operating system and no
allocator: `main.c` builds the tracker in a buffer set aside at link time
with `asterope_tracker_init`, reads the catalog and the index where the
linker put them, solves two frames and checks each quaternion, bit for bit,
against the one the build machine computed.

```
node run.mjs
```

builds the library (`asterope-ffi` with `--no-default-features --features
bare-metal,panic-halt` for `thumbv7em-none-eabihf`), compiles the firmware
with `arm-none-eabi-gcc` and runs it under QEMU as the Arm MPS2 board with
a Cortex-M7 (AN500).

| File | What it is |
|---|---|
| `main.c` | the application: everything goes through `asterope.h` |
| `startup.c` | vector table, reset, and a console over semihosting |
| `tables.S` | the catalog, the index and the test frames |
| `link.ld` | the board's memory |

What this shows is that the library links into C firmware and gives the
same bits there. It is an emulator: nothing here is a timing, and no
hardware was involved.

In your own firmware, define `ASTEROPE_BARE_METAL` before including
`asterope.h` (it hides the two functions that need an allocator), give
`asterope_tracker_init` a buffer of the size `asterope_tracker_size`
reports, aligned as a `uint64_t`, and keep the catalog and the index bytes
unchanged for as long as the tracker is used.
