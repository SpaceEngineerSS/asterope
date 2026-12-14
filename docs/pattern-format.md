# Asterope Patterns (`.astp`), version 1

A table of four-star patterns for the lost-in-space search in narrow
fields. It is laid out to be searched where it lies: nothing is decoded
into memory, and a table in read-only storage is used as it is. All values
are little-endian. The pair index (`.asti`, `docs/index-format.md`) is the
other kind of index; a reader tells them apart by the first four bytes.

```
header | S star records | N slots
```

## Header (96 bytes)

| Offset | Type | Content |
|---|---|---|
| 0 | 4 bytes | `ASTP` |
| 4 | `u16` | version, 1 |
| 6 | `u16` | header length, 96 |
| 8 | `u32` | `S`, number of star records |
| 12 | `u32` | number of patterns stored |
| 16 | `u32` | `N`, number of slots |
| 20 | `u32` | CRC-32 of every byte after the header |
| 24 | `u32` | CRC-32 of the star records of the catalog the table was built from |
| 28 | `u32` | `B`, bins per ratio, 1 to 4 096 |
| 32 | `f64` | largest separation between two stars of a pattern, radians |
| 40 | `f64` | smallest largest separation of a stored pattern, radians |
| 48 | `f64` | smallest separation between two table stars, radians |
| 56 | `f64` | faintest magnitude considered |
| 64 | `u32` | flags; bit 0: star positions in a slot take three bytes |
| 68 | `u32` | stars taken from each circle when the table was built |
| 72 | `f64` | distance between circle centers when it was built, radians |
| 80 | 12 bytes | reserved, zero |
| 92 | `u32` | CRC-32 of the header with this field taken as zero |

The CRC is the one of the catalog format (`docs/catalog-format.md`). A
header whose own check is zero is refused: unlike the two older formats,
no file of this one was ever written without it. A reader also refuses a
table that leaves no slot empty, with unknown flag bits, or
with more stars than its slots can name.

## Star records (`S` x 16 bytes)

| Offset | Type | Content |
|---|---|---|
| 0 | `u32` | position of the star in the catalog |
| 4 | 3 x `f32` | ICRS unit vector at the catalog epoch |

The directions serve only to turn stored patterns away quickly. Whatever
passes is compared again with the catalog's own stars, which carry proper
motion and aberration.

## Slots (`N` x 8 or 12 bytes)

A slot holds the positions of four stars among the star records, as `u16`
each, or as three bytes each when bit 0 of the flags is set (more than
65 534 stars). A slot whose bytes are all `0xFF` is empty.

## Where a pattern lies

The six separations between the four stars are sorted, and the five
smaller ones divided by the largest. Each ratio `r` falls in bin
`min(floor(r * B), B - 1)`. With the bins `b1 .. b5` of the ratios in
ascending order,

```
key   = (((b1 * B + b2) * B + b3) * B + b4) * B + b5      (64 bits, wrapping)
mixed = (key * 0x9E3779B97F4A7C15 mod 2^64) >> 32
home  = mixed mod N
```

The pattern is stored in the first empty slot at or after `home`, going
round at the end. To find it, a reader starts at `home` and reads slots
until an empty one. The slots it passes also hold patterns of other keys
that were pushed along; they are told apart by their geometry, not by a
stored key.

## Which patterns are stored

The table does not hold every four stars that fit a field. The builder

1. takes the catalog stars brightest first and leaves out any star closer
   to a star already taken than the smallest separation of the header;
2. lays circles over the whole sky, as wide as the largest separation,
   their centers on a Fibonacci lattice the stated distance apart;
3. takes from each circle its brightest few stars, and every four of them
   whose largest separation is not below the stated smallest;
4. stores each pattern once, and only the stars some pattern uses.

A reader does not depend on these rules. It depends on the header's three
separations, which the search uses to choose and bound what it looks up.

## Binding to a catalog

The stars are named by their positions in a catalog, so a table is useless
with any other. The header carries the CRC-32 of that catalog's star
records, the value at offset 20 of the `.astc` header, and the solver
refuses a catalog with another (`IndexCatalogMismatch`). Proper motion and
aberration are applied to the catalog on reading and leave the check as it
is.

## Building

```
asterope build-index --patterns data/hip80.astc narrow.astp --fov 4
```

`--stars-per-circle` sets how many stars each circle gives (5). With
`--mag` the catalog is cut first, and `--catalog-out` has to write the cut
catalog, the only one the table then works with.
