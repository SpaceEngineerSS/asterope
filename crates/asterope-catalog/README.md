# asterope-catalog

The star catalog built into [Asterope](https://github.com/SpaceEngineerSS/asterope),
an open-source star tracker: 8 870 stars of the Hipparcos main catalogue to
V 6.5 at J2000, as the bytes of an `.astc` file.

```rust
use asterope_core::catalog::Catalog;

let catalog = Catalog::parse(asterope_catalog::HIP65)?;
assert_eq!(catalog.len(), 8870);
```

The crate is `no_std` and has no dependencies. The format is described in
[`docs/catalog-format.md`](https://github.com/SpaceEngineerSS/asterope/blob/main/docs/catalog-format.md)
and the source of the data in
[`data/PROVENANCE.md`](https://github.com/SpaceEngineerSS/asterope/blob/main/data/PROVENANCE.md).

The Hipparcos Catalogue (ESA 1997, SP-1200) is used with acknowledgement.
