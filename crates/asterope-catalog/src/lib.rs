//! The star catalog built into Asterope's tools, as the bytes of an `.astc`
//! file: read them with `asterope_core::catalog::Catalog::parse` or, in
//! place, with `CatalogView::parse`.
//!
//! `data/PROVENANCE.md` in the repository states where the stars come from
//! and how the file is rebuilt.

#![no_std]
#![forbid(unsafe_code)]

/// 8 870 stars of the Hipparcos main catalogue to V 6.5 at J2000, brightest
/// first: enough for fields of 8 degrees and wider.
pub const HIP65: &[u8] = include_bytes!("../data/hip65.astc");

/// Names of the built-in catalogs.
pub const NAMES: [&str; 1] = ["hip65"];

/// A built-in catalog by name.
pub fn builtin(name: &str) -> Option<&'static [u8]> {
    match name {
        "hip65" => Some(HIP65),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_name_gives_a_catalog_file() {
        for name in NAMES {
            let bytes = builtin(name).unwrap();
            assert_eq!(&bytes[..4], b"ASTC");
        }
        assert_eq!(builtin("hip99"), None);
        assert_eq!(HIP65.len(), 32 + 8870 * 24);
    }
}
