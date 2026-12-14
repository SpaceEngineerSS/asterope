use core::fmt;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum AsteropeError {
    CatalogTruncated,
    CatalogBadMagic,
    CatalogUnsupportedVersion,
    CatalogChecksumMismatch,
    InvalidCamera,
    InvalidFrame,
    InvalidParameter,
    TooFewObservations,
    DegenerateGeometry,
    IndexTooLarge,
    IndexTruncated,
    IndexBadMagic,
    IndexUnsupportedVersion,
    IndexChecksumMismatch,
    IndexCorrupt,
    IndexCatalogMismatch,
    /// The memory lent for a frame is smaller than the frame needs.
    OutOfScratch,
    /// A two-line element set has a field that cannot be read.
    TleMalformed,
    /// A line of a two-line element set does not add up to its check digit.
    TleChecksumMismatch,
    /// The orbit's period is 225 minutes or more, which the near-Earth
    /// model does not cover.
    DeepSpaceUnsupported,
    /// The elements no longer describe an orbit at the time asked for.
    OrbitDecayed,
}

impl fmt::Display for AsteropeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let text = match self {
            AsteropeError::CatalogTruncated => "catalog data is truncated",
            AsteropeError::CatalogBadMagic => "catalog magic bytes do not match",
            AsteropeError::CatalogUnsupportedVersion => "catalog version is not supported",
            AsteropeError::CatalogChecksumMismatch => "catalog checksum mismatch",
            AsteropeError::InvalidCamera => "camera parameters are invalid",
            AsteropeError::InvalidFrame => "frame dimensions do not match the pixel buffer",
            AsteropeError::InvalidParameter => "parameter is out of range",
            AsteropeError::TooFewObservations => "not enough vector observations",
            AsteropeError::DegenerateGeometry => "observation geometry is degenerate",
            AsteropeError::IndexTooLarge => "pair index exceeds the configured limit",
            AsteropeError::IndexTruncated => "index data is truncated",
            AsteropeError::IndexBadMagic => "index magic bytes do not match",
            AsteropeError::IndexUnsupportedVersion => "index version is not supported",
            AsteropeError::IndexChecksumMismatch => "index checksum mismatch",
            AsteropeError::IndexCorrupt => "index header is inconsistent",
            AsteropeError::IndexCatalogMismatch => "index was not built from this catalog",
            AsteropeError::OutOfScratch => "working memory is too small for this frame",
            AsteropeError::TleMalformed => "two-line element set cannot be read",
            AsteropeError::TleChecksumMismatch => "two-line element set checksum mismatch",
            AsteropeError::DeepSpaceUnsupported => {
                "orbits with periods of 225 minutes or more are not supported"
            }
            AsteropeError::OrbitDecayed => "elements describe no orbit at this time",
        };
        f.write_str(text)
    }
}
