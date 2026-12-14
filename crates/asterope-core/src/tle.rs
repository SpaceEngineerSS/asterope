//! Two-line element sets.
//!
//! The format is that of NORAD's Spacetrack Report No. 3 as CelesTrak
//! documents it. Both lines must carry their checksum (column 69) and it
//! must agree: a set that fails it is refused, not repaired.

use crate::error::AsteropeError;
use crate::math::{floor, DEG, TAU};

const MINUTES_PER_DAY: f64 = 1440.0;

/// Mean elements of one object, in the units the SGP4 model works in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tle {
    /// Catalog number; five characters, the first of which may be a letter
    /// (the "Alpha-5" scheme) for numbers from 100 000.
    pub catalog_number: u32,
    /// Epoch as a Julian date, UTC.
    pub epoch_jd: f64,
    /// Drag term, inverse Earth radii.
    pub bstar: f64,
    /// Radians.
    pub inclination: f64,
    /// Right ascension of the ascending node, radians.
    pub node: f64,
    pub eccentricity: f64,
    /// Argument of perigee, radians.
    pub perigee: f64,
    /// Radians.
    pub mean_anomaly: f64,
    /// Radians per minute, Kozai's mean motion as the set gives it.
    pub mean_motion: f64,
}

fn checksum(line: &[u8]) -> Option<u8> {
    let mut sum = 0u32;
    for byte in line.get(..68)? {
        sum += match byte {
            b'0'..=b'9' => u32::from(byte - b'0'),
            b'-' => 1,
            _ => 0,
        };
    }
    Some((sum % 10) as u8)
}

fn field(line: &[u8], from: usize, to: usize) -> Result<&str, AsteropeError> {
    line.get(from..to)
        .and_then(|bytes| core::str::from_utf8(bytes).ok())
        .map(str::trim)
        .ok_or(AsteropeError::TleMalformed)
}

fn number(line: &[u8], from: usize, to: usize) -> Result<f64, AsteropeError> {
    let text = field(line, from, to)?;
    let plain = text
        .bytes()
        .all(|b| b.is_ascii_digit() || matches!(b, b'.' | b'-' | b'+'));
    let value: f64 = if plain {
        text.parse().map_err(|_| AsteropeError::TleMalformed)?
    } else {
        return Err(AsteropeError::TleMalformed);
    };
    if value.is_finite() {
        Ok(value)
    } else {
        Err(AsteropeError::TleMalformed)
    }
}

fn digits(text: &str) -> Result<u32, AsteropeError> {
    if text.is_empty() || !text.bytes().all(|b| b.is_ascii_digit()) {
        return Err(AsteropeError::TleMalformed);
    }
    text.parse().map_err(|_| AsteropeError::TleMalformed)
}

/// A field with an implied decimal point and a one-digit power of ten,
/// such as ` 28098-4` for 0.28098e-4.
fn implied(line: &[u8], from: usize, to: usize) -> Result<f64, AsteropeError> {
    let text = field(line, from, to)?;
    let (negative, rest) = match text.as_bytes().first() {
        Some(b'-') => (true, text.get(1..)),
        Some(b'+') => (false, text.get(1..)),
        _ => (false, Some(text)),
    };
    let rest = rest.ok_or(AsteropeError::TleMalformed)?;
    let split = rest
        .bytes()
        .position(|b| b == b'-' || b == b'+')
        .ok_or(AsteropeError::TleMalformed)?;
    let (mantissa, exponent) = rest.split_at(split);
    let exponent_negative = exponent.starts_with('-');
    let power = digits(exponent.get(1..).ok_or(AsteropeError::TleMalformed)?)?;
    if power > 9 || mantissa.len() > 9 {
        return Err(AsteropeError::TleMalformed);
    }
    let mut value = f64::from(digits(mantissa)?);
    for _ in 0..mantissa.len() {
        value /= 10.0;
    }
    for _ in 0..power {
        if exponent_negative {
            value /= 10.0;
        } else {
            value *= 10.0;
        }
    }
    Ok(if negative { -value } else { value })
}

fn catalog_number(line: &[u8]) -> Result<u32, AsteropeError> {
    let text = field(line, 2, 7)?;
    let first = *text.as_bytes().first().ok_or(AsteropeError::TleMalformed)?;
    if first.is_ascii_digit() {
        return digits(text);
    }
    // Alpha-5: A is 10, and I and O are left out.
    let lead = match first {
        b'A'..=b'H' => u32::from(first - b'A') + 10,
        b'J'..=b'N' => u32::from(first - b'J') + 18,
        b'P'..=b'Z' => u32::from(first - b'P') + 23,
        _ => return Err(AsteropeError::TleMalformed),
    };
    let rest = text.get(1..).ok_or(AsteropeError::TleMalformed)?;
    if rest.len() != 4 {
        return Err(AsteropeError::TleMalformed);
    }
    Ok(lead * 10_000 + digits(rest)?)
}

fn checked(line: &str, lead: u8) -> Result<&[u8], AsteropeError> {
    let bytes = line.as_bytes();
    let bytes = bytes.get(..69).ok_or(AsteropeError::TleMalformed)?;
    if bytes.first() != Some(&lead) || bytes.get(1) != Some(&b' ') || !bytes.is_ascii() {
        return Err(AsteropeError::TleMalformed);
    }
    let stated = match bytes.get(68) {
        Some(digit @ b'0'..=b'9') => digit - b'0',
        _ => return Err(AsteropeError::TleMalformed),
    };
    if checksum(bytes) != Some(stated) {
        return Err(AsteropeError::TleChecksumMismatch);
    }
    Ok(bytes)
}

impl Tle {
    /// Reads the two lines of a set. Anything after column 69 is ignored.
    /// Fails with `TleMalformed` when a field cannot be read or the lines
    /// name different objects, and with `TleChecksumMismatch` when a line
    /// does not add up to its last digit.
    pub fn parse(line1: &str, line2: &str) -> Result<Tle, AsteropeError> {
        let one = checked(line1, b'1')?;
        let two = checked(line2, b'2')?;
        let catalog = catalog_number(one)?;
        if catalog_number(two)? != catalog {
            return Err(AsteropeError::TleMalformed);
        }

        let two_digit_year = digits(field(one, 18, 20)?)?;
        // Sputnik flew in 1957; the two digits wrap there.
        let year = if two_digit_year < 57 {
            2000 + two_digit_year
        } else {
            1900 + two_digit_year
        };
        let day = number(one, 20, 32)?;
        if !(1.0..367.0).contains(&day) {
            return Err(AsteropeError::TleMalformed);
        }
        // Julian date of day zero of the year (31 December of the one
        // before), valid from 1901 to 2099.
        let y = f64::from(year);
        let year_start = 367.0 * y - floor(7.0 * y / 4.0) + 30.0 + 1_721_013.5;

        let inclination = number(two, 8, 16)?;
        let node = number(two, 17, 25)?;
        let eccentricity = f64::from(digits(field(two, 26, 33)?)?) * 1e-7;
        let perigee = number(two, 34, 42)?;
        let mean_anomaly = number(two, 43, 51)?;
        let revolutions_per_day = number(two, 52, 63)?;
        let in_range = (0.0..=180.0).contains(&inclination)
            && (0.0..=360.0).contains(&node)
            && (0.0..=360.0).contains(&perigee)
            && (0.0..=360.0).contains(&mean_anomaly)
            && revolutions_per_day > 0.0;
        if !in_range {
            return Err(AsteropeError::TleMalformed);
        }
        Ok(Tle {
            catalog_number: catalog,
            epoch_jd: year_start + day,
            bstar: implied(one, 53, 61)?,
            inclination: inclination * DEG,
            node: node * DEG,
            eccentricity,
            perigee: perigee * DEG,
            mean_anomaly: mean_anomaly * DEG,
            mean_motion: revolutions_per_day * TAU / MINUTES_PER_DAY,
        })
    }

    /// Minutes for one revolution at the stated mean motion.
    pub fn period_minutes(&self) -> f64 {
        TAU / self.mean_motion
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LINE1: &str = "1 25544U 98067A   08264.51782528 -.00002182  00000-0 -11606-4 0  2927";
    const LINE2: &str = "2 25544  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563537";

    #[test]
    fn a_set_is_read_field_by_field() {
        let tle = Tle::parse(LINE1, LINE2).unwrap();
        assert_eq!(tle.catalog_number, 25544);
        assert!((tle.bstar + 0.11606e-4).abs() < 1e-18);
        assert!((tle.inclination / DEG - 51.6416).abs() < 1e-12);
        assert!((tle.node / DEG - 247.4627).abs() < 1e-12);
        assert!((tle.eccentricity - 0.0006703).abs() < 1e-15);
        assert!((tle.perigee / DEG - 130.5360).abs() < 1e-12);
        assert!((tle.mean_anomaly / DEG - 325.0288).abs() < 1e-12);
        assert!((tle.mean_motion * MINUTES_PER_DAY / TAU - 15.72125391).abs() < 1e-12);
        // 2008 day 264.51782528 is 20 September 2008, 12:25:40 UTC.
        assert!((tle.epoch_jd - 2_454_730.017_825_28).abs() < 1e-8);
        assert!((tle.period_minutes() - 91.596).abs() < 1e-3);
    }

    #[test]
    fn a_line_that_does_not_add_up_is_refused() {
        let wrong = LINE1.replace("2927", "2928");
        assert_eq!(
            Tle::parse(&wrong, LINE2),
            Err(AsteropeError::TleChecksumMismatch)
        );
        let swapped = LINE2.replace("51.6416", "51.6461");
        assert!(Tle::parse(LINE1, &swapped).is_ok());
        let changed = LINE2.replace("51.6416", "51.6417");
        assert_eq!(
            Tle::parse(LINE1, &changed),
            Err(AsteropeError::TleChecksumMismatch)
        );
    }

    #[test]
    fn broken_lines_are_refused_without_a_panic() {
        assert_eq!(Tle::parse("", ""), Err(AsteropeError::TleMalformed));
        assert_eq!(Tle::parse(LINE2, LINE1), Err(AsteropeError::TleMalformed));
        assert_eq!(
            Tle::parse(LINE1.get(..60).unwrap(), LINE2),
            Err(AsteropeError::TleMalformed)
        );
        let other = "2 25545  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563538";
        assert_eq!(Tle::parse(LINE1, other), Err(AsteropeError::TleMalformed));
    }

    #[test]
    fn letters_lead_catalog_numbers_past_five_digits() {
        let line = b"1 A0000U";
        assert_eq!(catalog_number(line), Ok(100_000));
        assert_eq!(catalog_number(b"1 J2931U"), Ok(182_931));
        assert_eq!(catalog_number(b"1 Z9999U"), Ok(339_999));
        assert_eq!(
            catalog_number(b"1 I0000U"),
            Err(AsteropeError::TleMalformed)
        );
    }
}
