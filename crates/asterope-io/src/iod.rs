//! Angle observations in the IOD format.
//!
//! The 80-column lines of G. D. Lewis's Interactive Orbit Determination
//! format (version 0, 1998, clarified 2002), which visual and video
//! observers of satellites exchange. Written here: right ascension and
//! declination in the equinox of 2000 as `HHMMmmm+DDdddd` (angle format 3),
//! the finest the format has, 0.001 minutes of time and 0.0001 degrees.
//! Read here: the four right ascension and declination formats, in the
//! equinox of 2000. Azimuth and elevation, and positions in another
//! equinox, are refused.
//!
//! The format has a four-digit station number for a site on the ground. It
//! has no place for the position of an observer in orbit, so a line from a
//! spacecraft says where the object was seen and not from where.

use alloc::format;
use alloc::string::String;
use core::fmt;

use crate::time::UtcTime;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IodError {
    /// The line is shorter than a position needs or has bytes outside ASCII.
    TooShort,
    /// The named field cannot be read.
    BadField(&'static str),
    /// Azimuth and elevation, or an equinox other than 2000.
    Unsupported(&'static str),
}

impl fmt::Display for IodError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            IodError::TooShort => f.write_str("IOD line is too short"),
            IodError::BadField(name) => write!(f, "IOD line: {name} cannot be read"),
            IodError::Unsupported(name) => write!(f, "IOD line: unsupported {name}"),
        }
    }
}

/// One line.
#[derive(Clone, Debug, PartialEq)]
pub struct IodObservation {
    /// Catalog number, up to five digits; zero when unknown.
    pub object: u32,
    /// International designation as the format holds it: two digits of the
    /// year, then launch number and piece (`98 123A`); blank when unknown.
    pub designation: String,
    /// Station number, up to four digits.
    pub station: u16,
    /// Sky condition code: one of E, G, F, P, B, T.
    pub conditions: char,
    pub time: UtcTime,
    /// One-sigma uncertainty of the time, seconds; written as one digit and
    /// a power of ten.
    pub time_sigma: f64,
    /// Right ascension, degrees, equinox of 2000.
    pub ra_deg: f64,
    pub dec_deg: f64,
    /// One-sigma uncertainty of the position, degrees; written as one
    /// digit and a power of ten.
    pub position_sigma_deg: f64,
    /// Visual magnitude, to a tenth.
    pub mag: Option<f64>,
}

/// A value as the format's `MX`: `M * 10^(X - 8)`, the nearest such value
/// not below it where there is one.
fn mantissa_exponent(value: f64) -> (u8, u8) {
    let mut best = (9u8, 9u8);
    if !(value > 0.0) {
        return (1, 0);
    }
    for exponent in 0..=9u8 {
        let unit = pow10(i32::from(exponent) - 8);
        for mantissa in 1..=9u8 {
            if f64::from(mantissa) * unit >= value * (1.0 - 1.0e-9) {
                return (mantissa, exponent);
            }
        }
        best = (9, exponent);
    }
    best
}

fn pow10(power: i32) -> f64 {
    let mut value = 1.0;
    for _ in 0..power.unsigned_abs() {
        value *= 10.0;
    }
    if power < 0 {
        1.0 / value
    } else {
        value
    }
}

fn digits(text: &str) -> Option<u32> {
    if text.is_empty() || !text.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    text.parse().ok()
}

/// Digits in which blanks stand for digits that were not reported.
fn padded(text: &str) -> Option<u32> {
    let trimmed = text.trim_end();
    if trimmed.is_empty() || trimmed.contains(' ') {
        return None;
    }
    let mut value = digits(trimmed)?;
    for _ in trimmed.len()..text.len() {
        value = value.checked_mul(10)?;
    }
    Some(value)
}

fn uncertainty(text: &str) -> Option<f64> {
    let bytes = text.as_bytes();
    let (m, x) = (bytes.first()?, bytes.get(1)?);
    if !m.is_ascii_digit() || !x.is_ascii_digit() {
        return None;
    }
    Some(f64::from(m - b'0') * pow10(i32::from(x - b'0') - 8))
}

impl IodObservation {
    /// The line, 80 columns wide. Values the format cannot hold are cut to
    /// what it can: the time to the millisecond, the right ascension to
    /// 0.001 minutes of time, the declination to 0.0001 degrees, the
    /// magnitude to a tenth.
    pub fn line(&self) -> String {
        let t = &self.time;
        let millis =
            ((t.second * 1000.0 + 0.5) as u32).min(if t.second < 60.0 { 59_999 } else { 60_999 });
        let (time_m, time_x) = mantissa_exponent(self.time_sigma);
        let (position_m, position_x) = mantissa_exponent(self.position_sigma_deg);

        // Right ascension in hours, minutes and thousandths of a minute.
        // Into 0 to 360 without the library's remainder, which `core` lacks.
        let turns = (self.ra_deg / 360.0) as i64;
        let mut ra = self.ra_deg - 360.0 * turns as f64;
        if ra < 0.0 {
            ra += 360.0;
        }
        let thousandths = ((ra / 15.0 * 60_000.0 + 0.5) as u32) % (24 * 60_000);
        let (hours, minutes, fraction) = (
            thousandths / 60_000,
            thousandths / 1000 % 60,
            thousandths % 1000,
        );
        let dec = self.dec_deg.clamp(-90.0, 90.0);
        let ten_thousandths = (dec.abs() * 10_000.0 + 0.5) as u32;
        let sign = if dec < 0.0 && ten_thousandths > 0 {
            '-'
        } else {
            '+'
        };

        let conditions = if "EGFPBT".contains(self.conditions) {
            self.conditions
        } else {
            'G'
        };
        let designation: String = self
            .designation
            .chars()
            .filter(char::is_ascii)
            .chain(core::iter::repeat(' '))
            .take(9)
            .collect();
        let mut line = format!(
            "{:05} {designation} {:04} {conditions} {:04}{:02}{:02}{:02}{:02}{:02}{:03} {time_m}{time_x} 35 {hours:02}{minutes:02}{fraction:03}{sign}{:02}{:04} {position_m}{position_x}",
            self.object % 100_000,
            self.station % 10_000,
            t.year,
            t.month,
            t.day,
            t.hour,
            t.minute,
            millis / 1000,
            millis % 1000,
            ten_thousandths / 10_000,
            ten_thousandths % 10_000,
        );
        if let Some(mag) = self.mag.filter(|m| m.is_finite()) {
            let tenths = ((mag.abs() * 10.0 + 0.5) as u32).min(999);
            let sign = if mag < 0.0 && tenths > 0 { '-' } else { '+' };
            line += &format!(" S{sign}{tenths:03}");
        }
        format!("{line:<80}")
    }

    /// Reads a line that reports a position. Lines without one (a station
    /// that was clouded out) give `BadField`.
    pub fn parse(line: &str) -> Result<IodObservation, IodError> {
        if !line.is_ascii() || line.len() < 64 {
            return Err(IodError::TooShort);
        }
        let part = |from: usize, to: usize, name: &'static str| {
            line.get(from - 1..to).ok_or(IodError::BadField(name))
        };
        let number = |from: usize, to: usize, name: &'static str| {
            part(from, to, name).and_then(|text| padded(text).ok_or(IodError::BadField(name)))
        };

        let object = digits(part(1, 5, "object number")?.trim()).unwrap_or(0);
        let designation = part(7, 15, "designation")?.trim_end();
        let station = number(17, 20, "station")?;
        let conditions = part(22, 22, "conditions")?
            .chars()
            .next()
            .filter(|c| "EGFPBT".contains(*c))
            .ok_or(IodError::BadField("conditions"))?;

        let year = number(24, 27, "date")?;
        let month = number(28, 29, "date")?;
        let day = number(30, 31, "date")?;
        let hour = number(32, 33, "time")?;
        let minute = number(34, 35, "time")?;
        let millis = number(36, 40, "time")?;
        let narrow = |value: u32| u8::try_from(value).map_err(|_| IodError::BadField("time"));
        let time = UtcTime::new(
            year as i32,
            narrow(month)?,
            narrow(day)?,
            narrow(hour)?,
            narrow(minute)?,
            f64::from(millis) / 1000.0,
        )
        .ok_or(IodError::BadField("time"))?;
        let time_sigma = uncertainty(part(42, 43, "time uncertainty")?)
            .ok_or(IodError::BadField("time uncertainty"))?;

        let format_code = part(45, 45, "angle format")?;
        match part(46, 46, "epoch")? {
            "5" => {}
            _ => return Err(IodError::Unsupported("equinox")),
        }
        let ra_field = part(48, 54, "right ascension")?;
        // Digits after the first two may be left blank when not reported.
        let reported = |text: &str| {
            if text.trim().is_empty() {
                Some(0)
            } else {
                padded(text)
            }
        };
        let ra_part = |from: usize, to: usize| {
            ra_field
                .get(from..to)
                .and_then(if from == 0 { padded } else { reported })
                .ok_or(IodError::BadField("right ascension"))
        };
        let dec_field = part(56, 61, "declination")?;
        let dec_part = |from: usize, to: usize| {
            dec_field
                .get(from..to)
                .and_then(if from == 0 { padded } else { reported })
                .ok_or(IodError::BadField("declination"))
        };
        let hours = f64::from(ra_part(0, 2)?);
        let ra_minutes = match format_code {
            // HHMMSSs
            "1" | "7" => f64::from(ra_part(2, 4)?) + f64::from(ra_part(4, 7)?) / 600.0,
            // HHMMmmm
            "2" | "3" => f64::from(ra_part(2, 4)?) + f64::from(ra_part(4, 7)?) / 1000.0,
            "4" | "5" | "6" => return Err(IodError::Unsupported("azimuth and elevation")),
            _ => return Err(IodError::BadField("angle format")),
        };
        let degrees = f64::from(dec_part(0, 2)?);
        let (dec, unit) = match format_code {
            // DDMMSS, uncertainty in seconds of arc
            "1" => (
                degrees + f64::from(dec_part(2, 4)?) / 60.0 + f64::from(dec_part(4, 6)?) / 3600.0,
                1.0 / 3600.0,
            ),
            // DDMMmm, uncertainty in minutes of arc
            "2" => (degrees + f64::from(dec_part(2, 6)?) / 6000.0, 1.0 / 60.0),
            // DDdddd, uncertainty in degrees
            _ => (degrees + f64::from(dec_part(2, 6)?) / 10_000.0, 1.0),
        };
        let dec = match part(55, 55, "declination")? {
            "+" => dec,
            "-" => -dec,
            _ => return Err(IodError::BadField("declination")),
        };
        let ra = (hours + ra_minutes / 60.0) * 15.0;
        if !(0.0..360.0).contains(&ra) || !(-90.0..=90.0).contains(&dec) {
            return Err(IodError::BadField("position"));
        }
        let position_sigma_deg = uncertainty(part(63, 64, "position uncertainty")?)
            .ok_or(IodError::BadField("position uncertainty"))?
            * unit;

        // The magnitude, when the line goes that far.
        let mag = match line.get(66..70) {
            Some(text) if !text.trim().is_empty() => {
                let sign = match text.get(..1) {
                    Some("+") => 1.0,
                    Some("-") => -1.0,
                    _ => return Err(IodError::BadField("magnitude")),
                };
                let tenths = text
                    .get(1..)
                    .and_then(padded)
                    .ok_or(IodError::BadField("magnitude"))?;
                Some(sign * f64::from(tenths) / 10.0)
            }
            _ => None,
        };
        Ok(IodObservation {
            object,
            designation: designation.into(),
            station: station as u16,
            conditions,
            time,
            time_sigma,
            ra_deg: ra,
            dec_deg: dec,
            position_sigma_deg,
            mag,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn observation() -> IodObservation {
        IodObservation {
            object: 25544,
            designation: "98 067A".into(),
            station: 4171,
            conditions: 'G',
            time: UtcTime::new(2026, 3, 9, 21, 4, 5.25).unwrap(),
            time_sigma: 0.01,
            ra_deg: 208.428_441,
            dec_deg: -1.476_776,
            position_sigma_deg: 0.002,
            mag: Some(3.42),
        }
    }

    #[test]
    fn a_line_is_laid_out_as_the_format_says() {
        let line = observation().line();
        assert_eq!(line.len(), 80);
        //          1         2         3         4         5         6         7
        // 1234567890123456789012345678901234567890123456789012345678901234567890
        assert_eq!(
            line.trim_end(),
            "25544 98 067A   4171 G 20260309210405250 16 35 1353714-014768 25 S+034"
        );
    }

    #[test]
    fn a_line_reads_back_to_what_the_format_holds() {
        let written = observation();
        let read = IodObservation::parse(&written.line()).unwrap();
        assert_eq!(read.object, written.object);
        assert_eq!(read.designation, written.designation);
        assert_eq!(read.station, written.station);
        assert_eq!(read.conditions, written.conditions);
        assert_eq!(read.time, written.time);
        assert!((read.time_sigma - 0.01).abs() < 1e-15);
        // 0.001 minutes of time is 0.00025 degrees; half of it is the most
        // a written value is off.
        assert!((read.ra_deg - written.ra_deg).abs() <= 0.000_125 + 1e-12);
        assert!((read.dec_deg - written.dec_deg).abs() <= 0.000_05 + 1e-12);
        assert!((read.position_sigma_deg - 0.002).abs() < 1e-15);
        assert_eq!(read.mag, Some(3.4));
        // What was read is written as the same line again.
        assert_eq!(read.line(), written.line());
    }

    /// The examples of the format's own description.
    #[test]
    fn the_examples_of_the_description_are_read() {
        let first = "12345 98 123A   2007 G 20081122112233444 56 14 1122334+112233 39 S";
        // Equinox of 1950: refused, not precessed.
        assert_eq!(
            IodObservation::parse(first),
            Err(IodError::Unsupported("equinox"))
        );
        let j2000 = first.replace(" 14 ", " 15 ");
        let read = IodObservation::parse(&j2000).unwrap();
        assert_eq!((read.object, read.station), (12345, 2007));
        assert_eq!(read.designation, "98 123A");
        assert_eq!(
            read.time,
            UtcTime::new(2008, 11, 22, 11, 22, 33.444).unwrap()
        );
        assert!((read.time_sigma - 0.05).abs() < 1e-15);
        // 11h 22m 33.4s and +11d 22' 33".
        assert!((read.ra_deg - (11.0 + 22.0 / 60.0 + 33.4 / 3600.0) * 15.0).abs() < 1e-9);
        assert!((read.dec_deg - (11.0 + 22.0 / 60.0 + 33.0 / 3600.0)).abs() < 1e-9);
        // 3 * 10^(9 - 8) seconds of arc.
        assert!((read.position_sigma_deg - 30.0 / 3600.0).abs() < 1e-12);
        assert_eq!(read.mag, None);

        // Digits that were not reported are blank: HHMM and DDMM only.
        let coarse = "12345 98 123A   2007 F 2008112211223344  56 25 1122   +1122   28 R+05  1";
        let read = IodObservation::parse(coarse).unwrap();
        assert!((read.ra_deg - (11.0 + 22.0 / 60.0) * 15.0).abs() < 1e-9);
        assert!((read.dec_deg - (11.0 + 22.0 / 60.0)).abs() < 1e-9);
        assert!((read.time.second - 33.44).abs() < 1e-9);
        assert_eq!(read.mag, Some(5.0));
        // 2 * 10^0 minutes of arc.
        assert!((read.position_sigma_deg - 2.0 / 60.0).abs() < 1e-12);

        let azimuth = "12345 98 123A   2007 G 20081122112233444 56 4  1122334+112233 39 S";
        assert!(IodObservation::parse(azimuth).is_err());
        let clouded = "                2007 C 200811231130";
        assert_eq!(IodObservation::parse(clouded), Err(IodError::TooShort));
    }

    #[test]
    fn uncertainties_are_written_as_one_digit_and_a_power() {
        assert_eq!(mantissa_exponent(0.001), (1, 5));
        assert_eq!(mantissa_exponent(0.05), (5, 6));
        assert_eq!(mantissa_exponent(0.9), (9, 7));
        assert_eq!(mantissa_exponent(20.0), (2, 9));
        assert_eq!(mantissa_exponent(0.0123), (2, 6));
        assert_eq!(mantissa_exponent(500.0), (9, 9));
        assert_eq!(mantissa_exponent(0.0), (1, 0));
    }

    #[test]
    fn broken_lines_are_refused_without_a_panic() {
        let line = observation().line();
        let mut state = 99u32;
        for _ in 0..20_000 {
            let mut changed = line.clone().into_bytes();
            for _ in 0..2 {
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let at = (state >> 8) as usize % changed.len();
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                changed[at] = b" +-09A5\xff"[(state >> 8) as usize % 8];
            }
            if let Ok(text) = core::str::from_utf8(&changed) {
                let _ = IodObservation::parse(text);
            }
            let cut = (state >> 4) as usize % 81;
            let _ = IodObservation::parse(&line[..cut]);
        }
    }
}
