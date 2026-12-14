//! Angle observations as a CCSDS Tracking Data Message.
//!
//! The keyword-value notation of CCSDS 503.0-B-2, and of it only what an
//! optical sensor reports: right ascension and declination in the mean
//! equator and equinox of J2000 (`ANGLE_TYPE = RADEC`,
//! `REFERENCE_FRAME = EME2000`) in UTC, with a magnitude where one was
//! measured. A message with another angle type, frame or time system is
//! refused, not converted.

use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use core::fmt;

use crate::time::UtcTime;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TdmError {
    /// The message does not start with `CCSDS_TDM_VERS`.
    NotTdm,
    /// A keyword the message needs is absent.
    MissingKeyword(&'static str),
    /// Line (counted from one) that could not be read.
    BadLine(usize),
    /// A segment in another angle type, frame or time system.
    Unsupported(&'static str),
    /// An angle outside its range, or one of the pair missing.
    BadAngle(usize),
}

impl fmt::Display for TdmError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            TdmError::NotTdm => f.write_str("not a tracking data message"),
            TdmError::MissingKeyword(k) => write!(f, "tracking data message lacks {k}"),
            TdmError::BadLine(n) => write!(f, "tracking data message: line {n} cannot be read"),
            TdmError::Unsupported(k) => write!(f, "tracking data message: unsupported {k}"),
            TdmError::BadAngle(n) => write!(f, "tracking data message: bad angle near line {n}"),
        }
    }
}

/// One direction to an object.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AngleObservation {
    pub time: UtcTime,
    /// Right ascension, degrees, 0 to 360.
    pub ra_deg: f64,
    /// Declination, degrees.
    pub dec_deg: f64,
    /// Apparent magnitude, when measured.
    pub mag: Option<f64>,
}

/// The observations one sensor made of one object.
#[derive(Clone, Debug, PartialEq)]
pub struct TdmSegment {
    /// `PARTICIPANT_1`: the sensor.
    pub sensor: String,
    /// `PARTICIPANT_2`: the object.
    pub object: String,
    pub observations: Vec<AngleObservation>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Tdm {
    pub originator: String,
    pub created: UtcTime,
    pub segments: Vec<TdmSegment>,
}

/// A value fit for one line: no line breaks, no surrounding blanks.
fn plain(text: &str) -> String {
    text.chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect::<String>()
        .trim()
        .to_string()
}

impl Tdm {
    /// The message as text. Angles are written to 1e-9 degrees and times
    /// to the microsecond.
    pub fn text(&self) -> String {
        let mut out = String::new();
        out += "CCSDS_TDM_VERS = 2.0\n";
        out += &format!("CREATION_DATE = {}\n", self.created.text());
        out += &format!("ORIGINATOR = {}\n", plain(&self.originator));
        for segment in &self.segments {
            out += "META_START\nTIME_SYSTEM = UTC\n";
            out += &format!("PARTICIPANT_1 = {}\n", plain(&segment.sensor));
            out += &format!("PARTICIPANT_2 = {}\n", plain(&segment.object));
            out += "MODE = SEQUENTIAL\nPATH = 2,1\nANGLE_TYPE = RADEC\n";
            out += "REFERENCE_FRAME = EME2000\nMETA_STOP\nDATA_START\n";
            for observation in &segment.observations {
                let time = observation.time.text();
                out += &format!("ANGLE_1 = {time} {:.9}\n", observation.ra_deg);
                out += &format!("ANGLE_2 = {time} {:.9}\n", observation.dec_deg);
                if let Some(mag) = observation.mag {
                    out += &format!("MAG = {time} {mag:.3}\n");
                }
            }
            out += "DATA_STOP\n";
        }
        out
    }

    /// Reads a message written by [`Tdm::text`] or by another program in
    /// the same notation. `COMMENT` lines and keywords this reader has no
    /// use for are passed over.
    pub fn parse(text: &str) -> Result<Tdm, TdmError> {
        #[derive(PartialEq)]
        enum Part {
            Header,
            Meta,
            BetweenMetaAndData,
            Data,
        }
        let mut lines = text.lines().enumerate().filter_map(|(index, line)| {
            let line = line.trim();
            (!line.is_empty() && !line.starts_with("COMMENT")).then_some((index + 1, line))
        });
        let split = |number: usize, line: &'_ str| -> Result<(String, String), TdmError> {
            let (key, value) = line.split_once('=').ok_or(TdmError::BadLine(number))?;
            Ok((key.trim().to_string(), value.trim().to_string()))
        };
        let (number, first) = lines.next().ok_or(TdmError::NotTdm)?;
        if split(number, first).map(|(key, _)| key) != Ok("CCSDS_TDM_VERS".to_string()) {
            return Err(TdmError::NotTdm);
        }

        let (mut originator, mut created) = (None, None);
        let mut segments: Vec<TdmSegment> = Vec::new();
        let mut part = Part::Header;
        let (mut sensor, mut object) = (None, None);
        let (mut angle_type, mut frame, mut system) = (None, None, None);
        // The right ascension waiting for its declination.
        let mut pending: Option<(String, f64)> = None;
        for (number, line) in lines {
            match (line, &part) {
                ("META_START", Part::Header) => {
                    part = Part::Meta;
                    (sensor, object) = (None, None);
                    (angle_type, frame, system) = (None, None, None);
                    continue;
                }
                ("META_STOP", Part::Meta) => {
                    if system.as_deref() != Some("UTC") {
                        return Err(TdmError::Unsupported("TIME_SYSTEM"));
                    }
                    if angle_type.as_deref() != Some("RADEC") {
                        return Err(TdmError::Unsupported("ANGLE_TYPE"));
                    }
                    if frame.as_deref() != Some("EME2000") {
                        return Err(TdmError::Unsupported("REFERENCE_FRAME"));
                    }
                    segments.push(TdmSegment {
                        sensor: sensor
                            .take()
                            .ok_or(TdmError::MissingKeyword("PARTICIPANT_1"))?,
                        object: object
                            .take()
                            .ok_or(TdmError::MissingKeyword("PARTICIPANT_2"))?,
                        observations: Vec::new(),
                    });
                    part = Part::BetweenMetaAndData;
                    continue;
                }
                ("DATA_START", Part::BetweenMetaAndData) => {
                    part = Part::Data;
                    continue;
                }
                ("DATA_STOP", Part::Data) if pending.is_none() => {
                    part = Part::Header;
                    continue;
                }
                _ => {}
            }
            let (key, value) = split(number, line)?;
            match part {
                Part::Header => match key.as_str() {
                    "ORIGINATOR" => originator = Some(value),
                    "CREATION_DATE" => {
                        created = Some(UtcTime::parse(&value).ok_or(TdmError::BadLine(number))?);
                    }
                    _ => {}
                },
                Part::Meta => match key.as_str() {
                    "TIME_SYSTEM" => system = Some(value),
                    "PARTICIPANT_1" => sensor = Some(value),
                    "PARTICIPANT_2" => object = Some(value),
                    "ANGLE_TYPE" => angle_type = Some(value),
                    "REFERENCE_FRAME" => frame = Some(value),
                    _ => {}
                },
                Part::BetweenMetaAndData => return Err(TdmError::BadLine(number)),
                Part::Data => {
                    let (stamp, number_text) = value
                        .split_once(char::is_whitespace)
                        .ok_or(TdmError::BadLine(number))?;
                    let time = UtcTime::parse(stamp).ok_or(TdmError::BadLine(number))?;
                    let measured: f64 = number_text
                        .trim()
                        .parse()
                        .ok()
                        .filter(|v: &f64| v.is_finite())
                        .ok_or(TdmError::BadLine(number))?;
                    let list = &mut segments
                        .last_mut()
                        .ok_or(TdmError::BadLine(number))?
                        .observations;
                    match key.as_str() {
                        "ANGLE_1" => {
                            if pending.is_some() || !(-180.0..360.0).contains(&measured) {
                                return Err(TdmError::BadAngle(number));
                            }
                            pending = Some((stamp.to_string(), measured));
                        }
                        "ANGLE_2" => {
                            let (first_stamp, ra) =
                                pending.take().ok_or(TdmError::BadAngle(number))?;
                            if first_stamp != stamp || !(-90.0..=90.0).contains(&measured) {
                                return Err(TdmError::BadAngle(number));
                            }
                            list.push(AngleObservation {
                                time,
                                ra_deg: if ra < 0.0 { ra + 360.0 } else { ra },
                                dec_deg: measured,
                                mag: None,
                            });
                        }
                        "MAG" => {
                            let last = list.last_mut().ok_or(TdmError::BadLine(number))?;
                            if last.time != time || pending.is_some() {
                                return Err(TdmError::BadLine(number));
                            }
                            last.mag = Some(measured);
                        }
                        // Other data types belong to other sensors.
                        _ => {}
                    }
                }
            }
        }
        if part != Part::Header || pending.is_some() {
            return Err(TdmError::MissingKeyword("DATA_STOP"));
        }
        Ok(Tdm {
            originator: originator.ok_or(TdmError::MissingKeyword("ORIGINATOR"))?,
            created: created.ok_or(TdmError::MissingKeyword("CREATION_DATE"))?,
            segments,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn message() -> Tdm {
        let at = |second: f64| UtcTime::new(2026, 3, 9, 21, 4, second).unwrap();
        Tdm {
            originator: "ASTEROPE".into(),
            created: UtcTime::new(2026, 3, 9, 22, 0, 0.0).unwrap(),
            segments: alloc::vec![
                TdmSegment {
                    sensor: "HEAD-1".into(),
                    object: "2026-031A".into(),
                    observations: alloc::vec![
                        AngleObservation {
                            time: at(5.25),
                            ra_deg: 359.999_999_123,
                            dec_deg: -89.123_456_789,
                            mag: Some(7.412),
                        },
                        AngleObservation {
                            time: at(6.25),
                            ra_deg: 0.000_000_5,
                            dec_deg: 12.5,
                            mag: None,
                        },
                    ],
                },
                TdmSegment {
                    sensor: "HEAD-1".into(),
                    object: "UNKNOWN 3".into(),
                    observations: Vec::new(),
                },
            ],
        }
    }

    #[test]
    fn a_message_reads_back_field_by_field() {
        let written = message();
        let text = written.text();
        let read = Tdm::parse(&text).unwrap();
        assert_eq!(read.originator, written.originator);
        assert_eq!(read.created, written.created);
        assert_eq!(read.segments.len(), 2);
        for (a, b) in read.segments.iter().zip(&written.segments) {
            assert_eq!((&a.sensor, &a.object), (&b.sensor, &b.object));
            assert_eq!(a.observations.len(), b.observations.len());
            for (x, y) in a.observations.iter().zip(&b.observations) {
                assert_eq!(x.time, y.time);
                // 0.001 arcseconds is 2.8e-7 degrees.
                assert!((x.ra_deg - y.ra_deg).abs() < 1.0e-9);
                assert!((x.dec_deg - y.dec_deg).abs() < 1.0e-9);
                assert_eq!(x.mag.is_some(), y.mag.is_some());
                if let (Some(m), Some(n)) = (x.mag, y.mag) {
                    assert!((m - n).abs() < 1.0e-3);
                }
            }
        }
        // And what was read writes the same text again.
        assert_eq!(read.text(), text);
    }

    #[test]
    fn other_kinds_of_message_are_refused() {
        let text = message().text();
        for (from, to, error) in [
            (
                "ANGLE_TYPE = RADEC",
                "ANGLE_TYPE = AZEL",
                TdmError::Unsupported("ANGLE_TYPE"),
            ),
            (
                "REFERENCE_FRAME = EME2000",
                "REFERENCE_FRAME = ICRF",
                TdmError::Unsupported("REFERENCE_FRAME"),
            ),
            (
                "TIME_SYSTEM = UTC",
                "TIME_SYSTEM = TAI",
                TdmError::Unsupported("TIME_SYSTEM"),
            ),
            ("CCSDS_TDM_VERS", "CCSDS_OEM_VERS", TdmError::NotTdm),
            (
                "ORIGINATOR = ASTEROPE\n",
                "",
                TdmError::MissingKeyword("ORIGINATOR"),
            ),
        ] {
            assert_eq!(Tdm::parse(&text.replace(from, to)), Err(error), "{to}");
        }
        assert!(Tdm::parse(&text.replace("12.500000000", "92.5")).is_err());
        assert!(Tdm::parse(&text.replace("DATA_STOP\n", "")).is_err());
        assert!(Tdm::parse("").is_err());
    }

    #[test]
    fn comments_and_foreign_keywords_are_passed_over() {
        let text = message()
            .text()
            .replace("META_START\n", "META_START\nCOMMENT taken through cloud\n")
            .replace("PATH = 2,1\n", "PATH = 2,1\nTIMETAG_REF = RECEIVE\n")
            .replace(
                "DATA_STOP\n",
                "DOPPLER_INSTANTANEOUS = 2026-03-09T21:04:06.25 1.5\nDATA_STOP\n",
            );
        assert_eq!(
            Tdm::parse(&text).unwrap(),
            Tdm::parse(&message().text()).unwrap()
        );
    }

    #[test]
    fn broken_text_is_refused_without_a_panic() {
        let text = message().text();
        let bytes = text.as_bytes();
        let mut state = 12_345u32;
        let mut accepted = 0;
        for _ in 0..20_000 {
            let mut changed = bytes.to_vec();
            for _ in 0..3 {
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                let at = (state >> 8) as usize % changed.len();
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                changed[at] = b" =\n0-9.TZ:A"[(state >> 8) as usize % 11];
            }
            if let Ok(text) = core::str::from_utf8(&changed) {
                accepted += usize::from(Tdm::parse(text).is_ok());
            }
        }
        // Many changes fall on digits and leave a message that still reads.
        assert!(accepted < 20_000);
    }
}
