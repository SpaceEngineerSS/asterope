//! A calendar date and time of day in UTC, as observation files state it.

use alloc::format;
use alloc::string::String;

/// A UTC instant. The second runs to 61 only on a day with a leap second;
/// no table of them is kept and none is checked.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UtcTime {
    pub year: i32,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: f64,
}

fn days_in(year: i32, month: u8) -> u8 {
    match month {
        4 | 6 | 9 | 11 => 30,
        2 if year % 4 == 0 && (year % 100 != 0 || year % 400 == 0) => 29,
        2 => 28,
        _ => 31,
    }
}

fn whole(text: &str) -> Option<u32> {
    if text.is_empty() || !text.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    text.parse().ok()
}

impl UtcTime {
    /// `None` when a part is out of its range.
    pub fn new(
        year: i32,
        month: u8,
        day: u8,
        hour: u8,
        minute: u8,
        second: f64,
    ) -> Option<UtcTime> {
        let valid = (1..=9999).contains(&year)
            && (1..=12).contains(&month)
            && day >= 1
            && day <= days_in(year, month)
            && hour < 24
            && minute < 60
            && (0.0..61.0).contains(&second);
        valid.then_some(UtcTime {
            year,
            month,
            day,
            hour,
            minute,
            second,
        })
    }

    /// Reads `YYYY-MM-DDThh:mm:ss[.fff...][Z]`.
    pub fn parse(text: &str) -> Option<UtcTime> {
        let text = text.strip_suffix('Z').unwrap_or(text);
        let (date, time) = text.split_once('T')?;
        let mut date = date.split('-');
        let (year, month, day) = (date.next()?, date.next()?, date.next()?);
        let mut time = time.split(':');
        let (hour, minute, second) = (time.next()?, time.next()?, time.next()?);
        if date.next().is_some() || time.next().is_some() || year.len() != 4 {
            return None;
        }
        let seconds_ok = second.bytes().all(|b| b.is_ascii_digit() || b == b'.')
            && second.bytes().next().is_some_and(|b| b.is_ascii_digit());
        if !seconds_ok {
            return None;
        }
        UtcTime::new(
            whole(year)? as i32,
            u8::try_from(whole(month)?).ok()?,
            u8::try_from(whole(day)?).ok()?,
            u8::try_from(whole(hour)?).ok()?,
            u8::try_from(whole(minute)?).ok()?,
            second.parse().ok()?,
        )
    }

    /// `YYYY-MM-DDThh:mm:ss.ffffff`, to the microsecond.
    pub fn text(&self) -> String {
        // Rounded to the microsecond, but never up into a sixtieth second
        // that the instant is not in.
        let most = if self.second < 60.0 {
            59_999_999
        } else {
            60_999_999
        };
        let micros = ((self.second * 1.0e6 + 0.5) as u64).min(most);
        format!(
            "{:04}-{:02}-{:02}T{:02}:{:02}:{:02}.{:06}",
            self.year,
            self.month,
            self.day,
            self.hour,
            self.minute,
            micros / 1_000_000,
            micros % 1_000_000
        )
    }

    /// Julian date, counting the day as 86 400 seconds.
    pub fn julian_date(&self) -> f64 {
        let (y, m) = if self.month <= 2 {
            (i64::from(self.year) - 1, i64::from(self.month) + 12)
        } else {
            (i64::from(self.year), i64::from(self.month))
        };
        let century = y.div_euclid(100);
        let days = (365.25 * (y + 4716) as f64) as i64
            + (30.6001 * (m + 1) as f64) as i64
            + i64::from(self.day)
            + 2
            - century
            + century.div_euclid(4);
        days as f64 - 1524.5
            + (f64::from(self.hour) + (f64::from(self.minute) + self.second / 60.0) / 60.0) / 24.0
    }

    /// The instant of a Julian date in the Gregorian calendar, to about 50
    /// microseconds, which is what a Julian date in double precision holds.
    pub fn from_julian_date(jd: f64) -> Option<UtcTime> {
        if !jd.is_finite() || !(2_299_160.5..5_373_484.5).contains(&jd) {
            return None;
        }
        let shifted = jd + 0.5;
        let whole_days = shifted as i64;
        let fraction = shifted - whole_days as f64;
        let alpha = ((whole_days as f64 - 1_867_216.25) / 36_524.25) as i64;
        let a = whole_days + 1 + alpha - alpha / 4;
        let b = a + 1524;
        let c = ((b as f64 - 122.1) / 365.25) as i64;
        let d = (365.25 * c as f64) as i64;
        let e = ((b - d) as f64 / 30.6001) as i64;
        let day = b - d - (30.6001 * e as f64) as i64;
        let month = if e < 14 { e - 1 } else { e - 13 };
        let year = if month > 2 { c - 4716 } else { c - 4715 };
        let seconds = fraction * 86_400.0;
        let hour = ((seconds / 3600.0) as i64).min(23);
        let minute = (((seconds - 3600.0 * hour as f64) / 60.0) as i64).clamp(0, 59);
        let second =
            (seconds - 3600.0 * hour as f64 - 60.0 * minute as f64).clamp(0.0, 59.999_999_9);
        UtcTime::new(
            i32::try_from(year).ok()?,
            u8::try_from(month).ok()?,
            u8::try_from(day).ok()?,
            hour as u8,
            minute as u8,
            second,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_and_julian_dates_agree() {
        let noon = UtcTime::new(2000, 1, 1, 12, 0, 0.0).unwrap();
        assert_eq!(noon.julian_date(), 2_451_545.0);
        assert_eq!(noon.text(), "2000-01-01T12:00:00.000000");
        let time = UtcTime::parse("2023-04-27T08:50:28.627Z").unwrap();
        assert_eq!(time, UtcTime::new(2023, 4, 27, 8, 50, 28.627).unwrap());
        assert!((time.julian_date() - 2_460_061.868_386_886_6).abs() < 1e-9);
        let back = UtcTime::from_julian_date(time.julian_date()).unwrap();
        assert_eq!(
            (back.year, back.month, back.day, back.hour, back.minute),
            (2023, 4, 27, 8, 50)
        );
        assert!((back.second - 28.627).abs() < 1e-4);
        assert_eq!(UtcTime::parse(&time.text()), Some(time));
        for jd in [2_415_020.5, 2_451_544.5, 2_459_580.25, 2_488_069.999_99] {
            let there = UtcTime::from_julian_date(jd).unwrap();
            assert!((there.julian_date() - jd).abs() < 1e-9, "{jd}");
        }
    }

    #[test]
    fn what_is_not_a_time_is_refused() {
        for text in [
            "",
            "2023-04-27",
            "2023-02-30T00:00:00",
            "2023-04-27T24:00:00",
            "2023-04-27T08:60:00",
            "2023-04-27T08:50:-1",
            "2023-04-27T08:50:1e1",
            "23-04-27T08:50:00",
            "2023-04-27T08:50:00:00",
        ] {
            assert_eq!(UtcTime::parse(text), None, "{text}");
        }
        assert!(UtcTime::parse("2024-02-29T23:59:60.5").is_some());
        assert_eq!(
            UtcTime::new(2023, 1, 1, 0, 0, 59.999_999_9).unwrap().text(),
            "2023-01-01T00:00:59.999999"
        );
    }
}
