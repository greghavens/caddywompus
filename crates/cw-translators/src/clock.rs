//! Local wall-clock time for the timestamps the writers put in their headers (the STEP
//! `FILE_NAME` time stamp, the IGES global section dates).
//!
//! The zone comes from `TZ` (a POSIX rule, or a zone name under the system zone
//! database, optionally after a `:`), else from the system's `/etc/localtime`; both use
//! the compiled zone format (TZif) with its POSIX footer rule for instants past the last
//! listed transition. Without either the time is UTC.

use std::time::{SystemTime, UNIX_EPOCH};

/// A civil date and time with its offset from UTC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LocalTime {
    /// Year.
    pub year: i64,
    /// Month, 1–12.
    pub month: u32,
    /// Day of the month, 1–31.
    pub day: u32,
    /// Hour, 0–23.
    pub hour: u32,
    /// Minute.
    pub minute: u32,
    /// Second.
    pub second: u32,
    /// Seconds east of UTC.
    pub offset: i32,
}

impl LocalTime {
    /// ISO 8601 with the offset: `2026-12-22T10:04:05+01:00`.
    #[must_use]
    pub fn iso8601(&self) -> String {
        let sign = if self.offset < 0 { '-' } else { '+' };
        let off = self.offset.unsigned_abs();
        format!(
            "{:04}-{:02}-{:02}T{:02}:{:02}:{:02}{sign}{:02}:{:02}",
            self.year,
            self.month,
            self.day,
            self.hour,
            self.minute,
            self.second,
            off / 3600,
            off / 60 % 60
        )
    }

    /// `YYYYMMDD.HHMMSS`.
    #[must_use]
    pub fn compact(&self) -> String {
        format!(
            "{:04}{:02}{:02}.{:02}{:02}{:02}",
            self.year, self.month, self.day, self.hour, self.minute, self.second
        )
    }
}

/// Days since 1970-01-01 of a civil date (proleptic Gregorian).
#[must_use]
pub fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let m = i64::from(m);
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + i64::from(d) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// The civil date of a day count since 1970-01-01.
#[must_use]
pub fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = yoe + era * 400 + i64::from(m <= 2);
    (y, m, d)
}

/// The local time of a UTC instant at a given offset.
#[must_use]
pub fn at_offset(unix: i64, offset: i32) -> LocalTime {
    let t = unix + i64::from(offset);
    let (year, month, day) = civil_from_days(t.div_euclid(86_400));
    let s = t.rem_euclid(86_400) as u32;
    LocalTime {
        year,
        month,
        day,
        hour: s / 3600,
        minute: s / 60 % 60,
        second: s % 60,
        offset,
    }
}

/// A day rule of a POSIX zone string.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DayRule {
    /// `Jn`: day 1–365, February 29 never counted.
    Julian1(u32),
    /// `n`: day 0–365, February 29 counted.
    Julian0(u32),
    /// `Mm.w.d`: weekday `d` (0 Sunday) of week `w` (5 the last) of month `m`.
    Month(u32, u32, u32),
}

/// One transition rule: the day and the local time of day, seconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Change {
    day: DayRule,
    time: i64,
}

/// A POSIX zone rule (`CET-1CEST,M3.5.0,M10.5.0/3`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PosixRule {
    std: i32,
    dst: Option<(i32, Change, Change)>,
}

fn is_leap(y: i64) -> bool {
    (y % 4 == 0 && y % 100 != 0) || y % 400 == 0
}

impl Change {
    /// The day number since 1970 of the rule's day in `year`.
    fn day_in(&self, year: i64) -> i64 {
        let jan1 = days_from_civil(year, 1, 1);
        match self.day {
            DayRule::Julian1(n) => {
                let mut d = i64::from(n) - 1;
                if is_leap(year) && n >= 60 {
                    d += 1;
                }
                jan1 + d
            }
            DayRule::Julian0(n) => jan1 + i64::from(n),
            DayRule::Month(m, w, wd) => {
                let first = days_from_civil(year, m, 1);
                // 1970-01-01 was a Thursday (4).
                let first_wd = (first + 4).rem_euclid(7);
                let mut d =
                    first + (i64::from(wd) - first_wd).rem_euclid(7) + 7 * (i64::from(w) - 1);
                let next = if m == 12 {
                    days_from_civil(year + 1, 1, 1)
                } else {
                    days_from_civil(year, m + 1, 1)
                };
                while d >= next {
                    d -= 7;
                }
                d
            }
        }
    }
}

struct Cursor<'a>(&'a [u8]);

impl Cursor<'_> {
    fn peek(&self) -> Option<u8> {
        self.0.first().copied()
    }
    fn bump(&mut self) -> Option<u8> {
        let c = self.peek()?;
        self.0 = &self.0[1..];
        Some(c)
    }
    fn eat(&mut self, c: u8) -> bool {
        if self.peek() == Some(c) {
            self.0 = &self.0[1..];
            true
        } else {
            false
        }
    }
    fn number(&mut self) -> Option<i64> {
        let mut n: Option<i64> = None;
        while let Some(c) = self.peek().filter(u8::is_ascii_digit) {
            self.0 = &self.0[1..];
            n = Some(n.unwrap_or(0) * 10 + i64::from(c - b'0'));
        }
        n
    }
    fn name(&mut self) -> Option<()> {
        if self.eat(b'<') {
            while self.bump()? != b'>' {}
            return Some(());
        }
        let mut n = 0;
        while self.peek().is_some_and(|c| c.is_ascii_alphabetic()) {
            self.0 = &self.0[1..];
            n += 1;
        }
        (n >= 3).then_some(())
    }
    /// `[+-]hh[:mm[:ss]]` in seconds.
    fn hms(&mut self) -> Option<i64> {
        let neg = if self.eat(b'-') {
            true
        } else {
            self.eat(b'+');
            false
        };
        let mut s = self.number()? * 3600;
        if self.eat(b':') {
            s += self.number()? * 60;
            if self.eat(b':') {
                s += self.number()?;
            }
        }
        Some(if neg { -s } else { s })
    }
    fn change(&mut self) -> Option<Change> {
        let day = if self.eat(b'M') {
            let m = self.number()?;
            self.eat(b'.').then_some(())?;
            let w = self.number()?;
            self.eat(b'.').then_some(())?;
            let d = self.number()?;
            DayRule::Month(m as u32, w as u32, d as u32)
        } else if self.eat(b'J') {
            DayRule::Julian1(self.number()? as u32)
        } else {
            DayRule::Julian0(self.number()? as u32)
        };
        let time = if self.eat(b'/') { self.hms()? } else { 7200 };
        Some(Change { day, time })
    }
}

impl PosixRule {
    /// Parses a POSIX zone string; `None` when it is malformed.
    #[must_use]
    pub fn parse(s: &str) -> Option<Self> {
        let mut c = Cursor(s.as_bytes());
        c.name()?;
        // POSIX offsets count west of UTC.
        let std = -c.hms()? as i32;
        if c.peek().is_none() {
            return Some(Self { std, dst: None });
        }
        c.name()?;
        let dst_off = if c.peek().is_some_and(|b| b != b',') {
            -c.hms()? as i32
        } else {
            std + 3600
        };
        // A missing rule takes the long-standing United States default.
        let (start, end) = if c.eat(b',') {
            let a = c.change()?;
            c.eat(b',').then_some(())?;
            (a, c.change()?)
        } else {
            (
                Change {
                    day: DayRule::Month(3, 2, 0),
                    time: 7200,
                },
                Change {
                    day: DayRule::Month(11, 1, 0),
                    time: 7200,
                },
            )
        };
        c.peek().is_none().then_some(Self {
            std,
            dst: Some((dst_off, start, end)),
        })
    }

    /// The offset in force at a UTC instant.
    #[must_use]
    pub fn offset_at(&self, unix: i64) -> i32 {
        let Some((dst, start, end)) = self.dst else {
            return self.std;
        };
        let year = at_offset(unix, self.std).year;
        // The start is given in standard time, the end in daylight time.
        let s = start.day_in(year) * 86_400 + start.time - i64::from(self.std);
        let e = end.day_in(year) * 86_400 + end.time - i64::from(dst);
        let in_dst = if s < e {
            unix >= s && unix < e
        } else {
            !(unix >= e && unix < s)
        };
        if in_dst { dst } else { self.std }
    }
}

/// A time zone: the listed transitions and the rule after them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Zone {
    transitions: Vec<(i64, i32)>,
    initial: i32,
    rule: Option<PosixRule>,
}

impl Zone {
    /// UTC.
    #[must_use]
    pub fn utc() -> Self {
        Self {
            transitions: Vec::new(),
            initial: 0,
            rule: None,
        }
    }

    /// A zone of a POSIX rule alone.
    #[must_use]
    pub fn from_rule(rule: PosixRule) -> Self {
        Self {
            transitions: Vec::new(),
            initial: rule.std,
            rule: Some(rule),
        }
    }

    /// Reads a compiled zone file (TZif, any version; the 64-bit block of version 2 and
    /// later is used). `None` when the data is malformed.
    #[must_use]
    pub fn from_tzif(b: &[u8]) -> Option<Self> {
        let be32 = |o: usize| -> Option<u32> {
            Some(u32::from_be_bytes(b.get(o..o + 4)?.try_into().ok()?))
        };
        let counts = |o: usize| -> Option<[usize; 6]> {
            (b.get(o..o + 4)? == b"TZif").then_some(())?;
            let mut c = [0usize; 6];
            for (k, v) in c.iter_mut().enumerate() {
                *v = be32(o + 20 + 4 * k)? as usize;
            }
            Some(c)
        };
        let c1 = counts(0)?;
        let version = *b.get(4)?;
        let (base, c, tsize) = if version >= b'2' {
            let [isut, isstd, leap, time, ty, chars] = c1;
            let v1 = time * 5 + ty * 6 + chars + leap * 8 + isstd + isut;
            (44 + v1, counts(44 + v1)?, 8)
        } else {
            (0, c1, 4)
        };
        let [isut, isstd, leap, time, ty, chars] = c;
        let times = base + 44;
        let idx = times + time * tsize;
        let types = idx + time;
        let mut utoffs = Vec::with_capacity(ty);
        let mut isdst = Vec::with_capacity(ty);
        for k in 0..ty {
            let o = types + 6 * k;
            utoffs.push(be32(o)? as i32);
            isdst.push(*b.get(o + 4)? != 0);
        }
        let mut transitions = Vec::with_capacity(time);
        for k in 0..time {
            let t = if tsize == 8 {
                i64::from_be_bytes(b.get(times + 8 * k..times + 8 * k + 8)?.try_into().ok()?)
            } else {
                i64::from(be32(times + 4 * k)? as i32)
            };
            let i = usize::from(*b.get(idx + k)?);
            transitions.push((t, *utoffs.get(i)?));
        }
        let initial = isdst
            .iter()
            .position(|d| !d)
            .and_then(|i| utoffs.get(i).copied())
            .or_else(|| utoffs.first().copied())
            .unwrap_or(0);
        let end = types + ty * 6 + chars + leap * (tsize + 4) + isstd + isut;
        let rule = if tsize == 8 {
            b.get(end..).and_then(|f| {
                let f = std::str::from_utf8(f).ok()?;
                let line = f.strip_prefix('\n')?.split('\n').next()?;
                PosixRule::parse(line)
            })
        } else {
            None
        };
        Some(Self {
            transitions,
            initial,
            rule,
        })
    }

    /// The offset in force at a UTC instant.
    #[must_use]
    pub fn offset_at(&self, unix: i64) -> i32 {
        match self.transitions.iter().rposition(|(t, _)| *t <= unix) {
            None => self.initial,
            Some(i) if i + 1 == self.transitions.len() => self
                .rule
                .map_or(self.transitions[i].1, |r| r.offset_at(unix)),
            Some(i) => self.transitions[i].1,
        }
    }

    /// The zone of this process (see the module documentation).
    #[must_use]
    pub fn system() -> Self {
        let from_file = |p: &str| std::fs::read(p).ok().and_then(|b| Self::from_tzif(&b));
        match std::env::var("TZ") {
            Ok(tz) if !tz.is_empty() => {
                let name = tz.strip_prefix(':').unwrap_or(&tz);
                let path = if name.starts_with('/') {
                    name.to_string()
                } else {
                    format!("/usr/share/zoneinfo/{name}")
                };
                from_file(&path)
                    .or_else(|| PosixRule::parse(name).map(Self::from_rule))
                    .unwrap_or_else(Self::utc)
            }
            _ => from_file("/etc/localtime").unwrap_or_else(Self::utc),
        }
    }
}

/// The current local time.
#[must_use]
pub fn now() -> LocalTime {
    let unix = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() as i64);
    at_offset(unix, Zone::system().offset_at(unix))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn civil_dates() {
        assert_eq!(days_from_civil(1970, 1, 1), 0);
        assert_eq!(civil_from_days(0), (1970, 1, 1));
        let d = days_from_civil(2024, 2, 29);
        assert_eq!(civil_from_days(d), (2024, 2, 29));
        assert_eq!(civil_from_days(-1), (1969, 12, 31));
        let t = at_offset(1_766_398_245, 3600);
        assert_eq!(t.iso8601(), "2025-12-22T11:10:45+01:00");
        assert_eq!(t.compact(), "20251222.111045");
        assert_eq!(at_offset(0, -16_200).iso8601(), "1969-12-31T19:30:00-04:30");
    }

    #[test]
    fn posix_rules() {
        let cet = PosixRule::parse("CET-1CEST,M3.5.0,M10.5.0/3").unwrap();
        // 2025-03-30 00:59:59 UTC is still winter time, 01:00:00 is summer time.
        let switch = days_from_civil(2025, 3, 30) * 86_400 + 3600;
        assert_eq!(cet.offset_at(switch - 1), 3600);
        assert_eq!(cet.offset_at(switch), 7200);
        // Back at 01:00 UTC on 2025-10-26.
        let back = days_from_civil(2025, 10, 26) * 86_400 + 3600;
        assert_eq!(cet.offset_at(back - 1), 7200);
        assert_eq!(cet.offset_at(back), 3600);
        // Southern hemisphere: summer spans the new year.
        let nz = PosixRule::parse("NZST-12NZDT,M9.5.0,M4.1.0/3").unwrap();
        assert_eq!(
            nz.offset_at(days_from_civil(2025, 1, 10) * 86_400),
            13 * 3600
        );
        assert_eq!(
            nz.offset_at(days_from_civil(2025, 6, 10) * 86_400),
            12 * 3600
        );
        let fixed = PosixRule::parse("<+0530>-5:30").unwrap();
        assert_eq!(fixed.offset_at(0), 19_800);
        let us = PosixRule::parse("EST5EDT").unwrap();
        assert_eq!(
            us.offset_at(days_from_civil(2025, 7, 1) * 86_400),
            -4 * 3600
        );
        assert!(PosixRule::parse("X1").is_none());
    }

    #[test]
    fn compiled_zone_files() {
        // A version 2 file: one transition to +02:00 at t = 1000, footer rule UTC-3.
        let mut b = Vec::new();
        let header = |b: &mut Vec<u8>, time: u32, ty: u32, chars: u32| {
            b.extend_from_slice(b"TZif2");
            b.extend_from_slice(&[0; 15]);
            for v in [0u32, 0, 0, time, ty, chars] {
                b.extend_from_slice(&v.to_be_bytes());
            }
        };
        header(&mut b, 0, 1, 4);
        b.extend_from_slice(&0i32.to_be_bytes());
        b.extend_from_slice(&[0, 0]);
        b.extend_from_slice(b"UTC\0");
        header(&mut b, 1, 2, 8);
        b.extend_from_slice(&1000i64.to_be_bytes());
        b.push(1);
        for (off, dst, ab) in [(0i32, 0u8, 0u8), (7200, 0, 4)] {
            b.extend_from_slice(&off.to_be_bytes());
            b.extend_from_slice(&[dst, ab]);
        }
        b.extend_from_slice(b"UTC\0AAA\0");
        b.extend_from_slice(b"\n<-03>3\n");
        let z = Zone::from_tzif(&b).unwrap();
        assert_eq!(z.offset_at(999), 0);
        // At and after the last transition the footer rule applies.
        assert_eq!(z.offset_at(1000), -3 * 3600);
        assert!(Zone::from_tzif(b"nope").is_none());
        // The system zone always yields something.
        let _ = now();
    }
}
