//! Generated part numbers of configurations (design-structure.md §17.3).
//!
//! A new configuration's root part number is the local time as
//! `YYYY-MM-DD-HH-MM-SS-mmm`. Values strictly increase within a session: a request in the
//! same millisecond as (or earlier than) the last one issued takes the last one plus one
//! millisecond.

use std::sync::Mutex;

use chrono::{DateTime, Local, TimeDelta};

/// The last time issued.
static LAST: Mutex<Option<DateTime<Local>>> = Mutex::new(None);

/// Formats a time as a part number.
#[must_use]
pub fn format(t: &DateTime<Local>) -> String {
    t.format("%Y-%m-%d-%H-%M-%S-%3f").to_string()
}

/// The next time to issue after `last`, given the current time.
#[must_use]
pub fn next(now: DateTime<Local>, last: Option<DateTime<Local>>) -> DateTime<Local> {
    let truncated =
        now - TimeDelta::nanoseconds(i64::from(now.timestamp_subsec_nanos() % 1_000_000));
    match last {
        Some(l) if truncated <= l => l + TimeDelta::milliseconds(1),
        _ => truncated,
    }
}

/// A fresh part number.
#[must_use]
pub fn generate() -> String {
    let mut last = LAST
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let t = next(Local::now(), *last);
    *last = Some(t);
    format(&t)
}

#[cfg(test)]
mod tests {
    use super::*;
    use chrono::TimeZone;

    #[test]
    fn same_millisecond_requests_step_by_one() {
        let t = Local.with_ymd_and_hms(2026, 12, 22, 10, 30, 5).unwrap()
            + TimeDelta::microseconds(123_456);
        let a = next(t, None);
        assert_eq!(format(&a), "2026-12-22-10-30-05-123");
        let b = next(t, Some(a));
        assert_eq!(format(&b), "2026-12-22-10-30-05-124");
        let c = next(t + TimeDelta::seconds(1), Some(b));
        assert_eq!(format(&c), "2026-12-22-10-30-06-123");
    }

    #[test]
    fn generated_numbers_strictly_increase() {
        let a = generate();
        let b = generate();
        assert!(b > a, "{a} {b}");
        assert_eq!(a.len(), 23);
    }
}
