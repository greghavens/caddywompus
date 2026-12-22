//! ACIS bodies in the save-file format: SAT text and SAB binary records.

pub mod binary;
pub mod layout;
pub mod model;
pub mod read;
pub mod text;
pub mod write;

use cw_brep::BRepBody;

use crate::clock::LocalTime;
use crate::error::{Result, TranslatorError};
use crate::formats::exchange::{XBody, from_body, to_body};
use layout::Target;
use model::{Decoded, Header, bad};

/// What a save writes besides the bodies.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SaveOptions {
    /// The version enum value: 7 (SAT 7.0) or an ASM major version 218–232.
    pub version: i32,
    /// The save date in C `ctime` layout (24 characters), or empty for none.
    pub date: String,
}

impl SaveOptions {
    /// A save at `version` dated now.
    #[must_use]
    pub fn now(version: i32) -> Self {
        Self {
            version,
            date: ctime(&crate::clock::now()),
        }
    }
}

/// A local time in C `ctime` layout without the newline: `Tue Dec  1 10:00:00 2026`.
#[must_use]
pub fn ctime(t: &LocalTime) -> String {
    const DAYS: [&str; 7] = ["Thu", "Fri", "Sat", "Sun", "Mon", "Tue", "Wed"];
    const MONTHS: [&str; 12] = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    let days = crate::clock::days_from_civil(t.year, t.month, t.day);
    let wd = DAYS[days.rem_euclid(7) as usize];
    let mon = MONTHS[(t.month.clamp(1, 12) - 1) as usize];
    format!(
        "{wd} {mon} {:>2} {:02}:{:02}:{:02} {}",
        t.day, t.hour, t.minute, t.second, t.year
    )
}

fn target(version: i32) -> Result<Target> {
    Target::for_enum(version)
        .ok_or_else(|| TranslatorError::invalid(format!("invalid SAT version enum {version}")))
}

fn prepare(bodies: &[BRepBody], o: &SaveOptions) -> Result<(Header, Vec<model::Record>, Target)> {
    let t = target(o.version)?;
    let xs: Vec<XBody> = bodies.iter().map(from_body).collect::<Result<_>>()?;
    let recs = write::Records::build(&xs, t)?;
    let header = Header {
        version: t.header,
        records: 0,
        entities: recs.top_level() as i64,
        flags: t.flags(),
        product: crate::formats::TOOLKIT.to_string(),
        kernel: layout::KERNEL_STRING.to_string(),
        date: o.date.clone(),
        units: layout::UNITS,
        resabs: layout::RESABS,
        resnor: layout::RESNOR,
    };
    Ok((header, recs.records(), t))
}

/// The SAT text of `bodies`.
///
/// # Errors
/// An invalid version, or geometry the format cannot carry.
pub fn sat_text(bodies: &[BRepBody], o: &SaveOptions) -> Result<String> {
    let (h, recs, t) = prepare(bodies, o)?;
    Ok(text::encode(&h, &recs, &t.end_marker(), t.header >= 700))
}

/// The SAB bytes of `bodies` (the binary form DWG and DXF solids of the 2013 and later
/// releases carry).
///
/// # Errors
/// An invalid version, or geometry the format cannot carry.
pub fn sab_bytes(bodies: &[BRepBody], o: &SaveOptions) -> Result<Vec<u8>> {
    let (h, recs, t) = prepare(bodies, o)?;
    binary::encode(&h, &recs, t.legacy_magic(), t.end_word())
}

/// Decodes text or binary records.
///
/// # Errors
/// Data in neither encoding, or a malformed stream.
pub fn decode(data: &[u8]) -> Result<Decoded> {
    if binary::is_binary(data) {
        binary::decode(data)
    } else if text::is_text(data) {
        text::decode(data)
    } else {
        Err(bad("neither text nor binary ACIS data"))
    }
}

/// The exchange form of every body in decoded records, each on its own (a body this
/// reader refuses gives its error).
#[must_use]
pub fn exchange_bodies(d: &Decoded) -> Vec<Result<XBody>> {
    let r = read::Reader::new(d);
    r.bodies().into_iter().map(|b| r.body(b)).collect()
}

/// The bodies of text or binary ACIS data, in file order; bodies without faces are left
/// out.
///
/// # Errors
/// Malformed data, or a body that holds geometry this reader refuses.
pub fn read_bodies(data: &[u8]) -> Result<Vec<BRepBody>> {
    let d = decode(data)?;
    let mut out = Vec::new();
    for x in exchange_bodies(&d) {
        let x = x?;
        if x.lumps.is_empty() {
            continue;
        }
        out.push(to_body(&x)?);
    }
    Ok(out)
}

#[cfg(test)]
mod tests;
