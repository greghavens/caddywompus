//! Subtypes: the shared data a record's fields carry between a subtype open and close.
//!
//! A subtype opens with tag 0x0F and its name, holds the fields of its layout, and closes
//! with one more byte the kernel reads without looking at it. Each subtype the kernel
//! registers has a fixed layout, read here as the kernel reads it, with the same checks and
//! errors. Every subtype read in a restore takes the next slot of the restore's subtype
//! table (numbered from 0, a subtype before the ones inside it) so that a later `ref` can
//! name it again; names starting with `null` stand for no subtype and take no slot.
//!
//! The rest of a record after its known fields is read as a tagged list ([`Sub::tagged_list`]):
//! whole tokens up to the end of the record, with each subtype in it read by its layout.

use crate::error::{ErrorKind, Result, SabError};
use crate::read::int_value;
use crate::record::TypeName;
use crate::token::tag;
use crate::typed::{TypedReader, UNDEFINED_ENUM};

/// What a subtype is, for the checks of the field that holds it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Family {
    /// An intersection curve's data (the `intcurve` curve's subtype).
    IntCurve,
    /// A parameter curve's data (the `pcurve` subtype).
    ParCurve,
    /// A spline surface's data (the `spline` surface's subtype).
    SplSur,
    /// Any other subtype: paths, profiles, transforms of T-spline data, unknown names.
    Other,
}

/// A subtype read, as far as the fields that hold it check it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Obj {
    /// The registered name (the first of its names), or `None` for an unknown name.
    pub name: Option<&'static str>,
    pub family: Family,
    /// For curve and surface data: whether its approximation was read in full.
    pub approx: bool,
}

impl Obj {
    /// A subtype whose data a field could not use (only met when carrying on).
    pub(crate) const UNKNOWN: Self = Self {
        name: None,
        family: Family::Other,
        approx: false,
    };

    const fn of(def: &Def, approx: bool) -> Self {
        Self {
            name: Some(def.names[0]),
            family: def.family,
            approx,
        }
    }
}

/// A registered subtype: its names (the short and the long one), its family and how its
/// fields are read. The reader returns whether the data's approximation was read in full.
pub(crate) struct Def {
    pub names: &'static [&'static str],
    pub family: Family,
    pub read: fn(&mut Sub<'_, '_>) -> Result<bool>,
}

/// The subtype table of one restore: one entry per slot, `None` while the slot is reserved
/// (its subtype is being read) and the subtype once read.
#[derive(Debug, Clone, Default)]
pub(crate) struct Slots {
    slots: Vec<Option<Obj>>,
}

/// The largest array length the kernel reads.
const MAX_ARRAY: i64 = 1_000_000_000;

/// Reads subtypes and the shared data inside them, with the restore's subtype table.
pub(crate) struct Sub<'r, 'a> {
    pub r: &'r mut TypedReader<'a>,
    slots: &'r mut Slots,
    /// The restore version: the header version × 100 plus the format revision.
    pub v: i64,
}

/// An interval read as a field: each end, or `None` where it is unbounded.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Interval {
    pub lo: Option<f64>,
    pub hi: Option<f64>,
}

impl Interval {
    /// The kernel's empty interval, [1, 0].
    pub(crate) fn is_empty(self) -> bool {
        matches!((self.lo, self.hi), (Some(lo), Some(hi)) if hi < lo)
    }

    pub(crate) fn bounded(self) -> bool {
        self.lo.is_some() && self.hi.is_some()
    }
}

/// An embedded surface's kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Surf {
    Null,
    Plane,
    Cone,
    Sphere,
    Torus,
    /// A spline surface, with its data.
    Spline(Obj),
    Stripc,
}

/// An embedded curve's kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Curve {
    Null,
    Straight,
    Ellipse,
    /// An intersection curve, with its data.
    Intcurve(Obj),
    Degenerate,
    Undefc,
}

/// What the checks after an intersection curve's base block need of it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Base {
    pub surf1: bool,
    pub surf2: bool,
    pub pcur1: bool,
    pub pcur2: bool,
    pub approx: bool,
}

impl<'r, 'a> Sub<'r, 'a> {
    pub(crate) const fn new(r: &'r mut TypedReader<'a>, slots: &'r mut Slots, v: i64) -> Self {
        Self { r, slots, v }
    }

    pub(crate) fn at(&self) -> usize {
        self.r.offset()
    }

    /// A problem the kernel cannot recover from (code 75015).
    pub(crate) fn nr(&mut self, what: &'static str, at: usize) -> Result<()> {
        self.r.problem(false, what, at)
    }

    /// A problem the kernel can recover from (code 75015).
    pub(crate) fn rp(&mut self, what: &'static str, at: usize) -> Result<()> {
        self.r.problem(true, what, at)
    }

    /// Whether the restore carries on past problems and has already met one: the kernel then
    /// skips some checks made once a subtype is read.
    pub(crate) fn skip_late_checks(&self) -> bool {
        self.r.tokenizer().problem_found()
    }

    /// A failure that stops the restore whatever it does with problems.
    pub(crate) fn hard(&self, code: u32, what: &'static str, at: usize) -> SabError {
        SabError::new(ErrorKind::Subtype { code, what }, at)
    }

    pub(crate) fn int(&mut self) -> Result<i32> {
        self.r.integer()
    }

    pub(crate) fn real(&mut self) -> Result<f64> {
        self.r.double()
    }

    pub(crate) fn reals(&mut self, n: i64) -> Result<()> {
        for _ in 0..n {
            self.real()?;
        }
        Ok(())
    }

    pub(crate) fn pos(&mut self) -> Result<[f64; 3]> {
        self.r.position()
    }

    pub(crate) fn vec(&mut self) -> Result<[f64; 3]> {
        self.r.vector()
    }

    pub(crate) fn uvec(&mut self) -> Result<[f64; 3]> {
        self.r.unit_vector()
    }

    pub(crate) fn par_pos(&mut self) -> Result<[f64; 2]> {
        self.r.param_position()
    }

    /// A logical whose false word is `f` and true word `t`.
    pub(crate) fn log(&mut self, f: &str, t: &str) -> Result<bool> {
        self.r.logical_with(f.as_bytes(), t.as_bytes())
    }

    /// A logical with the words `F` and `T`.
    pub(crate) fn ft(&mut self) -> Result<bool> {
        self.r.logical()
    }

    pub(crate) fn string(&mut self) -> Result<Vec<u8>> {
        // The kernel compares strings as C strings: up to the first zero byte.
        let bytes = self.r.string()?.bytes;
        let end = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
        Ok(bytes[..end].to_vec())
    }

    pub(crate) fn transform(&mut self) -> Result<crate::typed::Transform> {
        self.r.transform()
    }

    /// An enumeration of the field whose values are `table`. An undefined value is a problem:
    /// one the kernel recovers from (with the field's default) when the field has one.
    pub(crate) fn enumeration(&mut self, table: &[(&str, i64)], has_default: bool) -> Result<i64> {
        let at = self.at();
        let v = self.r.enumeration_in(table)?;
        if v == UNDEFINED_ENUM || !table.iter().any(|&(_, x)| x == v) {
            if has_default {
                self.rp("undefined enumeration value", at)?;
            } else {
                self.nr("undefined enumeration value", at)?;
            }
        }
        Ok(v)
    }

    /// An array length: below `min`, or a positive value above one billion, is a problem.
    pub(crate) fn array_len(&mut self, min: i64) -> Result<i64> {
        let at = self.at();
        let n = i64::from(self.int()?);
        if n < min || n > MAX_ARRAY {
            self.nr("array length out of range", at)?;
        }
        Ok(n)
    }

    /// A size: a negative value is a problem.
    pub(crate) fn size(&mut self) -> Result<i64> {
        let at = self.at();
        let n = i64::from(self.int()?);
        if n < 0 {
            self.nr("negative size", at)?;
        }
        Ok(n)
    }

    /// An integer that must lie in `lo..=hi`.
    pub(crate) fn bounded_int(&mut self, lo: i64, hi: i64) -> Result<i64> {
        let at = self.at();
        let n = i64::from(self.int()?);
        if n < lo || n > hi {
            self.nr("integer out of range", at)?;
        }
        Ok(n)
    }

    /// An interval: below version 10600 two reals, an end at or beyond ±1e30 unbounded and
    /// reversed ends swapped; from it on, for each end a logical (`I` unbounded, `F` finite)
    /// and the end when finite. Finite ends out of order give the empty interval.
    pub(crate) fn interval(&mut self) -> Result<Interval> {
        if self.v < 10600 {
            let (mut lo, mut hi) = (self.real()?, self.real()?);
            if lo > -1e30 && hi < 1e30 && hi < lo {
                std::mem::swap(&mut lo, &mut hi);
            }
            return Ok(Interval {
                lo: (lo > -1e30).then_some(lo),
                hi: (hi < 1e30).then_some(hi),
            });
        }
        let lo = if self.log("I", "F")? {
            Some(self.real()?)
        } else {
            None
        };
        let hi = if self.log("I", "F")? {
            Some(self.real()?)
        } else {
            None
        };
        Ok(match (lo, hi) {
            (Some(l), Some(h)) if h < l => Interval {
                lo: Some(1.0),
                hi: Some(0.0),
            },
            _ => Interval { lo, hi },
        })
    }

    /// The kernel's text of a type name just read: its parts joined by `-`, up to the first
    /// zero byte.
    pub(crate) fn name_text(&self, bytes: &[u8]) -> Vec<u8> {
        let name = TypeName::new(bytes, self.r.tokenizer().format());
        let mut text = Vec::new();
        for (i, s) in name.segments().enumerate() {
            if i > 0 {
                text.push(b'-');
            }
            text.extend_from_slice(s);
        }
        text
    }

    /// Reads a subtype as the kernel's dispatcher does. With `implied`, the subtype has that
    /// name and no marks or name in the stream (data before version 10300); otherwise the
    /// open mark is read unless `opened` (the tagged list has read it), then the name. A name
    /// not registered is tried again with `suffix` appended. `None` for a `null…` name.
    pub(crate) fn dispatch(
        &mut self,
        suffix: Option<&str>,
        implied: Option<&str>,
        opened: bool,
    ) -> Result<Option<Obj>> {
        let at = self.at();
        let (name, braced) = match implied {
            Some(n) => (n.as_bytes().to_vec(), false),
            None => {
                if !opened {
                    self.r.subtype_mark()?;
                }
                let bytes = self.r.type_name()?;
                (self.name_text(bytes), true)
            }
        };
        if name.starts_with(b"null") {
            if braced {
                self.r.subtype_mark()?;
            }
            return Ok(None);
        }
        if name == b"ref" {
            let n = self.int()?;
            if braced {
                self.r.subtype_mark()?;
            }
            let slot = usize::try_from(n)
                .ok()
                .and_then(|i| self.slots.slots.get(i).copied().flatten());
            return match slot {
                Some(obj) => Ok(Some(obj)),
                None => Err(SabError::new(ErrorKind::UnknownSubtype(i64::from(n)), at)),
            };
        }
        let name: &[u8] = if self.v < 2_080_000 && name == b"helixsplline" {
            b"sweepsur"
        } else {
            &name
        };
        let mut def = find(name);
        if def.is_none()
            && let Some(s) = suffix
        {
            let mut longer = name.to_vec();
            longer.extend_from_slice(s.as_bytes());
            def = find(&longer);
        }
        let slot = self.slots.slots.len();
        let obj = match def {
            None if !braced => {
                return Err(self.hard(78001, "unknown subtype", at));
            }
            None => {
                self.slots.slots.push(None);
                // An unknown subtype's data is read as a tagged list; its close ends the list.
                self.tagged_list(&mut |_, _| {})?;
                Obj {
                    name: None,
                    family: Family::Other,
                    approx: false,
                }
            }
            Some(def) => {
                self.slots.slots.push(None);
                let approx = (def.read)(self)?;
                if braced {
                    self.r.subtype_mark()?;
                }
                Obj::of(def, approx)
            }
        };
        self.slots.slots[slot] = Some(obj);
        Ok(Some(obj))
    }

    /// A subtype held by a field of `family`: wrong or no data fails with 78000 (a parameter
    /// curve's field reports a problem instead).
    pub(crate) fn nested(
        &mut self,
        family: Family,
        suffix: Option<&str>,
        implied: Option<&str>,
    ) -> Result<Option<Obj>> {
        let at = self.at();
        let obj = self.dispatch(suffix, implied, false)?;
        if obj.is_none_or(|o| o.family != family) {
            if family == Family::ParCurve {
                self.nr("parameter curve data of another kind", at)?;
            } else {
                return Err(self.hard(78000, "subtype data of another kind", at));
            }
        }
        Ok(obj)
    }

    /// The rest of a record, or an unknown subtype's data: whole tokens up to the first
    /// end-of-record token or byte that is no token tag, which is read too. A subtype open
    /// reads that subtype; a close ends the list once a subtype has been opened in it, and is
    /// kept as data before that. `pointer` sees each pointer token, with
    /// its offset.
    pub(crate) fn tagged_list(&mut self, pointer: &mut dyn FnMut(i64, usize)) -> Result<()> {
        let mut opened = false;
        loop {
            let t = self.r.tokenizer_mut();
            let at = t.offset();
            match t.skip_token()? {
                None => return Err(SabError::new(ErrorKind::UnexpectedEof, t.offset())),
                Some(x) if tag::ends_record(x) => return Ok(()),
                Some(tag::SUBTYPE_OPEN) => {
                    opened = true;
                    self.dispatch(None, None, true)?;
                }
                // The kernel counts closes only when one ends the list.
                Some(tag::SUBTYPE_CLOSE) if opened => return Ok(()),
                Some(tag::POINTER) => {
                    let t = self.r.tokenizer();
                    pointer(int_value(&t.data()[at + 1..t.offset()], t.format()), at);
                }
                Some(_) => {}
            }
        }
    }
}

/// The registered subtype named `name`, by either of its names.
fn find(name: &[u8]) -> Option<&'static Def> {
    crate::layouts::REGISTRY
        .iter()
        .find(|d| d.names.iter().any(|n| n.as_bytes() == name))
}
