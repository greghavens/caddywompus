//! How Fusion's package reader compares names without regard to case: the C runtime's wide
//! case-insensitive comparison (folders) and its narrow `tolower` applied to each UTF-16 unit
//! (the duplicate-file key). Both depend on the C runtime and on its character-type locale.
//!
//! The locale starts as "C", where only `A`–`Z` fold. Fusion's embedded Python sets the user's
//! default locale when it first starts, which a default install does while starting up; from
//! the first change on, the runtime remembers that the locale was changed, which alters the
//! narrow fold even after a return to "C" ([`CLocale`]).
//!
//! Under a named locale whose code page is `P`:
//!
//! * Wide fold. Microsoft's runtime folds a unit below 0x100 that is a Latin-1 capital
//!   (0x41–0x5A, 0xC0–0xD6, 0xD8–0xDE) through the locale's byte lowercase table, any other
//!   unit below 0x100 not at all, and a unit from 0x100 on through the system's lowercase
//!   mapping ([`crate::lowercase`]). Wine's folds every unit through the lowercase mapping.
//! * Narrow fold below 0x100: Microsoft's returns the byte table entry; Wine's only for a byte
//!   that decodes to an uppercase letter.
//! * Narrow fold from 0x100 on: the unit's two bytes (high, low) when the high byte is a lead
//!   byte of `P`, else its low byte alone, are decoded strictly in `P`, lower-cased and encoded
//!   again; one byte comes back as that byte, more as a two-byte value (high byte first under
//!   Microsoft, which keeps the first two of three; low byte first under Wine, which takes no
//!   more than two). Any failure leaves the unit unchanged. With the locale back at "C", the
//!   low byte alone is always used, in the system ANSI page.
//!
//! The byte table of `P` holds each byte's lowercase in `P`; lead bytes map to themselves.

use crate::codepages::CodePage;
use crate::lowercase::lower;

/// The C runtime Fusion runs on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Runtime {
    /// Microsoft's (Fusion on Windows).
    #[default]
    Microsoft,
    /// Wine's (Fusion under Wine or Proton).
    Wine,
}

/// The state of the C runtime's character-type locale when a package is opened.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CLocale {
    /// Never changed from "C" (before Python first starts).
    #[default]
    Unchanged,
    /// Changed at some point, and "C" again now.
    BackToC,
    /// A named locale whose code page is the one given (the user's default locale once Python
    /// has started).
    Named(CodePage),
}

/// The runtime and locale names are compared under.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CaseFolding {
    /// The C runtime.
    pub runtime: Runtime,
    /// Its locale.
    pub locale: CLocale,
}

/// [`CaseFolding`] made ready for a system whose ANSI page is known.
#[derive(Clone, Debug)]
pub(crate) struct Fold {
    runtime: Runtime,
    /// `None` while the locale was never changed.
    narrow_page: Option<CodePage>,
    /// True when the narrow fold may use a unit's two bytes (named locale).
    two_byte: bool,
    /// Byte lowercase table of a named locale.
    table: Option<[u8; 256]>,
    /// Bytes that decode to an uppercase letter (Wine, named locale).
    upper: [bool; 256],
}

const fn ascii_lower(unit: u16) -> u16 {
    if unit >= b'A' as u16 && unit <= b'Z' as u16 {
        unit + 32
    } else {
        unit
    }
}

const fn latin1_capital(unit: u16) -> bool {
    matches!(unit, 0x41..=0x5A | 0xC0..=0xD6 | 0xD8..=0xDE)
}

impl Fold {
    pub(crate) fn new(folding: CaseFolding, system_ansi: CodePage) -> Self {
        let mut fold = Self {
            runtime: folding.runtime,
            narrow_page: None,
            two_byte: false,
            table: None,
            upper: [false; 256],
        };
        match folding.locale {
            CLocale::Unchanged => {}
            CLocale::BackToC => fold.narrow_page = Some(system_ansi),
            CLocale::Named(page) => {
                fold.narrow_page = Some(page);
                fold.two_byte = page.is_double_byte() || page == CodePage::UTF8;
                fold.table = Some(byte_table(page));
                for b in 0..=255u8 {
                    fold.upper[usize::from(b)] = !page.is_lead_byte(b)
                        && (page != CodePage::UTF8 || b < 0x80)
                        && char::decode_utf16(page.decode_lossy_units(&[b]))
                            .all(|c| c.is_ok_and(char::is_uppercase));
                }
            }
        }
        fold
    }

    /// One unit as the wide case-insensitive comparison folds it.
    pub(crate) fn wide(&self, unit: u16) -> u16 {
        let Some(table) = &self.table else {
            return ascii_lower(unit);
        };
        match self.runtime {
            Runtime::Microsoft if unit < 0x100 => {
                if latin1_capital(unit) {
                    u16::from(table[usize::from(unit)])
                } else {
                    unit
                }
            }
            _ => lower(unit),
        }
    }

    /// One unit as the narrow `tolower` folds it.
    pub(crate) fn narrow(&self, unit: u16) -> u16 {
        let Some(page) = self.narrow_page else {
            return ascii_lower(unit);
        };
        if unit < 0x100 {
            let Some(table) = &self.table else {
                return ascii_lower(unit);
            };
            let b = usize::from(unit);
            return match self.runtime {
                Runtime::Microsoft => u16::from(table[b]),
                Runtime::Wine if self.upper[b] => u16::from(table[b]),
                Runtime::Wine => unit,
            };
        }
        let [hi, lo] = unit.to_be_bytes();
        let pair = [hi, lo];
        let mut source: &[u8] = if self.two_byte && page.is_lead_byte(hi) {
            &pair
        } else {
            &pair[1..]
        };
        if let Some(zero) = source.iter().position(|&b| b == 0) {
            source = &source[..=zero];
        }
        let Some(units) = page.decode_strict(source) else {
            return unit;
        };
        let lowered: Vec<u16> = units.into_iter().map(lower).collect();
        let bytes = page.encode(&lowered);
        match (self.runtime, bytes.as_slice()) {
            (_, [b]) => u16::from(*b),
            (Runtime::Microsoft, [a, b] | [a, b, _]) => u16::from_be_bytes([*a, *b]),
            (Runtime::Wine, [a, b]) => u16::from_le_bytes([*a, *b]),
            _ => unit,
        }
    }

    /// True when `a` sorts before `b`.
    pub(crate) fn less(&self, a: &[u16], b: &[u16]) -> bool {
        a.iter()
            .map(|&u| self.wide(u))
            .lt(b.iter().map(|&u| self.wide(u)))
    }

    /// True when `a` and `b` compare equal.
    pub(crate) fn equal(&self, a: &[u16], b: &[u16]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(&x, &y)| self.wide(x) == self.wide(y))
    }
}

/// The byte lowercase table of `page`: bytes 1 to 255 lower-cased through the page as one
/// string, with lead bytes (every byte from 0x80 on, for UTF-8) left as they are.
fn byte_table(page: CodePage) -> [u8; 256] {
    let utf8 = page == CodePage::UTF8;
    let kept = |b: u8| {
        if utf8 {
            b >= 0x80
        } else {
            page.is_lead_byte(b)
        }
    };
    let source: Vec<u8> = (1..=255u8)
        .map(|b| if kept(b) { b' ' } else { b })
        .collect();
    let lowered: Vec<u16> = page
        .decode_lossy_units(&source)
        .into_iter()
        .map(lower)
        .collect();
    let encoded = page.encode(&lowered);
    let mut table = [0u8; 256];
    for b in 1..=255u8 {
        table[usize::from(b)] = if kept(b) {
            b
        } else {
            // Every page lower-cases its single bytes to single bytes.
            encoded[usize::from(b) - 1]
        };
    }
    table
}

#[cfg(test)]
mod tests {
    use super::*;

    fn page(n: u16) -> CodePage {
        CodePage::new(n).unwrap()
    }

    fn named(runtime: Runtime, n: u16) -> Fold {
        Fold::new(
            CaseFolding {
                runtime,
                locale: CLocale::Named(page(n)),
            },
            page(1252),
        )
    }

    #[test]
    fn single_bytes_lower_case_to_single_bytes_in_every_ansi_page() {
        for n in [
            874, 932, 936, 949, 950, 1250, 1251, 1252, 1253, 1254, 1255, 1256, 1257, 1258,
        ] {
            let p = page(n);
            let source: Vec<u8> = (1..=255u8)
                .map(|b| if p.is_lead_byte(b) { b' ' } else { b })
                .collect();
            let lowered: Vec<u16> = p
                .decode_lossy_units(&source)
                .into_iter()
                .map(lower)
                .collect();
            assert_eq!(p.encode(&lowered).len(), 255, "{n}");
        }
    }

    #[test]
    fn byte_tables_and_uppercase_sets() {
        let ms = named(Runtime::Microsoft, 1252);
        let t = ms.table.unwrap();
        assert_eq!(t[0xC0], 0xE0);
        assert_eq!(t[0xD7], 0xD7);
        assert_eq!(t[0x8A], 0x9A);
        assert_eq!(t[0x9F], 0xFF);
        let counts = [
            (874, 26),
            (1250, 66),
            (1251, 73),
            (1252, 60),
            (1253, 59),
            (1254, 59),
            (1255, 26),
            (1256, 27),
            (1257, 59),
            (1258, 55),
            (932, 26),
            (936, 26),
            (949, 26),
            (950, 26),
        ];
        for (n, count) in counts {
            let f = named(Runtime::Wine, n);
            assert_eq!(f.upper.iter().filter(|&&u| u).count(), count, "{n}");
        }
        let wine = named(Runtime::Wine, 1251);
        assert_eq!(wine.narrow(0xC0), 0xE0);
        assert_eq!(wine.narrow(0xA8), 0xB8);
        let wine = named(Runtime::Wine, 1254);
        assert_eq!(wine.narrow(0xDD), 0xDD);
        assert_eq!(wine.narrow(0xC7), 0xE7);
        let t932 = named(Runtime::Microsoft, 932).table.unwrap();
        assert_eq!(t932[0x81], 0x81);
        let wine = named(Runtime::Wine, 932);
        assert_eq!(wine.narrow(0xB1), 0xB1);
    }

    #[test]
    fn wide_fold() {
        let ascii = Fold::new(CaseFolding::default(), page(1252));
        assert_eq!(ascii.wide(0xC0), 0xC0);
        assert_eq!(ascii.wide(u16::from(b'Q')), u16::from(b'q'));
        let ms = named(Runtime::Microsoft, 1252);
        assert!(ms.equal(&[0xC0, 0x5C], &[0xE0, 0x5C]));
        assert_eq!(ms.wide(0x0130), 0x0130);
        assert_eq!(ms.wide(0x0410), 0x0430);
        assert_eq!(ms.wide(0xD801), 0xD801);
        // Under a Japanese locale the byte table does not fold 0xC0.
        assert_eq!(named(Runtime::Microsoft, 932).wide(0xC0), 0xC0);
        assert_eq!(named(Runtime::Wine, 932).wide(0xC0), 0xE0);
    }

    #[test]
    fn narrow_fold_of_units_from_0x100() {
        let ms = named(Runtime::Microsoft, 1252);
        assert_eq!(ms.narrow(0x0141), 0x61);
        assert_eq!(ms.narrow(0x0161), 0x61);
        assert_eq!(ms.narrow(0x01C0), 0xE0);
        assert_eq!(ms.narrow(0x4E00), 0x00);
        let ms = named(Runtime::Microsoft, 932);
        assert_eq!(ms.narrow(0x8120), 0x8120);
        assert_eq!(ms.narrow(0x8540), 0x8540);
        assert_eq!(ms.narrow(0x8260), 0x8281);
        assert_eq!(ms.narrow(0xED40), 0xFA5C);
        assert_eq!(ms.narrow(0x8790), 0x81E0);
        assert_eq!(ms.narrow(0xFA40), 0xFA40);
        assert_eq!(ms.narrow(0x0181), 0x0181);
        assert_eq!(ms.narrow(0x0141), 0x61);
        let wine = named(Runtime::Wine, 932);
        assert_eq!(wine.narrow(0x8260), 0x8182);
        assert_eq!(wine.narrow(0xED40), 0x5CFA);
        assert_eq!(wine.narrow(0x8790), 0xE081);
        let ms = named(Runtime::Microsoft, 65001);
        assert_eq!(ms.narrow(0xC8BA), 0xE2B1);
        assert_eq!(ms.narrow(0xC380), 0xC3A0);
        let wine = named(Runtime::Wine, 65001);
        assert_eq!(wine.narrow(0xC8BA), 0xC8BA);
        assert_eq!(wine.narrow(0xC380), 0xA0C3);
        // Back at "C": the low byte in the system ANSI page, never two bytes.
        let back = Fold::new(
            CaseFolding {
                runtime: Runtime::Microsoft,
                locale: CLocale::BackToC,
            },
            page(1252),
        );
        assert_eq!(back.narrow(0xC0), 0xC0);
        assert_eq!(back.narrow(0x0141), 0x61);
        assert_eq!(back.narrow(0x01C0), 0xE0);
        let never = Fold::new(CaseFolding::default(), page(1252));
        assert_eq!(never.narrow(0x0141), 0x0141);
    }
}
