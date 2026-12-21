//! Atom references: the little-endian base-64 positional code SPD documents use for every
//! element name, attribute name, attribute value and text inside `<spd>` / `<metaspd>`.
//!
//! The alphabet is `.0123456789A…Z_a…z` (64 symbols, `'.'` = 0, `'0'` = 1, …, `'z'` = 63) and
//! the **first character is the least significant digit**: `z` = 63, `.0` = 64, `00` = 65,
//! `.1` = 128. Because names can start with a digit or `.`, the encoded document is not
//! well-formed XML (see [`crate::document`]).

/// The 64-symbol alphabet, in digit-value order.
pub const ALPHABET: &[u8; 64] = b".0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ_abcdefghijklmnopqrstuvwxyz";

/// Digit value of an alphabet byte, or `None` when the byte is not in the alphabet.
pub fn digit(byte: u8) -> Option<u32> {
    ALPHABET.iter().position(|&c| c == byte).map(|p| p as u32)
}

/// Decode an atom reference to its index.
///
/// Errors when any byte is outside the alphabet, or when the reference does not fit the
/// positional arithmetic: every step is checked, so a long reference padded with zero digits
/// cannot overflow `u64` (which would panic in checked builds and silently mis-resolve in
/// wrapping builds). The defined rule is that the running `scale` must stay representable:
/// references longer than ten digits are always rejected, and shorter ones must decode to at
/// most `u32::MAX` (atom table indices observed in the shipped libraries are far below this;
/// an out-of-range reference is a container error, see the reader's handling in
/// [`crate::spd`]). Canonical references from [`encode`] never pad beyond the minimum width.
pub fn decode(reference: &[u8]) -> Result<u32, DecodeError> {
    let mut value: u64 = 0;
    let mut scale: u64 = 1;
    for &byte in reference {
        let d = digit(byte).ok_or(DecodeError::BadSymbol(byte))?;
        let term = u64::from(d)
            .checked_mul(scale)
            .ok_or(DecodeError::OutOfRange)?;
        value = value.checked_add(term).ok_or(DecodeError::OutOfRange)?;
        scale = scale.checked_mul(64).ok_or(DecodeError::OutOfRange)?;
        if value > u32::MAX as u64 {
            return Err(DecodeError::OutOfRange);
        }
    }
    Ok(value as u32)
}

/// Encode an atom index as its reference bytes (first character least significant).
pub fn encode(index: u32) -> Vec<u8> {
    let mut v = index;
    let mut out = Vec::new();
    loop {
        out.push(ALPHABET[(v % 64) as usize]);
        v /= 64;
        if v == 0 {
            return out;
        }
    }
}

/// Unescape the five named XML entities in `text`, in a single left-to-right pass (already
/// unescaped output is not re-scanned, so `&amp;lt;` decodes to `&lt;`, not `<`).
///
/// Shared by the XML side-car reader ([`crate::xmlmini`]) and the atom-document layer.
pub fn xml_unescape(text: &str) -> String {
    if !text.contains('&') {
        return text.to_string();
    }
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(pos) = rest.find('&') {
        out.push_str(&rest[..pos]);
        let after = &rest[pos + 1..];
        let (name, len) = match after.find(';') {
            Some(semi) => (&after[..semi], semi + 1),
            None => {
                out.push('&');
                rest = after;
                continue;
            }
        };
        match name {
            "amp" => out.push('&'),
            "lt" => out.push('<'),
            "gt" => out.push('>'),
            "quot" => out.push('"'),
            "apos" => out.push('\''),
            _ => {
                // Unknown entity: keep it verbatim (the documents in scope use only the five).
                out.push('&');
                out.push_str(name);
                out.push(';');
            }
        }
        rest = &rest[pos + 1 + len..];
    }
    out.push_str(rest);
    out
}

/// Errors that can occur while decoding an atom reference.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DecodeError {
    /// A byte outside the alphabet.
    BadSymbol(u8),
    /// The decoded index exceeds `u32::MAX`.
    OutOfRange,
}

impl std::fmt::Display for DecodeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            DecodeError::BadSymbol(b) => {
                write!(f, "atom reference contains non-alphabet byte {b:#04x}")
            }
            DecodeError::OutOfRange => write!(f, "atom reference decodes beyond u32::MAX"),
        }
    }
}

impl std::error::Error for DecodeError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn alphabet_layout() {
        assert_eq!(digit(b'.'), Some(0));
        assert_eq!(digit(b'0'), Some(1));
        assert_eq!(digit(b'9'), Some(10));
        assert_eq!(digit(b'A'), Some(11));
        assert_eq!(digit(b'Z'), Some(36));
        assert_eq!(digit(b'_'), Some(37));
        assert_eq!(digit(b'a'), Some(38));
        assert_eq!(digit(b'z'), Some(63));
        assert_eq!(digit(b'!'), None);
        assert_eq!(digit(b' '), None);
    }

    #[test]
    fn documented_examples() {
        assert_eq!(decode(b"z").unwrap(), 63);
        assert_eq!(decode(b".0").unwrap(), 64);
        assert_eq!(decode(b"00").unwrap(), 65);
        assert_eq!(decode(b".1").unwrap(), 128);
    }

    #[test]
    fn round_trip() {
        for v in [0u32, 1, 63, 64, 65, 128, 4095, 4096, 22_359, u32::MAX] {
            let encoded = encode(v);
            assert_eq!(decode(&encoded).unwrap(), v, "value {v}");
        }
    }

    #[test]
    fn encode_width() {
        assert_eq!(encode(0), vec![b'.']);
        assert_eq!(encode(63), vec![b'z']);
        assert_eq!(encode(64), vec![b'.', b'0']);
        // u32::MAX needs six base-64 digits (five full 6-bit groups of 1s plus a top group
        // of two 1-bits, digit value 3 = `2` in the alphabet `.0123456789…`); least
        // significant digit first.
        assert_eq!(encode(u32::MAX), vec![b'z', b'z', b'z', b'z', b'z', b'2']);
    }

    #[test]
    fn rejects_bad_symbols() {
        assert_eq!(decode(b"a b"), Err(DecodeError::BadSymbol(b' ')));
        assert_eq!(decode(b"!"), Err(DecodeError::BadSymbol(b'!')));
    }

    #[test]
    fn rejects_out_of_range() {
        // 6 sixes = 64^6 - 1 > u32::MAX
        assert_eq!(decode(b"zzzzzz"), Err(DecodeError::OutOfRange));
    }

    #[test]
    fn long_references_cannot_overflow_the_scale() {
        // Zero-digit padding (the alphabet's '0' is digit 1, '.' is digit 0) grows the scale
        // by 64 per digit; the old unchecked `scale *= 64` panicked at 64^11 in checked
        // builds and mis-resolved in wrapping builds.
        let ten_zeros = vec![b'.'; 10];
        assert_eq!(decode(&ten_zeros), Ok(0), "ten digits still fit the scale");
        let eleven_zeros = vec![b'.'; 11];
        assert_eq!(
            decode(&eleven_zeros),
            Err(DecodeError::OutOfRange),
            "an eleventh digit pushes the scale past u64"
        );
        // A long reference with a significant top digit is out of range as well.
        assert_eq!(decode(b"zzzzzzzzzzz"), Err(DecodeError::OutOfRange));
        // The largest canonical width (u32::MAX, six digits) still decodes.
        assert_eq!(decode(&encode(u32::MAX)).unwrap(), u32::MAX);
    }

    #[test]
    fn xml_unescape_handles_the_five_entities() {
        assert_eq!(
            xml_unescape("a &amp; b &lt;c&gt; &quot;d&quot; &apos;e&apos;"),
            "a & b <c> \"d\" 'e'"
        );
        // Single pass: no re-scanning of unescaped output.
        assert_eq!(xml_unescape("&amp;lt;"), "&lt;");
        // Unknown entities and bare ampersands pass through.
        assert_eq!(xml_unescape("a &unknown; b & c"), "a &unknown; b & c");
        assert_eq!(xml_unescape("no entities"), "no entities");
    }
}
