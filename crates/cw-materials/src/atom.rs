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

/// The decoded value that means "no string": it resolves to empty text rather than to a
/// table entry. Six `z` digits (and the canonical encoding of `u32::MAX`) decode to it.
pub const NO_STRING: u32 = u32::MAX;

/// Decode an atom reference to its index.
///
/// The reference is read from its last character to its first, each step computing
/// `value * 64 + digit` in 32-bit wrapping arithmetic, which is the same as the
/// little-endian positional value modulo 2^32: references longer than six digits wrap
/// silently instead of failing. An empty reference decodes to 0 (atom 0). An ASCII byte
/// outside the alphabet counts as digit value 255 (it corrupts the higher digits rather than
/// failing). A non-ASCII byte is an error. Whether the index is inside the table is the document layer's check; [`NO_STRING`]
/// is the one out-of-table value with a meaning.
pub fn decode(reference: &[u8]) -> Result<u32, DecodeError> {
    let mut value: u32 = 0;
    for &byte in reference.iter().rev() {
        if !byte.is_ascii() {
            return Err(DecodeError::BadSymbol(byte));
        }
        let d = digit(byte).unwrap_or(INVALID_DIGIT);
        value = value.wrapping_mul(64).wrapping_add(d);
    }
    Ok(value)
}

/// The digit value an ASCII byte outside the alphabet decodes as.
pub const INVALID_DIGIT: u32 = 255;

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
    /// A non-ASCII byte.
    BadSymbol(u8),
}

impl std::fmt::Display for DecodeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            DecodeError::BadSymbol(b) => {
                write!(f, "atom reference contains non-ASCII byte {b:#04x}")
            }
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
    fn invalid_ascii_is_digit_255_and_non_ascii_is_rejected() {
        assert_eq!(decode(b"!"), Ok(255));
        // `a b` read last to first: 'b' (39), ' ' (255), 'a' (38): (39*64 + 255)*64 + 38.
        assert_eq!(decode(b"a b"), Ok((39 * 64 + 255) * 64 + 38));
        assert_eq!(decode(b"\x80"), Err(DecodeError::BadSymbol(0x80)));
        assert_eq!(decode(b"z\xff"), Err(DecodeError::BadSymbol(0xff)));
    }

    #[test]
    fn empty_reference_is_atom_zero() {
        assert_eq!(decode(b""), Ok(0));
    }

    #[test]
    fn six_top_digits_are_the_no_string_value() {
        // 64^6 - 1 wraps to 0xFFFFFFFF in 32-bit arithmetic.
        assert_eq!(decode(b"zzzzzz"), Ok(NO_STRING));
        assert_eq!(decode(&encode(u32::MAX)), Ok(NO_STRING));
    }

    #[test]
    fn long_references_wrap_silently() {
        // Leading (least significant) digits beyond the sixth still count, modulo 2^32.
        let ten_zeros = vec![b'.'; 10];
        assert_eq!(decode(&ten_zeros), Ok(0));
        // `.` x 6 then `0` (digit 1) is 64^6 = 2^36, which wraps to 0.
        assert_eq!(decode(b"......0"), Ok(0));
        // `0` (digit 1) at position 5 is 64^5 = 2^30; doubled by `1` (digit 2) it is 2^31.
        assert_eq!(decode(b".....1"), Ok(1 << 31));
        // Eleven top digits: (64^11 - 1) mod 2^32 = 0xFFFFFFFF.
        assert_eq!(decode(b"zzzzzzzzzzz"), Ok(NO_STRING));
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
