//! Identifier rules shared by the user-interface collections.
//!
//! Command definitions, command inputs, toolbar panels, drop-downs, split buttons and
//! workspaces validate their ids with one rule (core-app-ui.md §6.2): the whole id must be
//! made of ASCII letters, ASCII digits, underscore, hyphen and space, repeated zero or more
//! times. So `a-b` and `a b` are accepted, the empty id is accepted, and `a.b`, non-ASCII
//! letters and every other punctuation are rejected.
//!
//! Separators, drop-downs and split buttons created without an id get a generated one: a
//! random UUID written as 36 characters, each byte as two lower-case hex digits with a
//! hyphen after bytes 4, 6, 8 and 10 and no braces (§6.3).

use std::collections::hash_map::RandomState;
use std::hash::{BuildHasher, Hasher};
use std::sync::atomic::{AtomicU64, Ordering};

/// Whether `id` passes the shared id rule.
#[must_use]
pub fn is_valid_id(id: &str) -> bool {
    id.bytes()
        .all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-' || b == b' ')
}

/// A fresh random id in the canonical UUID text form.
#[must_use]
pub fn generate_id() -> String {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let mut bytes = [0u8; 16];
    for (k, chunk) in bytes.chunks_mut(8).enumerate() {
        let mut h = RandomState::new().build_hasher();
        h.write_u64(COUNTER.fetch_add(1, Ordering::Relaxed));
        h.write_usize(k);
        if let Ok(t) = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH) {
            h.write_u128(t.as_nanos());
        }
        chunk.copy_from_slice(&h.finish().to_le_bytes());
    }
    // Version 4 and the RFC variant, as random UUIDs carry.
    bytes[6] = (bytes[6] & 0x0f) | 0x40;
    bytes[8] = (bytes[8] & 0x3f) | 0x80;
    uuid_text(&bytes)
}

/// The text form of 16 UUID bytes.
#[must_use]
pub fn uuid_text(bytes: &[u8; 16]) -> String {
    let mut out = String::with_capacity(36);
    for (i, b) in bytes.iter().enumerate() {
        if matches!(i, 4 | 6 | 8 | 10) {
            out.push('-');
        }
        out.push_str(&format!("{b:02x}"));
    }
    out
}

/// Whether `text` has the shape of a generated id.
#[must_use]
pub fn is_uuid_text(text: &str) -> bool {
    let b = text.as_bytes();
    b.len() == 36
        && b.iter().enumerate().all(|(i, c)| {
            if matches!(i, 8 | 13 | 18 | 23) {
                *c == b'-'
            } else {
                c.is_ascii_digit() || (b'a'..=b'f').contains(c)
            }
        })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn id_rule() {
        for ok in ["", "a", "A9_z", "a-b", "a b", "Solid Create-Panel_2"] {
            assert!(is_valid_id(ok), "{ok:?}");
        }
        for bad in ["a.b", "a/b", "é", "a:b", "a\tb", "a+b", "(x)"] {
            assert!(!is_valid_id(bad), "{bad:?}");
        }
    }

    #[test]
    fn uuid_text_layout() {
        let bytes: [u8; 16] = [
            0x0f, 0x3c, 0x2a, 0x9e, 0x5b, 0x7d, 0x4c, 0x11, 0x9a, 0x20, 0x3e, 0x4f, 0x5a, 0x6b,
            0x7c, 0x8d,
        ];
        assert_eq!(uuid_text(&bytes), "0f3c2a9e-5b7d-4c11-9a20-3e4f5a6b7c8d");
        let a = generate_id();
        let b = generate_id();
        assert!(is_uuid_text(&a) && is_uuid_text(&b));
        assert_ne!(a, b);
        assert!(!is_uuid_text("0F3C2A9E-5B7D-4C11-9A20-3E4F5A6B7C8D"));
        assert!(!is_uuid_text("{0f3c2a9e-5b7d-4c11-9a20-3e4f5a6b7c8d}"));
    }
}
