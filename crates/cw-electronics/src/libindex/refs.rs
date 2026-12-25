//! Opaque references to indexed components and packages.
//!
//! A component reference is `c1:` followed by the library type, the library
//! location (its path for local libraries, its URN otherwise), the device-set
//! name, the device (package variant) name and the technology, each
//! percent-encoded as UTF-8 and joined with `|`. A package reference is `p1:`
//! with the library type, location and package name.

/// Percent-encodes UTF-8: letters, digits and `-._~` stay, every other byte
/// becomes `%XX` (upper-case hex).
pub fn percent_encode(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for b in s.bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'.' | b'_' | b'~') {
            out.push(b as char);
        } else {
            out.push_str(&format!("%{b:02X}"));
        }
    }
    out
}

/// Decodes `%XX` sequences; `None` on a malformed sequence or invalid UTF-8.
pub fn percent_decode(s: &str) -> Option<String> {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%' {
            let h = s.get(i + 1..i + 3)?;
            out.push(u8::from_str_radix(h, 16).ok()?);
            i += 3;
        } else {
            out.push(b[i]);
            i += 1;
        }
    }
    String::from_utf8(out).ok()
}

fn join(prefix: &str, parts: &[&str]) -> String {
    let enc: Vec<String> = parts.iter().map(|p| percent_encode(p)).collect();
    format!("{prefix}{}", enc.join("|"))
}

/// The reference of a component (device set, device, technology).
pub fn component_ref(
    libtype: &str,
    location: &str,
    deviceset: &str,
    device: &str,
    technology: &str,
) -> String {
    join("c1:", &[libtype, location, deviceset, device, technology])
}

/// The reference of a package.
pub fn package_ref(libtype: &str, location: &str, package: &str) -> String {
    join("p1:", &[libtype, location, package])
}

/// The parts of a reference with the given prefix (`c1:` or `p1:`) and part
/// count; `None` when it is not such a reference.
pub fn split_ref(r: &str, prefix: &str, parts: usize) -> Option<Vec<String>> {
    let body = r.strip_prefix(prefix)?;
    let v: Option<Vec<String>> = body.split('|').map(percent_decode).collect();
    let v = v?;
    (v.len() == parts).then_some(v)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodes_like_the_index() {
        assert_eq!(
            component_ref("ltLocalPath", "C:/Program Files/x.lbr", "RPI_PICO", "", "2"),
            "c1:ltLocalPath|C%3A%2FProgram%20Files%2Fx.lbr|RPI_PICO||2"
        );
        assert_eq!(
            package_ref("ltLocalPath", "a b", "PI-PICO"),
            "p1:ltLocalPath|a%20b|PI-PICO"
        );
        assert_eq!(
            split_ref("p1:ltLocalPath|a%20b|PI-PICO", "p1:", 3).unwrap(),
            vec!["ltLocalPath", "a b", "PI-PICO"]
        );
    }
}
