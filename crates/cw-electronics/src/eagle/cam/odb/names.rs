//! Name rules of ODB++ entities and objects.
//!
//! * An **entity name** (product model, step, layer, symbol) has 1 to 64
//!   characters from `a-z`, `0-9`, `-`, `_`, `.` and `+`; it does not start with
//!   `.`, `-` or `+` and does not end with `.`.
//! * An **object name** (component, net, package) has 1 to 100 characters, none
//!   of them a semicolon or white space.

/// Whether `s` is a valid entity name; `allow_empty` decides the empty string.
pub fn is_valid_entity_name_with(s: &str, allow_empty: bool) -> bool {
    if s.is_empty() {
        return allow_empty;
    }
    let chars: Vec<char> = s.chars().collect();
    if chars.len() > 64 {
        return false;
    }
    if !chars
        .iter()
        .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || matches!(c, '-' | '_' | '.' | '+'))
    {
        return false;
    }
    !matches!(chars[0], '.' | '-' | '+') && chars[chars.len() - 1] != '.'
}

/// Whether `s` is a valid, non-empty entity name.
pub fn is_valid_entity_name(s: &str) -> bool {
    is_valid_entity_name_with(s, false)
}

/// Whether `s` is a valid object name.
pub fn is_valid_object_name(s: &str) -> bool {
    let n = s.chars().count();
    n > 0 && n <= 100 && !s.chars().any(|c| c == ';' || c.is_whitespace())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn entity_names() {
        assert!(is_valid_entity_name("comp_+_top"));
        assert!(is_valid_entity_name("through_+_hole"));
        assert!(!is_valid_entity_name("Top"));
        assert!(!is_valid_entity_name(".a"));
        assert!(!is_valid_entity_name("-a"));
        assert!(!is_valid_entity_name("+a"));
        assert!(!is_valid_entity_name("a."));
        assert!(!is_valid_entity_name(""));
        assert!(is_valid_entity_name_with("", true));
        assert!(is_valid_entity_name(&"a".repeat(64)));
        assert!(!is_valid_entity_name(&"a".repeat(65)));
    }

    #[test]
    fn object_names() {
        assert!(is_valid_object_name("R1"));
        assert!(is_valid_object_name("N$1"));
        assert!(!is_valid_object_name("a b"));
        assert!(!is_valid_object_name("a;b"));
        assert!(!is_valid_object_name(""));
        assert!(!is_valid_object_name(&"x".repeat(101)));
    }
}
