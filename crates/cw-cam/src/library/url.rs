//! Library URLs: `scheme://path` strings naming a library root, a folder or an asset.
//!
//! A URL without `://` has an empty scheme and the whole text as its path. Paths use `/` as the
//! separator; a trailing separator is ignored when the URL is resolved.

/// A parsed library URL.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct LibraryUrl {
    /// The scheme before `://` (empty when the text has none).
    pub scheme: String,
    /// The path after `://`, without leading or trailing separators.
    pub path: String,
    /// Whether the text had a `://` separator.
    pub has_scheme: bool,
}

impl LibraryUrl {
    /// Parses a URL text.
    #[must_use]
    pub fn parse(text: &str) -> LibraryUrl {
        match text.find("://") {
            Some(i) => LibraryUrl {
                scheme: text[..i].to_string(),
                path: text[i + 3..].trim_matches('/').to_string(),
                has_scheme: true,
            },
            None => LibraryUrl {
                scheme: String::new(),
                path: text.trim_matches('/').to_string(),
                has_scheme: false,
            },
        }
    }

    /// A root URL (`scheme://`).
    #[must_use]
    pub fn root(scheme: &str) -> LibraryUrl {
        LibraryUrl {
            scheme: scheme.to_string(),
            path: String::new(),
            has_scheme: true,
        }
    }

    /// Whether the URL names the root of its scheme.
    #[must_use]
    pub fn is_root(&self) -> bool {
        self.has_scheme && self.path.is_empty()
    }

    /// The path components.
    #[must_use]
    pub fn components(&self) -> Vec<&str> {
        if self.path.is_empty() {
            Vec::new()
        } else {
            self.path.split('/').filter(|c| !c.is_empty()).collect()
        }
    }

    /// The last path component (empty for a root).
    #[must_use]
    pub fn leaf(&self) -> &str {
        self.path.rsplit('/').next().unwrap_or("")
    }

    /// The URL of a child named `name`.
    #[must_use]
    pub fn join(&self, name: &str) -> LibraryUrl {
        let path = if self.path.is_empty() {
            name.to_string()
        } else {
            format!("{}/{}", self.path, name)
        };
        LibraryUrl {
            scheme: self.scheme.clone(),
            path,
            has_scheme: self.has_scheme,
        }
    }

    /// The parent URL (a root's parent is the root itself).
    #[must_use]
    pub fn parent(&self) -> LibraryUrl {
        let path = match self.path.rfind('/') {
            Some(i) => self.path[..i].to_string(),
            None => String::new(),
        };
        LibraryUrl {
            scheme: self.scheme.clone(),
            path,
            has_scheme: self.has_scheme,
        }
    }
}

impl std::fmt::Display for LibraryUrl {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.has_scheme {
            write!(f, "{}://{}", self.scheme, self.path)
        } else {
            f.write_str(&self.path)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_and_format() {
        let u = LibraryUrl::parse("user://pA/sub b/");
        assert_eq!(u.scheme, "user");
        assert_eq!(u.path, "pA/sub b");
        assert_eq!(u.to_string(), "user://pA/sub b");
        assert_eq!(u.leaf(), "sub b");
        assert_eq!(u.parent().to_string(), "user://pA");
        assert!(LibraryUrl::parse("system://").is_root());
        let bare = LibraryUrl::parse("user");
        assert!(!bare.has_scheme);
        assert_eq!(bare.to_string(), "user");
        assert_eq!(LibraryUrl::root("user").join("x").to_string(), "user://x");
    }
}
