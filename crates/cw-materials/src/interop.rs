//! The crate's own names for the files it shares with the material library tools: the
//! library package file extension, the package's manifest member and the shared-data folder.

/// The library package file extension, with its leading dot.
pub const LIBRARY_EXTENSION: &str = ".matlib";

/// The top-level manifest member of a library package.
pub const PACKAGE_MANIFEST: &str = crate::matlib::names::DESIGN_PACKAGE;

/// The folder under the Windows shared and local application-data folders.
pub const SHARED_FOLDER: &str = "caddywompus";

/// A library package file name: `stem` followed by [`LIBRARY_EXTENSION`].
#[must_use]
pub fn library_file(stem: &str) -> String {
    format!("{stem}{LIBRARY_EXTENSION}")
}
