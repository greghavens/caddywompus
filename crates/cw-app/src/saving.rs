//! Writing a file the user chose: whole or not at all, and over another file only when the
//! user agreed to replace that file.

use std::fmt::Display;
use std::path::{Path, PathBuf};

use cw_design::export::place::{Allowed, Consent, PlaceError, place, place_all};

/// Asks whether files may be replaced.
pub(crate) type Ask<'a> = &'a mut dyn FnMut(&[PathBuf]) -> bool;

/// Asks in a dialog of the desktop whether the files may be replaced.
pub(crate) fn confirm(files: &[PathBuf]) -> bool {
    let names: Vec<String> = files.iter().map(|f| f.display().to_string()).collect();
    rfd::MessageDialog::new()
        .set_level(rfd::MessageLevel::Warning)
        .set_title("Replace files")
        .set_description(format!("Already there:\n{}\n\nReplace?", names.join("\n")))
        .set_buttons(rfd::MessageButtons::YesNo)
        .show()
        == rfd::MessageDialogResult::Yes
}

/// A file to write, with what may be replaced by it.
#[derive(Clone, Debug)]
pub(crate) struct Target {
    pub(crate) path: PathBuf,
    pub(crate) consent: Consent,
}

/// The file a save dialog has just returned or a script names: the one that exists under
/// that very name now is the one the user means to replace.
impl From<PathBuf> for Target {
    fn from(path: PathBuf) -> Self {
        Self {
            consent: Consent::of([&path]),
            path,
        }
    }
}

impl Target {
    /// The target under another name, for a dialog's answer that lacks its ending. The
    /// answer says nothing of a file under the new name.
    pub(crate) fn renamed(self, name: impl FnOnce(PathBuf) -> PathBuf) -> Self {
        Self {
            path: name(self.path),
            consent: self.consent,
        }
    }

    /// Writes the file, and those that go beside it, with `make`, which gets a temporary
    /// path of the same name. Files in the way are asked about, those that turn up while
    /// `make` is at work among them.
    pub(crate) fn write<T, E: Display>(
        mut self,
        ask: Ask<'_>,
        mut make: impl FnMut(&Path) -> Result<T, E>,
    ) -> Result<(T, PathBuf), String> {
        let first = self.consent.refused([&self.path]);
        settle(&mut self.consent, first, ask, |consent| {
            place(&self.path, Allowed::Consent(consent), &mut make)
        })
        .map(|(made, _)| (made, self.path))
    }
}

/// Fills `folder` with the files `make` writes into a temporary folder. Files in the way
/// are asked about.
pub(crate) fn fill<T, E: Display>(
    folder: &Path,
    ask: Ask<'_>,
    mut make: impl FnMut(&Path) -> Result<T, E>,
) -> Result<(T, Vec<PathBuf>), String> {
    settle(&mut Consent::default(), Vec::new(), ask, |consent| {
        place_all(folder, Allowed::Consent(consent), &mut make)
    })
}

/// Runs `write` until nothing is in the way that was not asked about.
fn settle<T, E: Display>(
    consent: &mut Consent,
    mut in_the_way: Vec<PathBuf>,
    ask: Ask<'_>,
    mut write: impl FnMut(&Consent) -> Result<(T, Vec<PathBuf>), PlaceError<E>>,
) -> Result<(T, Vec<PathBuf>), String> {
    loop {
        if !in_the_way.is_empty() {
            // The answer is for the files that are there as the question is put.
            let asked = Consent::of(&in_the_way);
            if !ask(&in_the_way) {
                return Err(PlaceError::<E>::InTheWay(in_the_way).to_string());
            }
            consent.extend(asked);
        }
        match write(consent) {
            Ok(done) => return Ok(done),
            Err(PlaceError::InTheWay(files)) => in_the_way = files,
            Err(e) => return Err(e.to_string()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_files_the_user_was_asked_about_are_replaced() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("a.pdf");
        let read = || std::fs::read_to_string(&path).unwrap();
        let make = |p: &Path| std::fs::write(p, "new");
        // A free name is written without a question.
        let free = Target::from(path.clone());
        free.write(&mut |_| panic!("nothing to ask"), make).unwrap();
        // The dialog asked about the file it returned.
        std::fs::write(&path, "old").unwrap();
        let picked = Target::from(path.clone());
        picked.write(&mut |_| panic!("asked before"), make).unwrap();
        assert_eq!(read(), "new");
        // Not about the one under the name with the ending.
        std::fs::write(&path, "precious").unwrap();
        let bare = || Target::from(dir.path().join("a")).renamed(|p| p.with_extension("pdf"));
        let mut asked = Vec::new();
        let r = bare().write(
            &mut |files| {
                asked.extend_from_slice(files);
                false
            },
            make,
        );
        assert!(r.is_err());
        assert_eq!(
            (read().as_str(), &asked[..]),
            ("precious", &[path.clone()][..])
        );
        // One that turns up while the file is made is asked about, and only then replaced.
        std::fs::remove_file(&path).unwrap();
        let mut times = 0;
        let r = Target::from(path.clone()).write(&mut |_| false, |p| {
            times += 1;
            std::fs::write(&path, "precious")?;
            make(p)
        });
        assert!(r.is_err());
        assert_eq!((read().as_str(), times), ("precious", 1));
        bare().write(&mut |_| true, make).unwrap();
        assert_eq!(read(), "new");
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 1);
    }
}
