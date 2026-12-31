//! Putting written files in place: the files are made beside their targets under a
//! temporary folder and moved to their names once they are whole, without taking the
//! place of a file nobody agreed to replace.

use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::{fmt, fs, io};

/// The files a write may replace.
#[derive(Clone, Copy, Debug)]
pub enum Allowed<'a> {
    /// Any file that is there.
    Any,
    /// These files only.
    Only(&'a [PathBuf]),
}

impl Allowed<'_> {
    fn holds(self, file: &Path) -> bool {
        match self {
            Self::Any => true,
            Self::Only(files) => files.iter().any(|f| f == file),
        }
    }
}

/// Why nothing was put in place.
#[derive(Debug)]
pub enum PlaceError<E> {
    /// Writing the files failed.
    Write(E),
    /// These files exist and may not be replaced.
    InTheWay(Vec<PathBuf>),
    /// The folder of the target takes no temporary folder.
    Folder(PathBuf, io::Error),
    /// A finished file could not be moved to its name.
    Move(PathBuf, io::Error),
}

impl<E: fmt::Display> fmt::Display for PlaceError<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Write(e) => e.fmt(f),
            Self::InTheWay(files) => {
                let names: Vec<_> = files.iter().map(|p| p.display().to_string()).collect();
                write!(f, "already there: {}", names.join(", "))
            }
            Self::Folder(p, e) | Self::Move(p, e) => write!(f, "{}: {e}", p.display()),
        }
    }
}

impl From<PlaceError<io::Error>> for io::Error {
    fn from(e: PlaceError<io::Error>) -> Self {
        match e {
            PlaceError::Write(e) | PlaceError::Folder(_, e) | PlaceError::Move(_, e) => e,
            PlaceError::InTheWay(_) => ErrorKind::AlreadyExists.into(),
        }
    }
}

/// A temporary folder that goes away with everything in it.
struct Stage(PathBuf);

impl Stage {
    fn beside(target: &Path) -> io::Result<Self> {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let parent = folder_of(target);
        loop {
            let n = NEXT.fetch_add(1, Ordering::Relaxed);
            let folder = parent.join(format!(".writing-{}-{n}", std::process::id()));
            match fs::create_dir(&folder) {
                Ok(()) => return Ok(Self(folder)),
                Err(e) if e.kind() == ErrorKind::AlreadyExists => {}
                Err(e) => return Err(e),
            }
        }
    }
}

impl Drop for Stage {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn folder_of(target: &Path) -> &Path {
    match target.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    }
}

/// Moves `from` to `to`, which must not exist.
fn move_new(from: &Path, to: &Path) -> io::Result<()> {
    match fs::hard_link(from, to) {
        Ok(()) => fs::remove_file(from),
        Err(e) if e.kind() == ErrorKind::AlreadyExists => Err(e),
        // A file system without links: the name is taken exclusively, then filled.
        Err(_) => {
            let mut out = fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(to)?;
            let copied = fs::File::open(from).and_then(|mut f| io::copy(&mut f, &mut out));
            if let Err(e) = copied {
                drop(out);
                let _ = fs::remove_file(to);
                return Err(e);
            }
            Ok(())
        }
    }
}

/// Moves `from` over `to`, keeping the permissions `to` has and a second name for its
/// old content at `kept`.
fn move_over(from: &Path, to: &Path, kept: &Path) -> io::Result<()> {
    if let Ok(old) = fs::metadata(to) {
        if old.permissions().readonly() {
            return Err(ErrorKind::PermissionDenied.into());
        }
        fs::set_permissions(from, old.permissions())?;
        if fs::hard_link(to, kept).is_err() {
            fs::copy(to, kept)?;
        }
    }
    fs::rename(from, to)
}

/// Runs `write` with a path of the name `target` has, in a temporary folder beside it, and
/// then puts every file it made there beside `target` under the same names. Returns what
/// `write` returned and the files, in place, in the order of their names with `target`
/// first. Either all of them are put in place or none is.
///
/// # Errors
/// The error of `write`; a file in the way that `allowed` does not hold, whenever it
/// appeared; or a folder that cannot be written.
pub fn place<T, E>(
    target: &Path,
    allowed: Allowed<'_>,
    write: impl FnOnce(&Path) -> Result<T, E>,
) -> Result<(T, Vec<PathBuf>), PlaceError<E>> {
    let folder = |e| PlaceError::Folder(folder_of(target).to_path_buf(), e);
    let name = target
        .file_name()
        .ok_or_else(|| folder(io::Error::from(ErrorKind::InvalidInput)))?;
    let stage = Stage::beside(target).map_err(folder)?;
    let made = write(&stage.0.join(name)).map_err(PlaceError::Write)?;
    let mut files = Vec::new();
    for entry in fs::read_dir(&stage.0).map_err(folder)? {
        let from = entry.map_err(folder)?.path();
        if from.is_file()
            && let Some(name) = from.file_name()
        {
            let to = target.with_file_name(name);
            files.push((from, to));
        }
    }
    files.sort_by(|a, b| (a.1 != target, &a.1).cmp(&(b.1 != target, &b.1)));
    let there = |p: &Path| fs::symlink_metadata(p).is_ok();
    let in_the_way: Vec<PathBuf> = files
        .iter()
        .filter(|(_, to)| there(to) && !allowed.holds(to))
        .map(|(_, to)| to.clone())
        .collect();
    if !in_the_way.is_empty() {
        return Err(PlaceError::InTheWay(in_the_way));
    }
    // New names first, as they may still be refused; what was done is undone when one is.
    let old = stage.0.join("old");
    fs::create_dir(&old).map_err(folder)?;
    let mut done: Vec<(PathBuf, Option<PathBuf>)> = Vec::new();
    let (over, new): (Vec<_>, Vec<_>) = files
        .iter()
        .enumerate()
        .partition(|(_, (_, to))| allowed.holds(to));
    for (k, (from, to)) in new.into_iter().chain(over) {
        let replaces = allowed.holds(to);
        // A link is followed: the file it names is the one replaced.
        let real = if replaces {
            fs::canonicalize(to).unwrap_or_else(|_| to.clone())
        } else {
            to.clone()
        };
        let kept = old.join(k.to_string());
        let moved = if !replaces {
            move_new(from, &real)
        } else if real.parent() == to.parent() || !there(to) {
            move_over(from, &real, &kept)
        } else {
            // The file may be on another file system: the new one is made beside it.
            Stage::beside(&real).and_then(|near| {
                let next = near.0.join("new");
                fs::copy(from, &next)?;
                move_over(&next, &real, &kept)
            })
        };
        if let Err(e) = moved {
            for (to, kept) in done.into_iter().rev() {
                let _ = match kept {
                    Some(kept) => {
                        fs::rename(&kept, &to).or_else(|_| fs::copy(&kept, &to).map(drop))
                    }
                    None => fs::remove_file(&to),
                };
            }
            return Err(if e.kind() == ErrorKind::AlreadyExists {
                PlaceError::InTheWay(vec![to.clone()])
            } else {
                PlaceError::Move(to.clone(), e)
            });
        }
        done.push((real, kept.exists().then_some(kept)));
    }
    Ok((made, files.into_iter().map(|(_, to)| to).collect()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn folder(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("cw-place-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        fs::create_dir_all(&d).unwrap();
        d
    }

    fn pair(path: &Path) -> io::Result<()> {
        fs::write(path, "new")?;
        fs::write(path.with_extension("side"), "new side")
    }

    fn names(d: &Path) -> Vec<String> {
        let mut v: Vec<String> = fs::read_dir(d)
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            .collect();
        v.sort();
        v
    }

    #[test]
    fn a_file_that_appears_while_writing_is_kept() {
        let d = folder("appears");
        let (main, side) = (d.join("a.main"), d.join("a.side"));
        fs::write(&main, "old").unwrap();
        let allowed = [main.clone()];
        let r = place(&main, Allowed::Only(&allowed), |p| {
            pair(p)?;
            // Someone else finishes a file of that name first.
            fs::write(&side, "precious")
        });
        assert!(matches!(r, Err(PlaceError::InTheWay(f)) if f == [side.clone()]));
        assert_eq!(fs::read_to_string(&main).unwrap(), "old");
        assert_eq!(fs::read_to_string(&side).unwrap(), "precious");
        assert_eq!(names(&d), ["a.main", "a.side"]);
        // With leave for both, both are replaced.
        let allowed = [main.clone(), side.clone()];
        let (_, files) = place(&main, Allowed::Only(&allowed), pair).unwrap();
        assert_eq!(files, allowed);
        assert_eq!(fs::read_to_string(&side).unwrap(), "new side");
        assert_eq!(names(&d), ["a.main", "a.side"]);
        fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn a_new_name_is_never_taken_from_another_file() {
        let d = folder("new");
        let (from, to) = (d.join("from"), d.join("to"));
        fs::write(&from, "new").unwrap();
        fs::write(&to, "precious").unwrap();
        let e = move_new(&from, &to).unwrap_err();
        assert_eq!(e.kind(), ErrorKind::AlreadyExists);
        assert_eq!(fs::read_to_string(&to).unwrap(), "precious");
        fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn a_failed_write_leaves_nothing() {
        let d = folder("fails");
        let main = d.join("a.main");
        let r = place(&main, Allowed::Any, |p| {
            fs::write(p, "half")?;
            Err::<(), _>(io::Error::other("no more"))
        });
        assert!(matches!(r, Err(PlaceError::Write(_))));
        assert!(names(&d).is_empty());
        // A target that cannot be replaced undoes what was put in place before it.
        fs::create_dir(d.join("a.side")).unwrap();
        fs::write(&main, "old").unwrap();
        assert!(place(&main, Allowed::Any, pair).is_err());
        assert_eq!(fs::read_to_string(&main).unwrap(), "old");
        assert_eq!(names(&d), ["a.main", "a.side"]);
        fs::remove_dir_all(&d).unwrap();
    }
}
