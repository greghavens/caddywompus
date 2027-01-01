//! Putting written files in place: the files are made beside their targets under a
//! temporary folder and moved to their names once they are whole, without taking the
//! place of a file nobody agreed to replace.

use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::{fmt, fs, io};

/// A file somebody agreed to have replaced: the name it was shown under, the file the
/// name led to then, and which file that was.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Held {
    name: PathBuf,
    file: PathBuf,
    id: Option<FileId>,
}

/// Leave to replace files: those that existed when the question was put, each as the file
/// its name led to at that moment. A file that turns up later under one of the names, or a
/// name that has come to lead elsewhere, is not among them.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Consent(Vec<Held>);

impl Consent {
    /// Leave for those of `names` that exist now. Take it as the user is asked.
    pub fn of<P: AsRef<Path>>(names: impl IntoIterator<Item = P>) -> Self {
        let held = |name: &Path| {
            let file = leads_to(name)?;
            Some(Held {
                name: name.to_path_buf(),
                id: file_id(&file),
                file,
            })
        };
        Self(names.into_iter().filter_map(|n| held(n.as_ref())).collect())
    }

    /// Adds the files of another answer, which stands for the names both hold.
    pub fn extend(&mut self, other: Self) {
        self.0.retain(|h| !other.0.iter().any(|o| o.name == h.name));
        self.0.extend(other.0);
    }

    /// Those of `names` that exist and may not be replaced.
    pub fn refused<P: AsRef<Path>>(&self, names: impl IntoIterator<Item = P>) -> Vec<PathBuf> {
        names
            .into_iter()
            .map(|n| n.as_ref().to_path_buf())
            .filter(|n| leads_to(n).is_some() && self.file(n).is_none())
            .collect()
    }

    /// The file `name` leads to, when it is still the one agreed on.
    fn file(&self, name: &Path) -> Option<&Held> {
        let now = leads_to(name)?;
        self.0
            .iter()
            .find(|h| h.name == name && h.file == now && h.id == file_id(&now))
    }
}

/// The files a write may replace.
#[derive(Clone, Copy, Debug)]
pub enum Allowed<'a> {
    /// Any file that is there: for callers that state it in their own contract.
    Any,
    /// The files of an answer.
    Consent(&'a Consent),
}

/// The file `name` leads to, with every link followed; a link to nothing is itself the
/// file. `None` when there is nothing under the name.
fn leads_to(name: &Path) -> Option<PathBuf> {
    if let Ok(file) = fs::canonicalize(name) {
        return Some(file);
    }
    fs::symlink_metadata(name).ok()?;
    let folder = fs::canonicalize(folder_of(name)).ok()?;
    Some(folder.join(name.file_name()?))
}

/// Which file a file is, whatever its name: its device and number.
type FileId = (u64, u64);

#[cfg(unix)]
fn file_id(file: &Path) -> Option<FileId> {
    use std::os::unix::fs::MetadataExt;
    let m = fs::symlink_metadata(file).ok()?;
    Some((m.dev(), m.ino()))
}

/// Where the system gives files no such number, the time a file was made stands for it.
#[cfg(not(unix))]
fn file_id(file: &Path) -> Option<FileId> {
    let made = fs::symlink_metadata(file).ok()?.created().ok()?;
    let since = made.duration_since(std::time::UNIX_EPOCH).ok()?;
    Some((since.as_secs(), u64::from(since.subsec_nanos())))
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

/// Renames within a file system without replacing (`NOREPLACE`), or exchanging both names
/// (`EXCHANGE`), in one step.
#[cfg(any(target_os = "linux", target_os = "android", target_vendor = "apple"))]
mod rename {
    use rustix::fs::{CWD, RenameFlags, renameat_with};
    use std::io;
    use std::path::Path;

    pub fn new(from: &Path, to: &Path) -> io::Result<()> {
        Ok(renameat_with(CWD, from, CWD, to, RenameFlags::NOREPLACE)?)
    }

    pub fn exchange(a: &Path, b: &Path) -> io::Result<()> {
        Ok(renameat_with(CWD, a, CWD, b, RenameFlags::EXCHANGE)?)
    }
}

#[cfg(not(any(target_os = "linux", target_os = "android", target_vendor = "apple")))]
mod rename {
    use std::io;
    use std::path::Path;

    pub fn new(_: &Path, _: &Path) -> io::Result<()> {
        Err(io::ErrorKind::Unsupported.into())
    }

    pub fn exchange(_: &Path, _: &Path) -> io::Result<()> {
        Err(io::ErrorKind::Unsupported.into())
    }
}

/// Moves `from` to `to`, which must not exist. The name never stands for part of the file.
fn move_new(from: &Path, to: &Path) -> io::Result<()> {
    let taken = |e: &io::Error| e.kind() == ErrorKind::AlreadyExists;
    match rename::new(from, to) {
        Err(e) if !taken(&e) => {}
        done => return done,
    }
    match fs::hard_link(from, to) {
        Ok(()) => return fs::remove_file(from),
        Err(e) if taken(&e) => return Err(e),
        Err(_) => {}
    }
    move_reserved(from, to)
}

/// [`move_new`] for a file system that can neither refuse a rename nor link: an empty file
/// takes the name, and the finished file is renamed over it.
fn move_reserved(from: &Path, to: &Path) -> io::Result<()> {
    drop(
        fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(to)?,
    );
    let reserved = file_id(to);
    let ours = || {
        reserved.is_some()
            && file_id(to) == reserved
            && fs::symlink_metadata(to).is_ok_and(|m| m.is_file() && m.len() == 0)
    };
    if !ours() {
        return Err(ErrorKind::AlreadyExists.into());
    }
    fs::rename(from, to).inspect_err(|_| {
        if ours() {
            let _ = fs::remove_file(to);
        }
    })
}

/// Moves `from` over the file `to`, which must be the file `id` when one is given, and
/// keeps the old content at `kept`. The new file takes the permissions of the old one.
fn move_over(from: &Path, to: &Path, id: Option<FileId>, kept: &Path) -> io::Result<()> {
    let old = fs::metadata(to).or_else(|_| fs::symlink_metadata(to))?;
    if old.is_dir() {
        return Err(ErrorKind::IsADirectory.into());
    }
    if old.permissions().readonly() {
        return Err(ErrorKind::PermissionDenied.into());
    }
    if old.is_file() {
        fs::set_permissions(from, old.permissions())?;
    }
    let agreed = |file: &Path| id.is_none() || file_id(file) == id;
    if rename::exchange(from, to).is_ok() {
        // What stood there is in hand now: when it is another file it goes back.
        if !agreed(from) {
            rename::exchange(from, to)?;
            return Err(ErrorKind::AlreadyExists.into());
        }
        return fs::rename(from, kept).inspect_err(|_| {
            let _ = rename::exchange(from, to);
        });
    }
    if fs::hard_link(to, kept).is_err() {
        fs::copy(to, kept)?;
    }
    if !agreed(to) {
        return Err(ErrorKind::AlreadyExists.into());
    }
    fs::rename(from, to)
}

/// A file put in place: where, which file it is, and what it replaced.
struct Placed {
    at: PathBuf,
    id: Option<FileId>,
    kept: Option<PathBuf>,
}

impl Placed {
    fn undo(self) {
        if file_id(&self.at) != self.id {
            // Someone else has replaced it since.
            return;
        }
        let _ = match self.kept {
            Some(kept) => {
                fs::rename(&kept, &self.at).or_else(|_| fs::copy(&kept, &self.at).map(drop))
            }
            None => fs::remove_file(&self.at),
        };
    }
}

/// The files below a folder, by their paths from it.
fn files_below(folder: &Path, from: &Path, out: &mut Vec<PathBuf>) -> io::Result<()> {
    for entry in fs::read_dir(folder)? {
        let path = entry?.path();
        if path.is_dir() {
            files_below(&path, from, out)?;
        } else if let Ok(name) = path.strip_prefix(from) {
            out.push(name.to_path_buf());
        }
    }
    Ok(())
}

/// Whether two files hold the same bytes; only regular files are read.
fn alike(a: &Path, b: &Path) -> bool {
    let size = |p: &Path| {
        fs::metadata(p)
            .ok()
            .filter(fs::Metadata::is_file)
            .map(|m| m.len())
    };
    size(a).is_some() && size(a) == size(b) && fs::read(a).ok() == fs::read(b).ok()
}

/// Runs `write` with a path of the name `target` has, in a temporary folder beside it, and
/// then puts every file it made there beside `target` under the same names. Returns what
/// `write` returned and the files, in place, in the order of their names with `target`
/// first. Either all of them are put in place or none is. A file that is there with the
/// same bytes stays.
///
/// # Errors
/// The error of `write`; a file in the way that `allowed` does not hold, whenever it
/// appeared; or a folder that cannot be written.
pub fn place<T, E>(
    target: &Path,
    allowed: Allowed<'_>,
    write: impl FnOnce(&Path) -> Result<T, E>,
) -> Result<(T, Vec<PathBuf>), PlaceError<E>> {
    let folder = folder_of(target);
    let name = target
        .file_name()
        .ok_or_else(|| PlaceError::Folder(folder.to_path_buf(), ErrorKind::InvalidInput.into()))?;
    place_all(folder, allowed, |stage| write(&stage.join(name))).map(|(made, mut files)| {
        // The names as the caller spells them.
        for f in &mut files {
            if let Ok(rest) = f.strip_prefix(folder) {
                *f = target.with_file_name(rest);
            }
        }
        files.sort_by(|a, b| (a != target, a).cmp(&(b != target, b)));
        (made, files)
    })
}

/// [`place`] for a write that fills a folder: `write` gets a temporary folder, and every
/// file it makes there, in folders of its own too, goes to the same place in `folder`.
///
/// # Errors
/// As [`place`].
pub fn place_all<T, E>(
    folder: &Path,
    allowed: Allowed<'_>,
    write: impl FnOnce(&Path) -> Result<T, E>,
) -> Result<(T, Vec<PathBuf>), PlaceError<E>> {
    let trouble = |e| PlaceError::Folder(folder.to_path_buf(), e);
    let stage = Stage::beside(&folder.join("x")).map_err(trouble)?;
    let made = write(&stage.0).map_err(PlaceError::Write)?;
    let mut names = Vec::new();
    files_below(&stage.0, &stage.0, &mut names).map_err(trouble)?;
    names.sort();
    // A name in the current folder is spelled as a caller spells it: without the folder.
    let spelled = |name: &Path| {
        if folder == Path::new(".") {
            name.to_path_buf()
        } else {
            folder.join(name)
        }
    };
    let holds = |to: &Path| match allowed {
        Allowed::Any => leads_to(to).map(|file| Held {
            name: to.to_path_buf(),
            file,
            id: None,
        }),
        Allowed::Consent(c) => c.file(to).cloned().or_else(|| {
            // The same file under the other spelling of the current folder.
            c.file(&folder.join(to.file_name()?)).cloned()
        }),
    };
    let mut new = Vec::new();
    let mut over = Vec::new();
    let mut in_the_way = Vec::new();
    for name in &names {
        let (from, to) = (stage.0.join(name), spelled(name));
        if leads_to(&to).is_none() {
            new.push((from, to));
        } else if alike(&from, &to) {
            // Nothing to replace.
        } else if let Some(held) = holds(&to) {
            over.push((from, to, held));
        } else {
            in_the_way.push(to);
        }
    }
    if !in_the_way.is_empty() {
        return Err(PlaceError::InTheWay(in_the_way));
    }
    let old = Stage::beside(&folder.join("x")).map_err(trouble)?;
    // Folders beside the files that links lead to, kept until all is done.
    let mut near = Vec::new();
    let mut done: Vec<Placed> = Vec::new();
    let mut put = || -> Result<(), (PathBuf, io::Error)> {
        // New names first, as they may still be refused.
        for (from, to) in &new {
            let id = file_id(from);
            let parent = folder_of(to);
            fs::create_dir_all(parent)
                .and_then(|()| move_new(from, to))
                .map_err(|e| (to.clone(), e))?;
            done.push(Placed {
                at: to.clone(),
                id: file_id(to).or(id),
                kept: None,
            });
        }
        for (k, (from, to, held)) in over.iter().enumerate() {
            let mut replace = || -> io::Result<PathBuf> {
                if leads_to(to).as_ref() != Some(&held.file) {
                    return Err(ErrorKind::AlreadyExists.into());
                }
                let mut from = from.clone();
                let mut kept = old.0.join(k.to_string());
                if fs::canonicalize(folder_of(to)).ok().as_deref() != held.file.parent() {
                    // The file may be on another file system: the new one is made there.
                    let beside = Stage::beside(&held.file)?;
                    let next = beside.0.join("new");
                    fs::copy(&from, &next)?;
                    from = next;
                    kept = beside.0.join("old");
                    near.push(beside);
                }
                move_over(&from, &held.file, held.id, &kept)?;
                Ok(kept)
            };
            let kept = replace().map_err(|e| (to.clone(), e))?;
            done.push(Placed {
                id: file_id(&held.file),
                at: held.file.clone(),
                kept: Some(kept),
            });
        }
        Ok(())
    };
    if let Err((to, e)) = put() {
        done.into_iter().rev().for_each(Placed::undo);
        return Err(if e.kind() == ErrorKind::AlreadyExists {
            PlaceError::InTheWay(vec![to])
        } else {
            PlaceError::Move(to, e)
        });
    }
    Ok((made, names.iter().map(|n| spelled(n)).collect()))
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

    fn read(p: &Path) -> String {
        fs::read_to_string(p).unwrap()
    }

    #[test]
    fn a_file_that_appears_while_writing_is_kept() {
        let d = folder("appears");
        let (main, side) = (d.join("a.main"), d.join("a.side"));
        fs::write(&main, "old").unwrap();
        // Both names were on the list; one file existed.
        let consent = Consent::of([&main, &side]);
        assert!(consent.refused([&main, &side]).is_empty());
        let r = place(&main, Allowed::Consent(&consent), |p| {
            pair(p)?;
            // Someone else finishes a file of that name first.
            fs::write(&side, "precious")
        });
        assert!(matches!(r, Err(PlaceError::InTheWay(f)) if f == [side.clone()]));
        assert_eq!(
            (read(&main).as_str(), read(&side).as_str()),
            ("old", "precious")
        );
        assert_eq!(names(&d), ["a.main", "a.side"]);
        assert_eq!(consent.refused([&main, &side]), std::slice::from_ref(&side));
        // With leave for both, both are replaced.
        let consent = Consent::of([&main, &side]);
        let (_, files) = place(&main, Allowed::Consent(&consent), pair).unwrap();
        assert_eq!(files, [main.clone(), side.clone()]);
        assert_eq!(read(&side), "new side");
        assert_eq!(names(&d), ["a.main", "a.side"]);
        fs::remove_dir_all(&d).unwrap();
    }

    /// A name chosen while it was free: nobody agreed to replace what turned up under it.
    #[test]
    fn leave_for_a_free_name_is_leave_for_nothing() {
        let d = folder("free");
        let main = d.join("housing.stl");
        let consent = Consent::of([&main]);
        let r = place(&main, Allowed::Consent(&consent), |p| {
            fs::write(p, "new")?;
            fs::write(&main, "precious")
        });
        assert!(matches!(r, Err(PlaceError::InTheWay(_))));
        assert_eq!(read(&main), "precious");
        // A file put in the place of the one agreed on is another file.
        let consent = Consent::of([&main]);
        let r = place(&main, Allowed::Consent(&consent), |p| {
            fs::write(p, "new")?;
            fs::write(d.join("next"), "newer")?;
            fs::rename(d.join("next"), &main)
        });
        assert!(matches!(r, Err(PlaceError::InTheWay(_))));
        assert_eq!(read(&main), "newer");
        assert_eq!(names(&d), ["housing.stl"]);
        fs::remove_dir_all(&d).unwrap();
    }

    #[cfg(unix)]
    #[test]
    fn leave_belongs_to_the_file_a_link_leads_to() {
        use std::os::unix::fs::symlink;
        let d = folder("links");
        let (part, released) = (d.join("part.obj"), d.join("released.obj"));
        fs::write(&part, "old").unwrap();
        fs::write(&released, "released").unwrap();
        let consent = Consent::of([&part]);
        let r = place(&part, Allowed::Consent(&consent), |p| {
            fs::write(p, "new")?;
            fs::remove_file(&part)?;
            symlink(&released, &part)
        });
        assert!(matches!(r, Err(PlaceError::InTheWay(f)) if f == [part.clone()]));
        assert_eq!(read(&released), "released");
        // Asked with the link in place, the file it leads to is the one replaced, wherever.
        fs::create_dir(d.join("sub")).unwrap();
        let far = d.join("sub/far.obj");
        fs::rename(&released, &far).unwrap();
        fs::remove_file(&part).unwrap();
        symlink(&far, &part).unwrap();
        let consent = Consent::of([&part]);
        place(&part, Allowed::Consent(&consent), |p| fs::write(p, "new")).unwrap();
        assert_eq!(read(&far), "new");
        assert!(fs::symlink_metadata(&part).unwrap().is_symlink());
        assert_eq!(names(&d.join("sub")), ["far.obj"]);
        fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn a_new_name_is_never_taken_from_another_file() {
        let d = folder("new");
        let (from, to) = (d.join("from"), d.join("to"));
        for step in [move_new, move_reserved] {
            fs::write(&from, "new").unwrap();
            fs::write(&to, "precious").unwrap();
            let e = step(&from, &to).unwrap_err();
            assert_eq!(e.kind(), ErrorKind::AlreadyExists);
            assert_eq!(read(&to), "precious");
            fs::remove_file(&to).unwrap();
            step(&from, &to).unwrap();
            assert_eq!(read(&to), "new");
            assert_eq!(names(&d), ["to"]);
            fs::remove_file(&to).unwrap();
        }
        // A move that fails takes its reservation back.
        assert!(move_reserved(&d.join("gone"), &to).is_err());
        assert!(names(&d).is_empty());
        fs::remove_dir_all(&d).unwrap();
    }

    #[test]
    fn a_folder_is_filled_whole() {
        let d = folder("fill");
        fs::create_dir(d.join("layers")).unwrap();
        fs::write(d.join("layers/top"), "old").unwrap();
        fs::write(d.join("same"), "same").unwrap();
        let fill = |s: &Path| {
            fs::create_dir(s.join("layers"))?;
            fs::write(s.join("layers/top"), "new")?;
            fs::write(s.join("layers/inner"), "new")?;
            fs::write(s.join("same"), "same")
        };
        let none = Consent::default();
        let r = place_all(&d, Allowed::Consent(&none), fill);
        let Err(PlaceError::InTheWay(files)) = r else {
            panic!("a file is in the way");
        };
        assert_eq!(files, [d.join("layers/top")]);
        assert_eq!(names(&d.join("layers")), ["top"]);
        let consent = Consent::of(&files);
        let (_, files) = place_all(&d, Allowed::Consent(&consent), fill).unwrap();
        assert_eq!(files.len(), 3);
        assert_eq!(read(&d.join("layers/top")), "new");
        assert_eq!(names(&d), ["layers", "same"]);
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
