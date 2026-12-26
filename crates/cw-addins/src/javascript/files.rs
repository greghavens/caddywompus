//! File operations for script modules. Anchor each path walk at the
//! program directory and keep directory descriptors through the operation.
use crate::permissions::{
    Access, DESKTOP_CAPABILITIES, FileAccessPrompt, GateContext, POLICY_FILE, PermissionPolicy,
    sanitize_path,
};
use rustix::fs::{self, AtFlags, Mode, OFlags};
use rustix::io::Errno;
use std::fs::File;
use std::io::{self, Read, Write};
use std::os::fd::OwnedFd;
use std::os::unix::fs::MetadataExt;
use std::path::{Component, Path, PathBuf};

struct NoPrompt;
impl FileAccessPrompt for NoPrompt {
    fn permit(&mut self, _: &str, _: &Path, _: Access) -> bool {
        false
    }
}

#[derive(Default, Clone)]
pub(super) struct Files {
    root: PathBuf,
    pub(super) policy: PermissionPolicy,
}

fn denied() -> io::Error {
    io::ErrorKind::PermissionDenied.into()
}

fn directory(parent: &OwnedFd, part: &Path) -> io::Result<OwnedFd> {
    Ok(fs::openat(
        parent,
        part,
        OFlags::DIRECTORY | OFlags::CLOEXEC | OFlags::NOFOLLOW,
        Mode::empty(),
    )?)
}

impl Files {
    pub fn new(root: &Path) -> Self {
        Self {
            root: std::path::absolute(root).unwrap_or_default(),
            policy: PermissionPolicy::load(root),
        }
    }

    fn checked(&self, name: &str, access: Access, method: &str) -> io::Result<PathBuf> {
        if name.is_empty() || self.root.as_os_str().is_empty() {
            return Err(denied());
        }
        let gate = GateContext {
            sandbox: &self.root,
            policy: &self.policy,
            capabilities: DESKTOP_CAPABILITIES,
        };
        let path = sanitize_path(name, access, method, Some(&gate), &mut NoPrompt)
            .map_err(|_| denied())?;
        // Apply absolute deny entries to relative spellings too.
        let path = sanitize_path(
            &path.to_string_lossy(),
            access,
            method,
            Some(&gate),
            &mut NoPrompt,
        )
        .map_err(|_| denied())?;
        let local = path.strip_prefix(&self.root).map_err(|_| denied())?;
        if local.starts_with(POLICY_FILE) {
            return Err(denied());
        }
        Ok(local.to_owned())
    }

    fn dir(&self, path: &Path, create: bool) -> io::Result<OwnedFd> {
        let mut fd = fs::open(
            &self.root,
            OFlags::DIRECTORY | OFlags::NOFOLLOW | OFlags::CLOEXEC,
            Mode::empty(),
        )?;
        for part in path.components() {
            let Component::Normal(part) = part else {
                return Err(denied());
            };
            if create {
                match fs::mkdirat(&fd, part, Mode::RWXU | Mode::RWXG | Mode::RWXO) {
                    Ok(()) | Err(Errno::EXIST) => {}
                    Err(e) => return Err(e.into()),
                }
            }
            fd = directory(&fd, Path::new(part))?;
        }
        Ok(fd)
    }

    fn parent<'a>(&self, path: &'a Path) -> io::Result<(OwnedFd, &'a std::ffi::OsStr)> {
        let leaf = path.file_name().ok_or_else(denied)?;
        Ok((self.dir(path.parent().ok_or_else(denied)?, false)?, leaf))
    }

    fn file(&self, path: &Path, flags: OFlags) -> io::Result<File> {
        let (parent, leaf) = self.parent(path)?;
        let file = File::from(fs::openat(
            &parent,
            leaf,
            flags | OFlags::CLOEXEC | OFlags::NOFOLLOW | OFlags::NONBLOCK,
            Mode::RUSR | Mode::WUSR,
        )?);
        let meta = file.metadata()?;
        if !meta.is_file() || meta.nlink() != 1 {
            return Err(denied());
        }
        Ok(file)
    }

    pub(super) fn worker(&self, source: &str) -> io::Result<(PathBuf, String)> {
        let name = match url::Url::parse(source) {
            Ok(url) if url.scheme() == "file" => url
                .to_file_path()
                .map_err(|_| denied())?
                .into_os_string()
                .into_string()
                .map_err(|_| denied())?,
            Ok(_) => return Err(denied()),
            Err(_) => source.to_owned(),
        };
        let path = self.checked(&name, Access::Read, "Worker")?;
        if !matches!(
            path.extension().and_then(|ext| ext.to_str()),
            Some("ts" | "js" | "tsx" | "jsx")
        ) {
            return Err(denied());
        }
        let mut data = String::new();
        self.file(&path, OFlags::RDONLY)?
            .read_to_string(&mut data)?;
        Ok((self.root.join(path), data))
    }

    fn execute(&self, method: &str, name: &str, target: &str, bytes: &[u8]) -> io::Result<Reply> {
        let access = match method {
            "readFile" | "readdir" | "copyFile" => Access::Read,
            _ => Access::Write,
        };
        let path = self.checked(name, access, method)?;
        match method {
            "readFile" => {
                let mut data = Vec::new();
                self.file(&path, OFlags::RDONLY)?.read_to_end(&mut data)?;
                return Ok(Reply::Bytes(data));
            }
            "writeFile" | "appendFile" => {
                let append = method == "appendFile";
                let flags = OFlags::CREATE
                    | OFlags::WRONLY
                    | if append {
                        OFlags::APPEND
                    } else {
                        OFlags::empty()
                    };
                let mut file = self.file(&path, flags)?;
                if !append {
                    file.set_len(0)?
                }
                file.write_all(bytes)?;
            }
            "unlink" | "rmdir" => {
                let (parent, leaf) = self.parent(&path)?;
                let flags = if method == "rmdir" {
                    AtFlags::REMOVEDIR
                } else {
                    AtFlags::empty()
                };
                fs::unlinkat(parent, leaf, flags)?;
            }
            "rename" => {
                let dest = self.checked(target, Access::Write, method)?;
                let (src, a) = self.parent(&path)?;
                let (dst, b) = self.parent(&dest)?;
                fs::renameat(src, a, dst, b)?;
            }
            "copyFile" => {
                let dest = self.checked(target, Access::Write, method)?;
                let mut src = self.file(&path, OFlags::RDONLY)?;
                let mut dst = self.file(&dest, OFlags::CREATE | OFlags::WRONLY)?;
                let (a, b) = (src.metadata()?, dst.metadata()?);
                if (a.dev(), a.ino()) != (b.dev(), b.ino()) {
                    dst.set_len(0)?;
                    io::copy(&mut src, &mut dst)?;
                }
            }
            "mkdir" => {
                self.dir(&path, true)?;
            }
            "readdir" => {
                let mut entries = Vec::new();
                for entry in fs::Dir::new(self.dir(&path, false)?)? {
                    let entry = entry?;
                    let name = entry.file_name().to_string_lossy();
                    if name != "." && name != ".." {
                        entries.push(name.into_owned());
                    }
                }
                return Ok(Reply::Names(entries));
            }
            _ => return Err(io::ErrorKind::InvalidInput.into()),
        }
        Ok(Reply::Done)
    }
}

enum Reply {
    Done,
    Bytes(Vec<u8>),
    Names(Vec<String>),
}

pub(super) fn native_file(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let method = args.get(0).to_rust_string_lossy(scope);
    let name = args.get(1).to_rust_string_lossy(scope);
    let arg = args.get(2);
    let mut data = Vec::new();
    let mut text = String::new();
    if let Ok(array) = v8::Local::<v8::Uint8Array>::try_from(arg) {
        data.resize(array.byte_length(), 0);
        array.copy_contents(&mut data);
    } else if arg.is_string() {
        text = arg.to_rust_string_lossy(scope);
    }
    let bytes = if arg.is_string() {
        text.as_bytes()
    } else {
        &data
    };
    let result = super::active()
        .ok_or_else(denied)
        .and_then(|state| state.files.execute(&method, &name, &text, bytes));
    match result {
        Ok(Reply::Done) => {}
        Ok(Reply::Names(names)) => {
            let list = v8::Array::new(scope, 0);
            for (index, name) in names.iter().enumerate() {
                if let Some(v) = v8::String::new(scope, name) {
                    list.set_index(scope, index as u32, v.into());
                }
            }
            rv.set(list.into());
        }
        Ok(Reply::Bytes(data)) => {
            if text == "utf8" || text == "utf-8" {
                if let Some(value) = v8::String::new(scope, &String::from_utf8_lossy(&data)) {
                    rv.set(value.into())
                }
            } else {
                let len = data.len();
                let storage = v8::ArrayBuffer::new_backing_store_from_vec(data).make_shared();
                let buffer = v8::ArrayBuffer::with_backing_store(scope, &storage);
                if let Some(value) = v8::Uint8Array::new(scope, buffer, 0, len) {
                    rv.set(value.into());
                }
            }
        }
        Err(e) => {
            let message = v8::String::new(scope, &format!("{method}: {name}: {e}"))
                .unwrap_or_else(|| v8::String::empty(scope));
            let error = v8::Exception::error(scope, message);
            scope.throw_exception(error);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn file_operations_cannot_follow_links_or_replace_the_policy() {
        let root = tempfile::tempdir().unwrap();
        let outside = tempfile::tempdir().unwrap();
        let files = Files::new(root.path());
        std::os::unix::fs::symlink(outside.path(), root.path().join("link")).unwrap();
        for path in ["../out", "link/out", POLICY_FILE] {
            assert!(files.execute("writeFile", path, "", b"x").is_err());
            assert!(files.execute("mkdir", path, "", &[]).is_err());
        }
        assert!(!outside.path().join("out").exists());
        files.execute("writeFile", "inside", "", b"x").unwrap();
        assert!(files.execute("rename", "inside", POLICY_FILE, &[]).is_err());
        assert!(
            files
                .execute("copyFile", "inside", "link/out", &[])
                .is_err()
        );
        let mut blocked = Files::new(root.path());
        blocked.policy.file_read.block_all = true;
        assert!(blocked.execute("readFile", "inside", "", &[]).is_err());
    }
}
