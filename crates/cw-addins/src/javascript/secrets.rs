//! Linux Secret Service storage. Values travel on pipes only. Include the resolved
//! directory in the lookup so a copied program cannot claim another program's name.
use crate::permissions::{PermissionPolicy, secrets_namespace};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

#[derive(Default)]
pub(super) struct Store {
    service: String,
    folder: Option<PathBuf>,
    tool: PathBuf,
}

enum Reply {
    Stored,
    Found(Option<String>),
    Deleted(bool),
}
const FAILED: &str = "Secret Service is unavailable";
impl Store {
    pub(super) fn new(entry: &Path) -> Self {
        let folder = entry.parent().unwrap_or(Path::new("."));
        let display = std::fs::read(crate::manifest::manifest_path_for(entry))
            .ok()
            .and_then(|data| serde_json::from_slice::<serde_json::Value>(&data).ok())
            .and_then(|v| v.get("displayName")?.as_str().map(str::to_owned))
            .unwrap_or_default();
        Self {
            service: secrets_namespace(&display, folder),
            folder: folder.canonicalize().ok(),
            tool: "/usr/bin/secret-tool".into(),
        }
    }

    fn execute(
        &self,
        policy: &PermissionPolicy,
        op: &str,
        key: &str,
        value: &str,
    ) -> Result<Reply, &'static str> {
        if key.is_empty() || key.contains('\0') || policy.check_secret(key) != Ok(true) {
            return Err("Secret access denied");
        }
        let mut command = Command::new(&self.tool);
        match op {
            "get" => command.arg("lookup"),
            "set" => command.args(["store", "--label=Caddywompus script"]),
            "delete" => command.arg("clear"),
            _ => return Err("Invalid secret operation"),
        };
        let folder = self
            .folder
            .as_ref()
            .and_then(|path| path.to_str())
            .ok_or(FAILED)?;
        let mut child = command
            .args(["--", "service", &self.service, "folder", folder, "key", key])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .map_err(|_| FAILED)?;
        let mut input = child.stdin.take().ok_or(FAILED)?;
        // JSON also preserves empty values, embedded NULs and trailing newlines.
        let written = if op == "set" {
            serde_json::to_writer(&mut input, value).is_ok() && input.flush().is_ok()
        } else {
            true
        };
        drop(input);
        let output = child.wait_with_output().map_err(|_| FAILED)?;
        if !written || !output.status.success() {
            if output.status.code() == Some(1) && output.stderr.is_empty() {
                match op {
                    "get" => return Ok(Reply::Found(None)),
                    "delete" => return Ok(Reply::Deleted(false)),
                    _ => {}
                }
            }
            return Err(FAILED);
        }
        match op {
            "set" => Ok(Reply::Stored),
            "delete" => Ok(Reply::Deleted(true)),
            _ => Ok(Reply::Found(Some(
                serde_json::from_slice(&output.stdout).map_err(|_| FAILED)?,
            ))),
        }
    }
}

pub(super) fn secret(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let Some(state) = super::active() else { return };
    let op = args.get(0).to_rust_string_lossy(scope);
    let key = args.get(1).to_rust_string_lossy(scope);
    let value = args.get(2).to_rust_string_lossy(scope);
    match state
        .secrets
        .execute(&state.files.policy, &op, &key, &value)
    {
        Ok(Reply::Stored) => {}
        Ok(Reply::Found(None)) => rv.set_null(),
        Ok(Reply::Found(Some(s))) => {
            if let Some(v) = v8::String::new(scope, &s) {
                rv.set(v.into())
            }
        }
        Ok(Reply::Deleted(v)) => rv.set_bool(v),
        Err(msg) => {
            let message = v8::String::new(scope, msg).unwrap();
            let error = v8::Exception::error(scope, message);
            scope.throw_exception(error);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;
    #[test]
    fn isolated_store_round_trip() {
        let dir = tempfile::tempdir().unwrap();
        let mut store = Store::new(&dir.path().join("test.ts"));
        store.tool = dir.path().join("stub");
        std::fs::write(&store.tool,r#"#!/bin/sh
op=$1
shift
if [ "$op" = store ]; then shift; fi
[ "$1" = -- ] && [ "$2" = service ] && [ "$4" = folder ] && [ "$6" = key ] && [ "$7" = sample ] || exit 2
file="$5/record"
case "$op" in
store) cat > "$file" ;;
lookup) [ -f "$file" ] && cat "$file" ;;
clear) [ -f "$file" ] && rm "$file" ;;
esac
"#).unwrap();
        std::fs::set_permissions(&store.tool, std::fs::Permissions::from_mode(0o700)).unwrap();
        let mut policy = PermissionPolicy::default();
        assert!(store.execute(&policy, "set", "sample", "value").is_err());
        policy.secret_keys.allowed.push("sample".into());
        let run = |method, value| store.execute(&policy, method, "sample", value).unwrap();
        assert!(matches!(run("get", ""), Reply::Found(None)));
        for value in ["", "sample\0é\n"] {
            assert!(matches!(run("set", value), Reply::Stored));
            assert!(matches!(run("get",""),Reply::Found(Some(s)) if s==value));
        }
        assert!(matches!(run("delete", ""), Reply::Deleted(true)));
        assert!(matches!(run("delete", ""), Reply::Deleted(false)));
    }
}
