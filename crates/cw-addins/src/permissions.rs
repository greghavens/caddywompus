//! The TypeScript permission policy and the file path gate.
//!
//! Each TypeScript program has a policy with allow and block lists and a "block all" switch
//! per category: file reads, file writes, text commands, HTTP domains, secret keys, local
//! HTTP listen hosts (with an allowed port range) and OAuth authorisation. The user's
//! decisions live in the program folder in `TypeScriptPermissions.user.json`, never in the
//! manifest; the dialog's reset action deletes that file.
//!
//! Every check that consults the lists tests the category's block-all switch, then the
//! block list, then the allow list, so a block entry wins over an allow entry. The one
//! exception is a relative file path that stays inside the program's sandbox: it is
//! accepted without consulting either list.

use std::path::{Component, Path, PathBuf};

use serde_json::{Map, Value};

/// The policy file name in the program folder.
pub const POLICY_FILE: &str = "TypeScriptPermissions.user.json";

/// The policy file keys, in the order the host writes them.
pub const POLICY_KEYS: [&str; 21] = [
    "blockAllFileIoRead",
    "blockAllFileIoWrite",
    "allowedPathPrefixesRead",
    "allowedPathPrefixesWrite",
    "blockedPathPrefixesRead",
    "blockedPathPrefixesWrite",
    "blockAllTextCommands",
    "allowedTextCommandPrefixes",
    "blockedTextCommandPrefixes",
    "blockAllHttpRequests",
    "allowedHttpDomainPrefixes",
    "blockedHttpDomainPrefixes",
    "blockAllSecretAccess",
    "allowedSecretKeyPrefixes",
    "blockedSecretKeyPrefixes",
    "blockAllHttpListen",
    "allowedHttpListenHosts",
    "blockedHttpListenHosts",
    "allowedHttpListenPortMin",
    "allowedHttpListenPortMax",
    "blockAllOAuthAuthorize",
];

/// The kind of a permission a denial names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PermissionKind {
    /// File reads and writes.
    FileAccess,
    /// Outgoing HTTP requests.
    HttpRequest,
    /// Local HTTP listeners.
    HttpListen,
    /// Secret store access.
    SecretAccess,
    /// OAuth authorisation.
    OAuthAuthorize,
    /// Opening an external page.
    ExternalNavigation,
    /// Navigating a presentation surface.
    PresentationNavigation,
    /// Running a text command.
    TextCommand,
}

impl PermissionKind {
    /// The name a denial carries.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::FileAccess => "FileAccess",
            Self::HttpRequest => "HttpRequest",
            Self::HttpListen => "HttpListen",
            Self::SecretAccess => "SecretAccess",
            Self::OAuthAuthorize => "OAuthAuthorize",
            Self::ExternalNavigation => "ExternalNavigation",
            Self::PresentationNavigation => "PresentationNavigation",
            Self::TextCommand => "TextCommand",
        }
    }
}

/// The stage at which a check denied the request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DenialStage {
    /// The category's block-all switch is on.
    BlockAll,
    /// A block entry matched.
    Blocked,
    /// The program's capability mask lacks the needed bit.
    CapabilityMissing,
    /// The user (or the prompt handler) declined.
    UserDeclined,
    /// The request itself is malformed (bad relative path, sandbox escape, no context).
    Invalid,
}

/// A denied request.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Denial {
    /// The permission kind.
    pub kind: PermissionKind,
    /// The stage.
    pub stage: DenialStage,
    /// The checked value (path, domain, key or command).
    pub subject: String,
}

/// The error code every file-gate failure carries.
pub const FILE_GATE_ERROR_CODE: i32 = 0x3f8;

/// File access direction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    /// Read access (kind 0).
    Read,
    /// Write access (kind 1).
    Write,
}

impl Access {
    /// The text a file-access prompt carries.
    #[must_use]
    pub const fn text(self) -> &'static str {
        match self {
            Self::Read => "read",
            Self::Write => "write",
        }
    }
}

/// One category's lists.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Lists {
    /// The block-all switch.
    pub block_all: bool,
    /// Allowed prefixes.
    pub allowed: Vec<String>,
    /// Blocked prefixes.
    pub blocked: Vec<String>,
}

impl Lists {
    fn decide(&self, matches: impl Fn(&str) -> bool) -> Option<DenialStage> {
        if self.block_all {
            Some(DenialStage::BlockAll)
        } else if self.blocked.iter().any(|entry| matches(entry)) {
            Some(DenialStage::Blocked)
        } else {
            None
        }
    }

    fn allows(&self, matches: impl Fn(&str) -> bool) -> bool {
        self.allowed.iter().any(|entry| matches(entry))
    }
}

/// A program's permission policy.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PermissionPolicy {
    /// File reads.
    pub file_read: Lists,
    /// File writes.
    pub file_write: Lists,
    /// Text commands.
    pub text_commands: Lists,
    /// HTTP domains.
    pub http_domains: Lists,
    /// Secret keys.
    pub secret_keys: Lists,
    /// Local listen hosts.
    pub listen_hosts: Lists,
    /// Lowest allowed listen port.
    pub listen_port_min: u16,
    /// Highest allowed listen port.
    pub listen_port_max: u16,
    /// OAuth authorisation block switch.
    pub block_all_oauth: bool,
}

/// Text-command prefix match: plain, case-sensitive; an empty prefix never matches.
#[must_use]
pub fn text_command_starts_with(command: &str, prefix: &str) -> bool {
    !prefix.is_empty() && command.starts_with(prefix)
}

/// The host name of a URL, lower-cased (`None` when the URL has no host).
#[must_use]
pub fn url_host(url: &str) -> Option<String> {
    let rest = url.split_once("://").map_or(url, |(_, rest)| rest);
    let authority = rest.split(['/', '?', '#']).next().unwrap_or_default();
    let host_port = authority
        .rsplit_once('@')
        .map_or(authority, |(_, host)| host);
    let host = if let Some(bracketed) = host_port.strip_prefix('[') {
        bracketed.split(']').next().unwrap_or_default()
    } else {
        host_port.split(':').next().unwrap_or_default()
    };
    (!host.is_empty()).then(|| host.to_lowercase())
}

/// HTTP domain match: the lower-cased host equals the entry or ends with `.` + entry, so
/// `example.com` covers `api.example.com` but not `notexample.com`.
#[must_use]
pub fn http_domain_matches(url: &str, entry: &str) -> bool {
    let Some(host) = url_host(url) else {
        return false;
    };
    let entry = entry.to_lowercase();
    !entry.is_empty() && (host == entry || host.ends_with(&format!(".{entry}")))
}

/// Path prefix match on normalised absolute paths: the path starts with the prefix and the
/// next character is a separator, or the path ends there.
#[must_use]
pub fn path_starts_with(path: &str, prefix: &str) -> bool {
    let prefix = prefix.trim_end_matches(['/', '\\']);
    if prefix.is_empty() {
        return path.starts_with(['/', '\\']);
    }
    path.strip_prefix(prefix)
        .is_some_and(|rest| rest.is_empty() || rest.starts_with(['/', '\\']))
}

/// Secret key match: both lower-cased, then a plain prefix match.
#[must_use]
pub fn secret_key_matches(key: &str, prefix: &str) -> bool {
    !prefix.is_empty() && key.to_lowercase().starts_with(&prefix.to_lowercase())
}

/// Whether a listen host is a loopback host.
#[must_use]
pub fn is_loopback_host(host: &str) -> bool {
    matches!(
        host.to_lowercase().as_str(),
        "127.0.0.1" | "localhost" | "::1" | "[::1]"
    ) || host.starts_with("127.")
}

impl PermissionPolicy {
    /// Whether a text command may run.
    pub fn check_text_command(&self, command: &str) -> Result<(), Denial> {
        let denial = |stage| Denial {
            kind: PermissionKind::TextCommand,
            stage,
            subject: command.to_owned(),
        };
        if let Some(stage) = self
            .text_commands
            .decide(|prefix| text_command_starts_with(command, prefix))
        {
            return Err(denial(stage));
        }
        if self
            .text_commands
            .allows(|prefix| text_command_starts_with(command, prefix))
        {
            Ok(())
        } else {
            Err(denial(DenialStage::UserDeclined))
        }
    }

    /// Whether an HTTP request to `url` may go out without asking: `Ok(true)` allowed by an
    /// entry, `Ok(false)` undecided (the host asks), `Err` denied.
    pub fn check_http_request(&self, url: &str) -> Result<bool, Denial> {
        if let Some(stage) = self
            .http_domains
            .decide(|entry| http_domain_matches(url, entry))
        {
            return Err(Denial {
                kind: PermissionKind::HttpRequest,
                stage,
                subject: url_host(url).unwrap_or_default(),
            });
        }
        Ok(self
            .http_domains
            .allows(|entry| http_domain_matches(url, entry)))
    }

    /// Whether a secret key may be accessed without asking (see
    /// [`PermissionPolicy::check_http_request`] for the result shape).
    pub fn check_secret(&self, key: &str) -> Result<bool, Denial> {
        if let Some(stage) = self
            .secret_keys
            .decide(|prefix| secret_key_matches(key, prefix))
        {
            return Err(Denial {
                kind: PermissionKind::SecretAccess,
                stage,
                subject: key.to_owned(),
            });
        }
        Ok(self
            .secret_keys
            .allows(|prefix| secret_key_matches(key, prefix)))
    }

    /// Whether a local listener may open on `host:port`: only loopback hosts; the host block
    /// test, then the port range, then the host allow test.
    pub fn check_listen(&self, host: &str, port: u16) -> Result<bool, Denial> {
        let denial = |stage| Denial {
            kind: PermissionKind::HttpListen,
            stage,
            subject: format!("{host}:{port}"),
        };
        if !is_loopback_host(host) {
            return Err(denial(DenialStage::Invalid));
        }
        if let Some(stage) = self
            .listen_hosts
            .decide(|entry| entry.eq_ignore_ascii_case(host))
        {
            return Err(denial(stage));
        }
        if port != 0 && !(self.listen_port_min..=self.listen_port_max).contains(&port) {
            return Err(denial(DenialStage::Blocked));
        }
        Ok(self
            .listen_hosts
            .allows(|entry| entry.eq_ignore_ascii_case(host)))
    }

    /// Whether OAuth authorisation may start.
    pub fn check_oauth(&self) -> Result<(), Denial> {
        if self.block_all_oauth {
            Err(Denial {
                kind: PermissionKind::OAuthAuthorize,
                stage: DenialStage::BlockAll,
                subject: String::new(),
            })
        } else {
            Ok(())
        }
    }

    const fn file_lists(&self, access: Access) -> &Lists {
        match access {
            Access::Read => &self.file_read,
            Access::Write => &self.file_write,
        }
    }

    /// The policy from the file's JSON object; missing or mistyped keys keep the default.
    #[must_use]
    pub fn from_json(object: &Map<String, Value>) -> Self {
        let flag = |key: &str| object.get(key).and_then(Value::as_bool).unwrap_or(false);
        let list = |key: &str| -> Vec<String> {
            object
                .get(key)
                .and_then(Value::as_array)
                .map(|items| {
                    items
                        .iter()
                        .filter_map(Value::as_str)
                        .map(str::to_owned)
                        .collect()
                })
                .unwrap_or_default()
        };
        let port = |key: &str, default: u16| {
            object
                .get(key)
                .and_then(Value::as_u64)
                .and_then(|value| u16::try_from(value).ok())
                .unwrap_or(default)
        };
        Self {
            file_read: Lists {
                block_all: flag("blockAllFileIoRead"),
                allowed: list("allowedPathPrefixesRead"),
                blocked: list("blockedPathPrefixesRead"),
            },
            file_write: Lists {
                block_all: flag("blockAllFileIoWrite"),
                allowed: list("allowedPathPrefixesWrite"),
                blocked: list("blockedPathPrefixesWrite"),
            },
            text_commands: Lists {
                block_all: flag("blockAllTextCommands"),
                allowed: list("allowedTextCommandPrefixes"),
                blocked: list("blockedTextCommandPrefixes"),
            },
            http_domains: Lists {
                block_all: flag("blockAllHttpRequests"),
                allowed: list("allowedHttpDomainPrefixes"),
                blocked: list("blockedHttpDomainPrefixes"),
            },
            secret_keys: Lists {
                block_all: flag("blockAllSecretAccess"),
                allowed: list("allowedSecretKeyPrefixes"),
                blocked: list("blockedSecretKeyPrefixes"),
            },
            listen_hosts: Lists {
                block_all: flag("blockAllHttpListen"),
                allowed: list("allowedHttpListenHosts"),
                blocked: list("blockedHttpListenHosts"),
            },
            listen_port_min: port("allowedHttpListenPortMin", 0),
            listen_port_max: port("allowedHttpListenPortMax", u16::MAX),
            block_all_oauth: flag("blockAllOAuthAuthorize"),
        }
    }

    /// The policy file's text, keys in the documented order.
    #[must_use]
    pub fn to_json_text(&self) -> String {
        let lists = |lists: &Lists| -> Value {
            Value::Array(lists.allowed.iter().cloned().map(Value::String).collect())
        };
        let blocked = |lists: &Lists| -> Value {
            Value::Array(lists.blocked.iter().cloned().map(Value::String).collect())
        };
        let values: [Value; 21] = [
            Value::Bool(self.file_read.block_all),
            Value::Bool(self.file_write.block_all),
            lists(&self.file_read),
            lists(&self.file_write),
            blocked(&self.file_read),
            blocked(&self.file_write),
            Value::Bool(self.text_commands.block_all),
            lists(&self.text_commands),
            blocked(&self.text_commands),
            Value::Bool(self.http_domains.block_all),
            lists(&self.http_domains),
            blocked(&self.http_domains),
            Value::Bool(self.secret_keys.block_all),
            lists(&self.secret_keys),
            blocked(&self.secret_keys),
            Value::Bool(self.listen_hosts.block_all),
            lists(&self.listen_hosts),
            blocked(&self.listen_hosts),
            Value::from(self.listen_port_min),
            Value::from(self.listen_port_max),
            Value::Bool(self.block_all_oauth),
        ];
        let body: Vec<String> = POLICY_KEYS
            .iter()
            .zip(values)
            .map(|(key, value)| format!("  {}: {}", Value::from(*key), value))
            .collect();
        format!("{{\n{}\n}}\n", body.join(",\n"))
    }

    /// Loads a program's policy; a missing or unreadable file gives the default policy.
    #[must_use]
    pub fn load(program_folder: &Path) -> Self {
        std::fs::read_to_string(program_folder.join(POLICY_FILE))
            .ok()
            .and_then(|text| serde_json::from_str::<Value>(&text).ok())
            .and_then(|value| value.as_object().map(Self::from_json))
            .unwrap_or_default()
    }

    /// Writes a program's policy file.
    pub fn save(&self, program_folder: &Path) -> std::io::Result<()> {
        std::fs::write(program_folder.join(POLICY_FILE), self.to_json_text())
    }
}

/// The dialog's reset-policy action: deletes the policy file. True when a file was removed.
#[must_use]
pub fn reset_policy(program_folder: &Path) -> bool {
    std::fs::remove_file(program_folder.join(POLICY_FILE)).is_ok()
}

/// Normalises a path lexically: `.` dropped, `..` removes the previous component.
#[must_use]
pub fn normalize(path: &Path) -> PathBuf {
    let mut result = PathBuf::new();
    for component in path.components() {
        match component {
            Component::CurDir => {}
            Component::ParentDir => {
                result.pop();
            }
            other => result.push(other.as_os_str()),
        }
    }
    result
}

/// The answer of the file-access prompt handler.
pub trait FileAccessPrompt {
    /// Asked for an absolute path outside the sandbox that no entry decides. `member` is the
    /// calling member's dotted name (or `FileAccess`).
    fn permit(&mut self, member: &str, path: &Path, access: Access) -> bool;
}

/// The program-side context of the gate.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GateContext<'a> {
    /// The sandbox directory (`cw.scriptWorkingDirectory()`).
    pub sandbox: &'a Path,
    /// The program's policy.
    pub policy: &'a PermissionPolicy,
    /// The capability mask (desktop default 0x1fff).
    pub capabilities: u32,
}

/// The desktop capability mask: all 13 bits.
pub const DESKTOP_CAPABILITIES: u32 = 0x1fff;
/// Capability bit for network requests.
pub const CAPABILITY_NETWORK: u32 = 1;
/// Capability bit for file reads.
pub const CAPABILITY_FILE_READ: u32 = 1 << 1;
/// Capability bit for file writes.
pub const CAPABILITY_FILE_WRITE: u32 = 1 << 2;

/// The host default for a mask: 0 becomes the full desktop mask, anything else is kept.
#[must_use]
pub const fn apply_host_default(mask: u32) -> u32 {
    if mask == 0 {
        DESKTOP_CAPABILITIES
    } else {
        mask
    }
}

/// Whether a member that the automation context lacks is available: every desktop bit set.
#[must_use]
pub const fn is_desktop_member_available(mask: u32) -> bool {
    mask & DESKTOP_CAPABILITIES == DESKTOP_CAPABILITIES
}

/// The file path gate every path-taking member and the `fs` module pass through. Returns
/// the normalised absolute path on success.
///
/// 1. The access kind's block-all switch fails the call.
/// 2. A relative path must not contain a colon or start with a separator; it is joined to
///    the sandbox and normalised; leaving the sandbox fails; staying inside is accepted
///    without consulting the lists.
/// 3. An absolute path needs a program context; it is normalised; a block entry fails; a
///    path inside the sandbox or under an allow entry is accepted; otherwise the capability
///    bit must be set and the prompt must permit it.
pub fn sanitize_path(
    path: &str,
    access: Access,
    member: &str,
    context: Option<&GateContext<'_>>,
    prompt: &mut dyn FileAccessPrompt,
) -> Result<PathBuf, Denial> {
    let denial = |stage, subject: &str| Denial {
        kind: PermissionKind::FileAccess,
        stage,
        subject: subject.to_owned(),
    };
    if let Some(context) = context
        && context.policy.file_lists(access).block_all
    {
        return Err(denial(DenialStage::BlockAll, path));
    }
    let unified = path.replace('\\', "/");
    let is_absolute = unified.starts_with('/') || has_drive_letter(&unified);
    if !is_absolute {
        let Some(context) = context else {
            return Err(denial(DenialStage::Invalid, path));
        };
        if unified.contains(':') || unified.starts_with('/') {
            return Err(denial(DenialStage::Invalid, path));
        }
        let sandbox = normalize(context.sandbox);
        let joined = normalize(&sandbox.join(&unified));
        if !joined.starts_with(&sandbox) {
            return Err(denial(DenialStage::Invalid, path));
        }
        return Ok(joined);
    }
    let Some(context) = context else {
        return Err(denial(DenialStage::Invalid, path));
    };
    let normalized = normalize(Path::new(&unified));
    let text = normalized.to_string_lossy();
    let lists = context.policy.file_lists(access);
    if lists
        .blocked
        .iter()
        .any(|prefix| path_starts_with(&text, prefix))
    {
        return Err(denial(DenialStage::Blocked, &text));
    }
    if normalized.starts_with(normalize(context.sandbox))
        || lists
            .allowed
            .iter()
            .any(|prefix| path_starts_with(&text, prefix))
    {
        return Ok(normalized);
    }
    let bit = match access {
        Access::Read => CAPABILITY_FILE_READ,
        Access::Write => CAPABILITY_FILE_WRITE,
    };
    if context.capabilities & bit == 0 {
        return Err(denial(DenialStage::CapabilityMissing, &text));
    }
    let member = if member.is_empty() {
        "FileAccess"
    } else {
        member
    };
    if prompt.permit(member, &normalized, access) {
        Ok(normalized)
    } else {
        Err(denial(DenialStage::UserDeclined, &text))
    }
}

fn has_drive_letter(path: &str) -> bool {
    let bytes = path.as_bytes();
    bytes.len() >= 2 && bytes[0].is_ascii_alphabetic() && bytes[1] == b':'
}

/// The secrets namespace of a program: the display name, else the folder's last
/// component, else `unknown-addin`.
#[must_use]
pub fn secrets_namespace(display_name: &str, folder: &Path) -> String {
    let name = if display_name.is_empty() {
        folder
            .file_name()
            .map(|name| name.to_string_lossy().into_owned())
            .filter(|name| !name.is_empty())
            .unwrap_or_else(|| "unknown-addin".to_owned())
    } else {
        display_name.to_owned()
    };
    format!("com.caddywompus.typescript.secrets/{name}")
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Answer(bool, Vec<(String, PathBuf, Access)>);

    impl FileAccessPrompt for Answer {
        fn permit(&mut self, member: &str, path: &Path, access: Access) -> bool {
            self.1.push((member.to_owned(), path.to_path_buf(), access));
            self.0
        }
    }

    #[test]
    fn matchers() {
        assert!(text_command_starts_with(
            "Fusion.ShowLegalNotice x",
            "Fusion."
        ));
        assert!(!text_command_starts_with("fusion.x", "Fusion."));
        assert!(!text_command_starts_with("anything", ""));
        assert!(http_domain_matches(
            "https://api.example.com/x",
            "example.com"
        ));
        assert!(http_domain_matches(
            "https://EXAMPLE.com:8443/",
            "Example.COM"
        ));
        assert!(!http_domain_matches(
            "https://notexample.com/",
            "example.com"
        ));
        assert!(!http_domain_matches(
            "https://example.com.evil.net/",
            "example.com"
        ));
        assert_eq!(
            url_host("http://user:pw@Host.Name:80/p?q").as_deref(),
            Some("host.name")
        );
        assert_eq!(url_host("http://[::1]:9/").as_deref(), Some("::1"));
        assert!(path_starts_with("/data/project/a.txt", "/data/project"));
        assert!(path_starts_with("/data/project", "/data/project/"));
        assert!(!path_starts_with("/data/projects/a.txt", "/data/project"));
        assert!(secret_key_matches("MyService.apiKey", "myservice."));
        assert!(!secret_key_matches("other", ""));
    }

    #[test]
    fn block_wins_over_allow() {
        let policy = PermissionPolicy {
            text_commands: Lists {
                block_all: false,
                allowed: vec!["Fusion.".into()],
                blocked: vec!["Fusion.Show".into()],
            },
            http_domains: Lists {
                block_all: false,
                allowed: vec!["example.com".into()],
                blocked: vec!["bad.example.com".into()],
            },
            ..PermissionPolicy::default()
        };
        assert_eq!(policy.check_text_command("Fusion.Open"), Ok(()));
        assert_eq!(
            policy
                .check_text_command("Fusion.ShowLegalNotice")
                .unwrap_err()
                .stage,
            DenialStage::Blocked
        );
        assert_eq!(
            policy.check_http_request("https://api.example.com"),
            Ok(true)
        );
        assert_eq!(policy.check_http_request("https://other.org"), Ok(false));
        assert_eq!(
            policy
                .check_http_request("https://x.bad.example.com")
                .unwrap_err()
                .stage,
            DenialStage::Blocked
        );
        let blocked_all = PermissionPolicy {
            http_domains: Lists {
                block_all: true,
                ..Lists::default()
            },
            ..policy
        };
        assert_eq!(
            blocked_all
                .check_http_request("https://api.example.com")
                .unwrap_err()
                .stage,
            DenialStage::BlockAll
        );
    }

    #[test]
    fn listen_checks_loopback_block_range_allow() {
        let policy = PermissionPolicy {
            listen_hosts: Lists {
                block_all: false,
                allowed: vec!["127.0.0.1".into()],
                blocked: vec!["localhost".into()],
            },
            listen_port_min: 8000,
            listen_port_max: 8100,
            ..PermissionPolicy::default()
        };
        assert_eq!(policy.check_listen("127.0.0.1", 8050), Ok(true));
        assert_eq!(policy.check_listen("127.0.0.1", 0), Ok(true));
        assert_eq!(
            policy.check_listen("127.0.0.1", 9000).unwrap_err().stage,
            DenialStage::Blocked
        );
        assert_eq!(
            policy.check_listen("localhost", 8050).unwrap_err().stage,
            DenialStage::Blocked
        );
        assert_eq!(
            policy.check_listen("10.0.0.1", 8050).unwrap_err().stage,
            DenialStage::Invalid
        );
    }

    #[test]
    fn policy_file_round_trips_in_key_order() {
        let dir = tempfile::tempdir().unwrap();
        let policy = PermissionPolicy {
            file_read: Lists {
                block_all: true,
                allowed: vec!["/a".into()],
                blocked: vec!["/b".into()],
            },
            secret_keys: Lists {
                block_all: false,
                allowed: vec!["svc.".into()],
                blocked: Vec::new(),
            },
            listen_port_min: 1,
            listen_port_max: 2,
            block_all_oauth: true,
            ..PermissionPolicy::default()
        };
        policy.save(dir.path()).unwrap();
        let text = std::fs::read_to_string(dir.path().join(POLICY_FILE)).unwrap();
        let positions: Vec<usize> = POLICY_KEYS
            .iter()
            .map(|key| text.find(&format!("\"{key}\"")).unwrap())
            .collect();
        assert!(positions.windows(2).all(|pair| pair[0] < pair[1]));
        assert_eq!(PermissionPolicy::load(dir.path()), policy);
        assert!(reset_policy(dir.path()));
        assert!(!reset_policy(dir.path()));
        assert_eq!(
            PermissionPolicy::load(dir.path()),
            PermissionPolicy::default()
        );
    }

    #[test]
    fn file_gate_relative_paths_stay_in_the_sandbox() {
        let policy = PermissionPolicy {
            file_read: Lists {
                block_all: false,
                allowed: Vec::new(),
                blocked: vec!["/box/secret".into()],
            },
            ..PermissionPolicy::default()
        };
        let context = GateContext {
            sandbox: Path::new("/box"),
            policy: &policy,
            capabilities: DESKTOP_CAPABILITIES,
        };
        let mut prompt = Answer(false, Vec::new());
        // A relative path inside the sandbox ignores the block list.
        assert_eq!(
            sanitize_path(
                "secret/a.txt",
                Access::Read,
                "fs.readFileSync",
                Some(&context),
                &mut prompt
            ),
            Ok(PathBuf::from("/box/secret/a.txt"))
        );
        assert_eq!(
            sanitize_path("sub\\b.txt", Access::Read, "", Some(&context), &mut prompt),
            Ok(PathBuf::from("/box/sub/b.txt"))
        );
        for bad in ["../out.txt", "a/../../out", "ab:c", "sub/x:y"] {
            assert_eq!(
                sanitize_path(bad, Access::Read, "", Some(&context), &mut prompt)
                    .unwrap_err()
                    .stage,
                DenialStage::Invalid,
                "{bad}"
            );
        }
        assert!(prompt.1.is_empty());
    }

    #[test]
    fn file_gate_absolute_paths() {
        let policy = PermissionPolicy {
            file_write: Lists {
                block_all: false,
                allowed: vec!["/data".into()],
                blocked: vec!["/data/locked".into()],
            },
            ..PermissionPolicy::default()
        };
        let context = GateContext {
            sandbox: Path::new("/box"),
            policy: &policy,
            capabilities: DESKTOP_CAPABILITIES,
        };
        let mut prompt = Answer(true, Vec::new());
        assert_eq!(
            sanitize_path(
                "/data/x/../y.txt",
                Access::Write,
                "m",
                Some(&context),
                &mut prompt
            ),
            Ok(PathBuf::from("/data/y.txt"))
        );
        assert_eq!(
            sanitize_path(
                "/data/locked/y",
                Access::Write,
                "m",
                Some(&context),
                &mut prompt
            )
            .unwrap_err()
            .stage,
            DenialStage::Blocked
        );
        assert_eq!(
            sanitize_path(
                "/box/inner",
                Access::Write,
                "m",
                Some(&context),
                &mut prompt
            ),
            Ok(PathBuf::from("/box/inner"))
        );
        assert!(prompt.1.is_empty());
        assert_eq!(
            sanitize_path(
                "/elsewhere/f",
                Access::Write,
                "",
                Some(&context),
                &mut prompt
            ),
            Ok(PathBuf::from("/elsewhere/f"))
        );
        assert_eq!(
            prompt.1,
            [(
                "FileAccess".to_owned(),
                PathBuf::from("/elsewhere/f"),
                Access::Write
            )]
        );
        let mut decline = Answer(false, Vec::new());
        assert_eq!(
            sanitize_path(
                "/elsewhere/f",
                Access::Write,
                "m",
                Some(&context),
                &mut decline
            )
            .unwrap_err()
            .stage,
            DenialStage::UserDeclined
        );
        let read_only = GateContext {
            capabilities: CAPABILITY_FILE_READ,
            ..context.clone()
        };
        assert_eq!(
            sanitize_path(
                "/elsewhere/f",
                Access::Write,
                "m",
                Some(&read_only),
                &mut prompt
            )
            .unwrap_err()
            .stage,
            DenialStage::CapabilityMissing
        );
        assert_eq!(
            sanitize_path("/elsewhere/f", Access::Read, "m", None, &mut prompt)
                .unwrap_err()
                .stage,
            DenialStage::Invalid
        );
    }

    #[test]
    fn capability_defaults_and_secrets_namespace() {
        assert_eq!(apply_host_default(0), 0x1fff);
        assert_eq!(apply_host_default(1), 1);
        assert!(is_desktop_member_available(0x1fff));
        assert!(is_desktop_member_available(0x3fff));
        assert!(!is_desktop_member_available(7));
        assert_eq!(
            secrets_namespace("Shown", Path::new("/p/Folder")),
            "com.caddywompus.typescript.secrets/Shown"
        );
        assert_eq!(
            secrets_namespace("", Path::new("/p/Folder")),
            "com.caddywompus.typescript.secrets/Folder"
        );
        assert_eq!(
            secrets_namespace("", Path::new("")),
            "com.caddywompus.typescript.secrets/unknown-addin"
        );
    }
}
