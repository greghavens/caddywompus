//! Startup switches, file associations and restart handoff.
use std::{
    collections::BTreeSet,
    path::{Path, PathBuf},
    time::Duration,
};
use url::Url;

const SWITCHES: &[&str] = &[
    "AutoCAD",
    "Inventor",
    "TestingDashboard",
    "ClearUserCache",
    "offlineStart",
    "serviceUtil",
    "nologo",
    "activateTestingContext",
];

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Launch {
    switches: BTreeSet<&'static str>,
    pub files: Vec<PathBuf>,
    /// Indices of local recipe archives in the ordered file list.
    pub recipes: BTreeSet<usize>,
    pub unknown: Vec<String>,
    pub ambiguous: Vec<String>,
}

fn local_file(text: &str) -> Option<PathBuf> {
    let url = Url::parse(text).ok()?;
    if url.scheme() != "file" || url.query().is_some() || url.fragment().is_some() {
        return None;
    }
    let path = url.to_file_path().ok()?;
    (path.is_absolute() && !path.as_os_str().as_encoded_bytes().contains(&0)).then_some(path)
}

fn target(arg: &str) -> Option<(PathBuf, bool)> {
    if let Some((scheme, body)) = arg.split_once("://") {
        if scheme.eq_ignore_ascii_case("file") {
            return local_file(arg).map(|path| (path, false));
        }
        if !scheme.eq_ignore_ascii_case("fusion360") {
            return None;
        }
        let mut open = false;
        let mut recipe = false;
        let mut file = None;
        for pair in body.trim_start_matches('?').split('&') {
            let (key, value) = pair.split_once('=')?;
            if key.eq_ignore_ascii_case("command") {
                open = value.eq_ignore_ascii_case("open")
            }
            if key.eq_ignore_ascii_case("privateInfo") {
                recipe = url::form_urlencoded::parse(pair.as_bytes()).next()?.1 == "Tinkercad";
            }
            if key.eq_ignore_ascii_case("file") {
                if file.is_some() {
                    return None;
                }
                file = local_file(value).or_else(|| {
                    let decoded = url::form_urlencoded::parse(pair.as_bytes()).next()?.1;
                    local_file(&decoded)
                });
            }
        }
        return if open {
            file.map(|path| (path, recipe))
        } else {
            None
        };
    }
    (!arg.is_empty()).then(|| (PathBuf::from(arg), false))
}

impl Launch {
    /// Separate host switches from files without consuming other subsystems' options.
    pub fn parse(args: &[String], guess: bool) -> Self {
        let mut out = Self::default();
        let mut positional = false;
        let mut args = args.iter();
        while let Some(arg) = args.next() {
            if !positional && arg == "--" {
                positional = true;
                continue;
            }
            if !positional
                && let Some(name) = arg.strip_prefix("--").or_else(|| arg.strip_prefix('-'))
            {
                if name.eq_ignore_ascii_case("setMCPServerPortOption")
                    || name.eq_ignore_ascii_case("execute")
                {
                    out.unknown.push(arg.clone());
                    if let Some(value) = args.next() {
                        out.unknown.push(value.clone());
                    }
                    continue;
                }
                let exact = SWITCHES.iter().find(|key| key.eq_ignore_ascii_case(name));
                let mut candidates = SWITCHES.iter().filter(|key| {
                    key.get(..name.len())
                        .is_some_and(|p| p.eq_ignore_ascii_case(name))
                });
                if let Some(key) = exact {
                    out.switches.insert(key);
                } else if guess
                    && !name.is_empty()
                    && let Some(key) = candidates.next()
                {
                    if candidates.next().is_some() {
                        out.ambiguous.push(arg.clone());
                    } else {
                        out.switches.insert(key);
                    }
                } else {
                    out.unknown.push(arg.clone());
                }
            } else if let Some((path, recipe)) = target(arg) {
                if recipe {
                    out.recipes.insert(out.files.len());
                }
                out.files.push(path);
            } else {
                out.unknown.push(arg.clone());
            }
        }
        out
    }
    pub fn has(&self, name: &str) -> bool {
        self.switches
            .iter()
            .any(|key| key.eq_ignore_ascii_case(name))
    }
    pub fn startup(
        &self,
        env: &Environment,
        counter: i32,
        modifiers: u32,
        splash_safe: bool,
        multiple: bool,
    ) -> Startup {
        let reason = if self.has("serviceUtil") {
            Some(Reason::Requested)
        } else if counter >= 2 {
            Some(Reason::FailedStarts)
        } else if modifiers == 0x06000000 || splash_safe {
            Some(Reason::User)
        } else {
            None
        };
        let normal_path = !self.has("serviceUtil") && counter < 2 && modifiers != 0x06000000;
        let utility = reason.filter(|_| !env.disable_utility);
        Startup {
            utility,
            counter: match utility {
                None => counter.saturating_add(1),
                Some(Reason::FailedStarts) => 0,
                _ => counter,
            },
            splash: normal_path && !self.has("nologo"),
            prompt: normal_path
                && multiple
                && !env.restart
                && !env.stream
                && !self.has("activateTestingContext"),
            offline: env.force_offline || self.has("offlineStart"),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Environment {
    pub restart: bool,
    pub stream: bool,
    pub parent: Option<i32>,
    pub disable_utility: bool,
    pub force_offline: bool,
    pub internal_previews: bool,
    pub exit_on_addin_error: bool,
}
impl Environment {
    pub fn read(get: impl Fn(&str) -> String) -> Self {
        let pid = get("_FUSION_PARENT_PID_INTERNAL_");
        let pid = pid.trim_start();
        let sign = usize::from(pid.starts_with(['+', '-']));
        let len = sign + pid[sign..].bytes().take_while(u8::is_ascii_digit).count();
        Self {
            restart: get("RESTART_FUSION") == "1",
            stream: get("CHOTAY_APP") == "1",
            parent: pid[..len].parse().ok(),
            disable_utility: get("FUSION_SERVICE_UTILITY") == "DISABLE",
            force_offline: get("NEUTRON_FORCE_OFFLINE").eq_ignore_ascii_case("yes"),
            internal_previews: !get("NEUTRON_SHOW_INTERNAL_PREVIEW_FEATURES").is_empty(),
            exit_on_addin_error: get("NEUTRON_EXIT_ON_ADDIN_LOAD_FAILURE") == "1",
        }
    }
    pub fn wait_for_parent(&self) {
        if let Some(pid) = self
            .parent
            .filter(|p| *p > 0 && *p as u32 != std::process::id())
        {
            let path = PathBuf::from(format!("/proc/{pid}"));
            for _ in 0..30 {
                if !path.exists() {
                    break;
                }
                std::thread::sleep(Duration::from_secs(1));
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    Requested,
    FailedStarts,
    User,
}
#[derive(Debug, PartialEq, Eq)]
pub struct Startup {
    pub utility: Option<Reason>,
    pub counter: i32,
    pub splash: bool,
    pub prompt: bool,
    pub offline: bool,
}

pub fn counter(dir: &Path) -> i32 {
    let data = std::fs::read(dir.join("SafeModeCounter.json")).unwrap_or_default();
    serde_json::from_slice::<serde_json::Value>(&data)
        .ok()
        .and_then(|value| value["counter"].as_f64())
        .filter(|x| x.fract() == 0.0)
        .unwrap_or_default() as i32
}
fn save(dir: &Path, count: i32) -> std::io::Result<()> {
    std::fs::create_dir_all(dir)?;
    std::fs::write(
        dir.join("SafeModeCounter.json"),
        serde_json::json!({"counter":count}).to_string(),
    )
}
impl Startup {
    pub fn begin(&self, dir: &Path) -> std::io::Result<()> {
        save(dir, self.counter)?;
        let marker = dir.join("SafeModeSession");
        if self.utility.is_some() {
            std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(marker)
                .map(|_| ())
                .or_else(|e| {
                    if e.kind() == std::io::ErrorKind::AlreadyExists {
                        Ok(())
                    } else {
                        Err(e)
                    }
                })
        } else {
            match std::fs::remove_file(marker) {
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
                result => result,
            }
        }
    }
    pub fn ready(&self, dir: &Path) -> std::io::Result<()> {
        save(dir, 0)
    }
}

#[test]
fn recipe_requests_are_local_and_scoped_to_one_open() {
    let launch = Launch::parse(
        &[
            "model.zip".into(),
            "fusion360://command=open&privateInfo=Tinkercad&file=file%3A%2F%2F%2Fpart.zip".into(),
            "fusion360://command=open&privateInfo=Tinkercad&file=https://example.org/file.zip"
                .into(),
            "fusion360://command=open&privateInfo=tinkercad&file=file:///part.zip".into(),
        ],
        false,
    );
    assert_eq!(launch.files.len(), 3);
    assert_eq!(launch.recipes, BTreeSet::from([1]));
    assert_eq!(launch.unknown.len(), 1);
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn switches_and_files() {
        let args = [
            "--a",
            "-NoLogo",
            "--nologo",
            "--AUTOCAD",
            "--AutoCAD",
            "--setMCPServerPortOption",
            "8080",
            "a.f3d",
            "fusion360://command=open&file=file:///tmp/a%20b.c3d",
            "fusion360://command=open&file=https://example.invalid",
            "--",
            "-b.c3d",
        ]
        .map(String::from);
        let launch = Launch::parse(&args, true);
        assert_eq!(launch.ambiguous, ["--a"]);
        assert!(launch.has("nologo") && launch.has("autocad"));
        assert_eq!(
            launch.files,
            ["a.f3d", "/tmp/a b.c3d", "-b.c3d"].map(PathBuf::from)
        );
        assert!(Launch::parse(&args, false).ambiguous.is_empty());
    }
    #[test]
    fn startup_counter_and_user_paths() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        let launch = Launch::default();
        let env = Environment::default();
        for n in 0..=2 {
            assert_eq!(counter(root), n);
            let plan = launch.startup(&env, n, 0, false, true);
            assert_eq!(plan.prompt, n < 2);
            plan.begin(root).unwrap();
            assert_eq!(root.join("SafeModeSession").exists(), n == 2);
        }
        assert_eq!(counter(root), 0);
        let disabled = Environment::read(|key| {
            match key {
                "FUSION_SERVICE_UTILITY" => "DISABLE",
                "NEUTRON_FORCE_OFFLINE" => "Yes",
                "_FUSION_PARENT_PID_INTERNAL_" => " +42tail",
                _ => "",
            }
            .to_owned()
        });
        assert_eq!(disabled.parent, Some(42));
        let plan = launch.startup(&disabled, 2, 0, false, false);
        assert!(plan.utility.is_none() && plan.offline);
        plan.begin(root).unwrap();
        assert!(!root.join("SafeModeSession").exists());
        plan.ready(root).unwrap();
        assert_eq!(counter(root), 0);
        assert_eq!(
            launch.startup(&env, 1, 0x06000000, false, true).utility,
            Some(Reason::User)
        );
        assert_eq!(
            launch.startup(&env, 1, 0x06000001, false, true).utility,
            None
        );
    }
}
