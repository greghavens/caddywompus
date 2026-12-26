//! Local batch simulator. Call only for trusted schematics and models:
//! SPICE input can contain simulator commands.
use super::{
    design::SpiceDesign,
    final_net::{file_name, final_netlist},
    netlist::{ExportHeader, Netlist, NetlistContext, export_netlist},
    results::{Results, parse},
    settings::SimSettings,
    verify::verify,
};
use std::{
    fs, io,
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::atomic::{AtomicU64, Ordering},
    time::{Duration, Instant},
};

/// Files and parsed vectors retained after the private run directory is removed.
#[derive(Debug)]
pub struct Simulation {
    /// Parsed plot data.
    pub results: Results,
    /// Batch log text.
    pub log: String,
    /// ASCII plot as written by the simulator.
    pub raw: String,
    /// Verified schematic netlist.
    pub netlist: String,
    /// Deck passed to the simulator.
    pub final_netlist: String,
}

/// Local console executable, model search path, and batch run deadline.
#[derive(Clone, Debug)]
pub struct Simulator {
    /// Console program path.
    pub executable: PathBuf,
    /// Model directories in search order.
    pub model_dirs: Vec<PathBuf>,
    /// Wall-clock limit for a run.
    pub timeout: Duration,
}

struct RunDir(PathBuf);
impl Drop for RunDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
impl RunDir {
    fn create() -> io::Result<Self> {
        static NEXT: AtomicU64 = AtomicU64::new(0);
        let root = fs::canonicalize(std::env::temp_dir())?;
        let mut builder = fs::DirBuilder::new();
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            builder.mode(0o700);
        }
        loop {
            let n = NEXT.fetch_add(1, Ordering::Relaxed);
            let path = root.join(format!("cw-spice-{}-{n}", std::process::id()));
            match builder.create(&path) {
                Ok(()) => return Ok(Self(path)),
                Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
                Err(e) => return Err(e),
            }
        }
    }
}
fn invalid(s: impl Into<String>) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidInput, s.into())
}

fn source_path(dir: &Path, name: &str) -> io::Result<PathBuf> {
    let name = file_name(name).rsplit(char::from(92)).next().unwrap_or("");
    if name.is_empty()
        || name == "."
        || name == ".."
        || name.contains(':')
        || name.eq_ignore_ascii_case("spice.rc")
        || name.eq_ignore_ascii_case(".spiceinit")
        || name.to_ascii_lowercase().starts_with("circuit.sch.")
    {
        return Err(invalid("invalid digital source file name"));
    }
    Ok(dir.join(name))
}
impl Simulator {
    /// Use a specific ngspice binary.
    pub fn new(executable: impl Into<PathBuf>) -> Self {
        Self {
            executable: executable.into(),
            model_dirs: vec![],
            timeout: Duration::from_secs(300),
        }
    }
    /// Find the last installed console simulator in the configured binary folders.
    pub fn find(folders: &[PathBuf]) -> Option<Self> {
        folders.iter().rev().find_map(|d| {
            ["ngspice_con.exe", "ngspice"]
                .into_iter()
                .map(|name| d.join(name))
                .find(|p| p.is_file())
                .map(Self::new)
        })
    }
    /// Generate and run a simulation with the schematic's source names and data.
    pub fn simulate(
        &self,
        design: &SpiceDesign<'_>,
        settings: &SimSettings,
        header: &ExportHeader,
    ) -> io::Result<Simulation> {
        let settings = settings.for_run(design);
        let ctx = NetlistContext {
            temperature: settings.temperature.clone(),
            analysis: settings.analysis.clone(),
            model_dirs: self.model_dirs.clone(),
        };
        let net = export_netlist(design, &ctx, header);
        self.execute(net, &settings, Some(design))
    }
    /// Run an already exported netlist with netlist-level source names.
    pub fn run(&self, net: Netlist, settings: &SimSettings) -> io::Result<Simulation> {
        self.execute(net, settings, None)
    }
    fn execute(
        &self,
        net: Netlist,
        settings: &SimSettings,
        design: Option<&SpiceDesign<'_>>,
    ) -> io::Result<Simulation> {
        let mut settings = settings.clone();
        settings
            .validate(true)
            .map_err(|messages| invalid(messages.join("\n")))?;
        if net.digital_connected && matches!(settings.analysis.as_str(), "AC" | "DC") {
            return Err(invalid(
                "digital devices require transient or operating point analysis",
            ));
        }
        let text = net.text.replace("\r\n", "\n");
        verify(&text, true, net.ground_connected || net.digital_connected)
            .map_err(|messages| invalid(messages.join("\n")))?;
        let final_net = final_netlist(&text, &settings, "circuit.sch.sim", true)
            .ok_or_else(|| invalid("unknown analysis"))?;
        if !final_net.runnable {
            return Err(invalid("model file name contains whitespace"));
        }
        let exe = fs::canonicalize(&self.executable)?;
        let root = exe
            .parent()
            .and_then(Path::parent)
            .ok_or_else(|| invalid("missing simulator directory"))?;
        let scratch = RunDir::create()?;
        let dir = &scratch.0;
        for folder in &self.model_dirs {
            if !folder.is_dir() {
                continue;
            }
            for file in fs::read_dir(folder)? {
                let file = file?;
                if !file.file_type()?.is_file() {
                    continue;
                }
                let name = file.file_name();
                let Ok(dst) = source_path(dir, &name.to_string_lossy()) else {
                    continue;
                };
                if !dst.exists() {
                    fs::copy(file.path(), dst)?;
                }
            }
        }
        if let Some(design) = design {
            for part in design.parts() {
                if !design.is_digital_source(part, &self.model_dirs) {
                    continue;
                }
                let name = design.digital_source_file(part);
                if name.is_empty() {
                    continue;
                }
                let dst = source_path(dir, &name)?;
                let data = design.attribute_text(part, "EAGLE_DIGITAL_SOURCE_DATA");
                if !data.is_empty() {
                    fs::write(dst, data)?
                } else {
                    let src = design
                        .drawing_dir
                        .as_deref()
                        .unwrap_or(Path::new("."))
                        .join(name);
                    if src.is_file() {
                        fs::copy(src, dst)?;
                    } else if !dst.is_file() {
                        return Err(io::Error::new(
                            io::ErrorKind::NotFound,
                            "digital source file missing",
                        ));
                    }
                }
            }
        }
        fs::write(dir.join("circuit.sch.net"), &text)?;
        fs::write(dir.join("circuit.sch.final.net"), &final_net.text)?;
        fs::write(dir.join("spice.rc"), "set ngbehavior=psa\n")?;
        let mut cmd = Command::new(&exe);
        cmd.current_dir(dir)
            .args(["-b", "-o", "circuit.sch.sim.txt", "circuit.sch.final.net"])
            .env("SPICE_USERINIT_DIR", dir)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        let scripts = root.join("share/ngspice/scripts");
        if scripts.is_dir()
            || exe
                .extension()
                .is_some_and(|s| s.eq_ignore_ascii_case("exe"))
        {
            cmd.env("SPICE_LIB_DIR", root.join("."))
                .env("SPICE_SCRIPTS", scripts);
        }
        let mut child = cmd.spawn()?;
        let start = Instant::now();
        let status = loop {
            match child.try_wait() {
                Ok(Some(status)) => break status,
                Ok(None) if start.elapsed() < self.timeout => {
                    std::thread::sleep(Duration::from_millis(10))
                }
                result => {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err(result.err().unwrap_or_else(|| {
                        io::Error::new(io::ErrorKind::TimedOut, "SPICE batch timed out")
                    }));
                }
            }
        };
        let log = fs::read(dir.join("circuit.sch.sim.txt"))
            .map(|b| String::from_utf8_lossy(&b).into_owned())
            .unwrap_or_default();
        if !status.success() {
            return Err(io::Error::other(format!(
                "simulator exited with {status}\n{log}"
            )));
        }
        let raw = fs::read_to_string(dir.join("circuit.sch.sim"))
            .map_err(|e| io::Error::new(e.kind(), format!("{e}\n{log}")))?;
        let results = parse(&raw)
            .filter(|r| {
                r.analysis.as_ref() == Some(&settings.analysis)
                    && !r.values.is_empty()
                    && r.values.iter().all(|v| !v.is_empty())
            })
            .ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("unexpected simulation output\n{log}"),
                )
            })?;
        Ok(Simulation {
            results,
            log,
            raw,
            netlist: text,
            final_netlist: final_net.text,
        })
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;
    fn circuit() -> Netlist {
        Netlist{ground_connected:true,digital_connected:false,text:"* divider\n.TEMP=25.0\n* --------- .OPTIONS ---------\nV_SRC IN 0 2\nR_A IN OUT 1k\nR_B OUT 0 1k\n* --------- simulation ---------\n.END\n".into()}
    }
    fn program(dir: &Path, body: &str) -> Simulator {
        let bin = dir.join("bin");
        fs::create_dir_all(&bin).unwrap();
        let path = bin.join("ngspice_con.exe");
        fs::write(&path, format!("#!/bin/sh\nset -eu\n{body}\n")).unwrap();
        fs::set_permissions(&path, fs::Permissions::from_mode(0o700)).unwrap();
        Simulator::find(&[bin]).unwrap()
    }
    #[test]
    fn batch_environment_results_and_cleanup() {
        let root = RunDir::create().unwrap();
        let mut sim = program(
            &root.0,
            r#"
test "$*" = "-b -o circuit.sch.sim.txt circuit.sch.final.net"
test "$SPICE_USERINIT_DIR" = "$PWD"
test "$SPICE_LIB_DIR/share/ngspice/scripts" -ef "$SPICE_SCRIPTS"
test -s circuit.sch.net && test -s model.mdl
grep -q 'set ngbehavior=psa' spice.rc
grep -q 'write circuit.sch.sim' "$4"
echo "$PWD" > "$3"
printf 'Title: divider\r\nDate: d\r\nPlotname: Operating Point\r\nFlags: real\r\nNo. Variables: 1\r\nNo. Points: 1\r\nVariables:\r\n\t0\tout\tvoltage\r\nValues:\r\n 0\t1.0\r\n' > circuit.sch.sim
"#,
        );
        fs::create_dir_all(root.0.join("share/ngspice/scripts")).unwrap();
        let models = root.0.join("models");
        fs::create_dir(&models).unwrap();
        fs::write(models.join("model.mdl"), "model").unwrap();
        fs::write(models.join("spice.rc"), "other").unwrap();
        sim.model_dirs.push(models);
        let run = sim.run(circuit(), &SimSettings::default()).unwrap();
        assert_eq!(run.results.values, [vec![1.]]);
        assert!(!Path::new(run.log.trim()).exists());
        assert!(parse(&run.raw.replace("Points: 1", "Points: 2")).is_none());
    }
    #[test]
    fn timeout_and_failures_do_not_reuse_output() {
        let root = RunDir::create().unwrap();
        let cfg = SimSettings::default();
        let sim = program(&root.0, r#"echo invalid > "$3"; exit 2"#);
        assert!(
            sim.run(circuit(), &cfg)
                .unwrap_err()
                .to_string()
                .contains("invalid")
        );
        let mut sim = program(&root.0, "exec sleep 5");
        sim.timeout = Duration::from_millis(20);
        assert_eq!(
            sim.run(circuit(), &cfg).unwrap_err().kind(),
            io::ErrorKind::TimedOut
        );
        let mut net = circuit();
        net.ground_connected = false;
        assert_eq!(
            sim.run(net, &cfg).unwrap_err().kind(),
            io::ErrorKind::InvalidInput
        );
    }
}
