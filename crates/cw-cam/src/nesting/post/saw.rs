//! Saw processor job settings and board infeed records.

use crate::nesting::model::ResultSheet;
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};

/// Options decoded from a saw processor invocation.
#[derive(Debug, Clone, PartialEq)]
pub struct Options {
    /// Input nest or list.
    pub file: String,
    /// Read a list of jobs.
    pub batch: bool,
    /// Prefix names with the working directory.
    pub prefix: bool,
    /// Update the job list.
    pub update_list: bool,
    /// Help requested.
    pub help: bool,
    /// Font style file.
    pub style: String,
    /// First font subprogram address.
    pub address: i32,
    /// Label output flags.
    pub text_format: i32,
    /// Preserve lower case.
    pub lowercase: bool,
    /// English to metric conversion.
    pub metric: bool,
    /// Large-cut size, X pivot, Y pivot.
    pub cut: [f32; 3],
    /// NC output flags.
    pub nc_format: i32,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            file: String::new(),
            batch: false,
            prefix: false,
            update_list: false,
            help: false,
            style: String::new(),
            address: 9000,
            text_format: 1,
            lowercase: false,
            metric: false,
            cut: [200., 0., 0.],
            nc_format: 0,
        }
    }
}

impl Options {
    /// Decode ordered arguments after the executable. Only the first two
    /// bytes of an option participate in the case-sensitive match.
    pub fn parse(args: &[&str]) -> Result<Self, String> {
        let mut opts = Self::default();
        let mut args = args.iter().copied();
        while let Some(opt) = args.next() {
            let mut value = || {
                args.next()
                    .ok_or_else(|| format!("missing argument for {opt}"))
            };
            match opt.as_bytes().get(..2) {
                Some(b"-F") => opts.file = value()?.trim_end().into(),
                Some(b"-B") => opts.batch = true,
                Some(b"-W") => opts.prefix = true,
                Some(b"-L") => opts.update_list = true,
                Some(b"-H") => {
                    opts.help = true;
                    break;
                }
                Some(b"-S") => opts.style = value()?.trim_end().into(),
                Some(b"-P") => opts.address = value()?.trim().parse().unwrap_or(9000),
                Some(b"-O") => opts.text_format = value()?.trim().parse().unwrap_or(1),
                Some(b"-C") => opts.lowercase = true,
                Some(b"-T") => opts.metric = true,
                Some(b"-X") => {
                    let fields = value()?
                        .split(';')
                        .map(|s| {
                            s.trim()
                                .parse::<f32>()
                                .ok()
                                .filter(|x| x.is_finite())
                                .ok_or("invalid saw pivot")
                        })
                        .collect::<Result<Vec<_>, _>>()?;
                    opts.cut = fields
                        .try_into()
                        .map_err(|_| "expected cut size and two pivots")?;
                }
                Some(b"-N") => {
                    opts.nc_format = value()?.trim().parse().map_err(|_| "invalid NC format")?
                }
                _ => return Err(format!("unknown saw option {opt}")),
            }
        }
        Ok(opts)
    }
}

/// Resolved processing directories and settings.
#[derive(Clone, Debug, PartialEq)]
pub struct Job {
    /// Font directory.
    pub fonts: PathBuf,
    /// Executable directory.
    pub executables: PathBuf,
    /// First line of the selected workdir file.
    pub working_directory: PathBuf,
    /// Decoded processor arguments.
    pub options: Options,
}

impl Job {
    /// Resolve the work-directory file before processing any arguments.
    /// The supplied environment is used without changing process state.
    pub fn load(
        base: &Path,
        env: &BTreeMap<String, String>,
        args: &[&str],
    ) -> Result<Self, String> {
        let get = |key: &str, default: &str| {
            env.get(key)
                .map(|x| x.trim_end())
                .filter(|x| !x.is_empty())
                .unwrap_or(default)
                .to_owned()
        };
        let fonts = base.join(get("MSI_FONT", "./tmp"));
        let executables = base.join(get("MSI_EXEC", "./trunest"));
        let filename = format!("workdir.{}", get("MSI_USER", "DIR"));
        let local = base.join(&filename);
        let config = if local.exists() {
            local
        } else {
            fonts.join(filename)
        };
        let text = fs::read_to_string(&config).map_err(|e| format!("{}: {e}", config.display()))?;
        let directory = text
            .lines()
            .next()
            .map(str::trim_end)
            .filter(|s| !s.is_empty())
            .ok_or("empty working directory")?;
        Ok(Self {
            fonts,
            executables,
            working_directory: base.join(directory),
            options: Options::parse(args)?,
        })
    }

    /// Input file resolved in the configured directory when requested.
    pub fn input(&self) -> PathBuf {
        if self.options.prefix {
            self.working_directory.join(&self.options.file)
        } else {
            PathBuf::from(&self.options.file)
        }
    }
}

/// Output family selected by the optional machine tonnage suffix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Family {
    /// Standard cutting output.
    Gerber,
    /// Plotter output.
    Hpgl,
    /// LPT laser XML.
    Lpt,
    /// Virtek laser XML.
    Ltg,
}

impl Family {
    /// Resolve the output family and remove the suffix from the machine name.
    pub fn machine(name: &str) -> Result<(&str, Self), String> {
        let Some((name, tonnage)) = name.split_once(';') else {
            return Ok((name, Self::Gerber));
        };
        let n = tonnage
            .trim()
            .parse::<i32>()
            .map_err(|_| "invalid tonnage")?;
        Ok((
            name,
            match n {
                91..=94 => Self::Lpt,
                95..=99 => Self::Ltg,
                100..=7475 => Self::Hpgl,
                _ => Self::Gerber,
            },
        ))
    }
}

impl ResultSheet {
    /// Single-pattern board infeed record for one saw job. The processor
    /// truncates planar dimensions to micrometres and rounds thickness.
    pub fn saw_infeed(&self, schedule: &str) -> Result<String, String> {
        if schedule.contains(['\r', '\n']) || schedule.trim().is_empty() {
            return Err("invalid schedule".into());
        }
        let dimension = |mm: f64, round: bool| -> Result<u32, String> {
            let value = ((mm / 25.4) as f32) * 25400. + if round { 0.5 } else { 0. };
            if !(1. ..100_000_000.).contains(&value) {
                return Err("board dimension outside infeed field".into());
            }
            Ok(value as u32)
        };
        let x = dimension(self.upper.0 - self.lower.0, false)?;
        let y = dimension(self.upper.1 - self.lower.1, false)?;
        let h = dimension(self.thickness, true)?;
        let schedule = schedule.trim_end();
        Ok(format!(
            "InfeeddatSchedulename={schedule}\r\nInfeeddatPatternnumber=0001\r\nInfeeddatBoardColumnsize={x:08}\r\nInfeeddatBoardRowsize={y:08}\r\nInfeeddatBoardthickness={h:08}\r\nInfeeddatTurncode=0\r\nInfeeddatQuantityBoards=0001\r\nInfeeddatQuantityStripes=0001\r\nInfeeddatQuantityColumns=0001\r\nInfeeddatLastBook=0\r\nBookID=1\r\nManualPattern=0\r\n"
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn environment_lookup_and_option_order() {
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        fs::create_dir_all(dir.join("tmp")).unwrap();
        let env = BTreeMap::from([
            ("MSI_USERDIR".into(), "unused".into()),
            ("MSI_FONT".into(), String::new()),
        ]);
        assert!(
            Job::load(&dir, &env, &["-bad"])
                .unwrap_err()
                .contains("workdir.DIR")
        );
        fs::write(dir.join("tmp/workdir.DIR"), "jobs\r\n1\r\n").unwrap();
        let job = Job::load(
            &dir,
            &env,
            &[
                "-Fxyz",
                "part.MSI",
                "-W",
                "-X",
                "120;1.5;-3",
                "-T",
                "-O",
                "bad",
            ],
        )
        .unwrap();
        assert_eq!(job.input(), dir.join("jobs/part.MSI"));
        assert_eq!(job.options.cut, [120., 1.5, -3.]);
        assert_eq!(job.options.text_format, 1);
        fs::write(dir.join("workdir.DIR"), "local\n").unwrap();
        assert_eq!(
            Job::load(&dir, &env, &[]).unwrap().working_directory,
            dir.join("local")
        );
        fs::remove_dir_all(dir).unwrap();
        assert!(Options::parse(&["-f"]).is_err());
        assert!(Options::parse(&["-F"]).is_err());
        assert_eq!(Family::machine("tool;94").unwrap(), ("tool", Family::Lpt));
        assert_eq!(Family::machine("tool;95").unwrap(), ("tool", Family::Ltg));
        assert_eq!(Family::machine("tool;100").unwrap(), ("tool", Family::Hpgl));
    }
}
