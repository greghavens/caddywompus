//! The machine-simulation stream (`.sim`): records, motion flags, NC commands, issue severity,
//! the text writer and the reader (with tail mode for a stream still being written); the engine
//! options and the collision checker ([`engine`]).

pub mod chain;
pub mod engine;
pub mod euler;
pub mod format;
pub mod radius;

use std::io::{self, BufRead, Read, Write};
use std::path::Path;

use format::{LineCursor, escape, format_g17};

/// File signature keyword.
pub const SIGNATURE: &str = "TextFileSimulationStream:";

/// A frame: origin, x-axis direction and z-axis direction.
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// Origin.
    pub origin: [f64; 3],
    /// X-axis direction.
    pub x: [f64; 3],
    /// Z-axis direction.
    pub z: [f64; 3],
}

impl Frame {
    /// The identity frame.
    pub const IDENTITY: Frame = Frame {
        origin: [0.0; 3],
        x: [1.0, 0.0, 0.0],
        z: [0.0, 0.0, 1.0],
    };

    /// Builds a frame from raw directions: fails when either is zero or when they are not
    /// perpendicular (|dot| > 1e-10 on the raw vectors); otherwise normalises them.
    #[must_use]
    pub fn make(origin: [f64; 3], x: [f64; 3], z: [f64; 3]) -> Option<Frame> {
        let dot = x[0] * z[0] + x[1] * z[1] + x[2] * z[2];
        let lx = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]).sqrt();
        let lz = (z[0] * z[0] + z[1] * z[1] + z[2] * z[2]).sqrt();
        if lx == 0.0 || lz == 0.0 || dot.abs() > 1e-10 {
            return None;
        }
        Some(Frame {
            origin,
            x: [x[0] / lx, x[1] / lx, x[2] / lx],
            z: [z[0] / lz, z[1] / lz, z[2] / lz],
        })
    }

    /// The y axis (z × x).
    #[must_use]
    pub fn y(&self) -> [f64; 3] {
        let (z, x) = (self.z, self.x);
        [
            z[1] * x[2] - z[2] * x[1],
            z[2] * x[0] - z[0] * x[2],
            z[0] * x[1] - z[1] * x[0],
        ]
    }
}

/// A helix: start centre, in-plane directions U and V, axial displacement, radii and sweep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Helix {
    /// Start centre.
    pub center: [f64; 3],
    /// First in-plane unit direction (start point = centre + r0·U).
    pub u: [f64; 3],
    /// Second in-plane unit direction.
    pub v: [f64; 3],
    /// Axial displacement (end centre = centre + D).
    pub displacement: [f64; 3],
    /// Start radius.
    pub start_radius: f64,
    /// End radius.
    pub end_radius: f64,
    /// Sweep angle (radians).
    pub sweep: f64,
}

impl Helix {
    /// Point at parameter t in [0, 1].
    #[must_use]
    pub fn point(&self, t: f64) -> [f64; 3] {
        let r = self.start_radius + t * (self.end_radius - self.start_radius);
        let (s, c) = (t * self.sweep).sin_cos();
        std::array::from_fn(|i| {
            self.center[i] + t * self.displacement[i] + r * (c * self.u[i] + s * self.v[i])
        })
    }

    fn to_reals(self) -> [f64; 15] {
        let mut a = [0.0; 15];
        a[0..3].copy_from_slice(&self.center);
        a[3..6].copy_from_slice(&self.u);
        a[6..9].copy_from_slice(&self.v);
        a[9..12].copy_from_slice(&self.displacement);
        a[12] = self.start_radius;
        a[13] = self.end_radius;
        a[14] = self.sweep;
        a
    }

    fn from_reals(a: &[f64; 15]) -> Helix {
        Helix {
            center: [a[0], a[1], a[2]],
            u: [a[3], a[4], a[5]],
            v: [a[6], a[7], a[8]],
            displacement: [a[9], a[10], a[11]],
            start_radius: a[12],
            end_radius: a[13],
            sweep: a[14],
        }
    }
}

/// Section type of a `Section:` record.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SectionType {
    /// `Operation` (0; also an empty token).
    Operation = 0,
    /// `BeforeOperation` (1).
    BeforeOperation = 1,
    /// `AfterOperation` (2).
    AfterOperation = 2,
    /// `NoTool` (3).
    NoTool = 3,
}

impl SectionType {
    fn token(self) -> &'static str {
        match self {
            SectionType::Operation => "Operation",
            SectionType::BeforeOperation => "BeforeOperation",
            SectionType::AfterOperation => "AfterOperation",
            SectionType::NoTool => "NoTool",
        }
    }

    fn from_token(t: &[u8]) -> Option<SectionType> {
        Some(match t {
            b"" | b"Operation" => SectionType::Operation,
            b"BeforeOperation" => SectionType::BeforeOperation,
            b"AfterOperation" => SectionType::AfterOperation,
            b"NoTool" => SectionType::NoTool,
            _ => return None,
        })
    }
}

/// One stream event. Reading, `NCContext:`/`NCTool:` and unknown keywords produce no event;
/// the post chain writes the context and tool records it passes on as the bare
/// `NCContext: 1` and `NCTool: 1` lines.
#[derive(Clone, Debug, PartialEq)]
pub enum Record {
    /// `ApiVersion:`.
    ApiVersion(i32, i32),
    /// `AxisOrdering:` (name, machine part id) pairs.
    AxisOrdering(Vec<(String, String)>),
    /// `AxisValues:`.
    AxisValues(Vec<f64>),
    /// `Command:` (an [`NcCommand`] value, not validated).
    Command(i32),
    /// `Error:` / `Warning:` (keyword chosen from the code's severity).
    Issue {
        /// Issue code.
        code: i32,
        /// Text.
        text: String,
    },
    /// `Helical:`.
    Helical {
        /// Helix.
        helix: Helix,
        /// End point.
        end: [f64; 3],
        /// Feed.
        feed: f64,
        /// Motion flags word.
        flags: u32,
    },
    /// `Linear:`.
    Linear {
        /// Target.
        target: [f64; 3],
        /// Feed.
        feed: f64,
        /// Motion flags word.
        flags: u32,
    },
    /// `Linear5D:`.
    Linear5D {
        /// Target.
        target: [f64; 3],
        /// Tool axis.
        axis: [f64; 3],
        /// Feed.
        feed: f64,
        /// Motion flags word.
        flags: u32,
    },
    /// `Rapid:`.
    Rapid {
        /// Target.
        target: [f64; 3],
        /// Motion flags word.
        flags: u32,
    },
    /// `Rapid5D:`.
    Rapid5D {
        /// Target.
        target: [f64; 3],
        /// Tool axis.
        axis: [f64; 3],
        /// Motion flags word.
        flags: u32,
    },
    /// `MachineId:`.
    MachineId(i32),
    /// `NcProgramId:`.
    NcProgramId(i32),
    /// `OperationId:`.
    OperationId(i32),
    /// `WorkOffset:`.
    WorkOffset(i32),
    /// `PatternOpen:`.
    PatternOpen(i32),
    /// `PatternClose:`.
    PatternClose(i32),
    /// `PatternChildInstance:`.
    PatternChildInstance(i32),
    /// `Section:`.
    Section(SectionType),
    /// `SectionEnd:`.
    SectionEnd,
    /// `NCContext:` (written only; the context data does not go to the file).
    NcContext,
    /// `NCTool:` (written only; the tool data does not go to the file).
    NcTool,
    /// `SimGroup:`.
    SimGroup(String),
    /// `SimGroupEnd:`.
    SimGroupEnd(String),
    /// `NcOutput:`.
    NcOutput(String),
    /// `SpindleSpeed:`.
    SpindleSpeed(f64),
    /// `TaggedFrame:`.
    TaggedFrame {
        /// Tag.
        tag: String,
        /// Base frame tag.
        base: String,
        /// Frame (identity when the stored directions were invalid).
        frame: Frame,
    },
}

/// Severity level of an issue code: 2 (warning) for code 19, 3 (error) otherwise.
#[must_use]
pub fn severity_of_issue(code: i32) -> u8 {
    if code == 19 { 2 } else { 3 }
}

/// Issue code of a failed kinematic solve.
pub const ISSUE_SOLVE_FAILED: i32 = 8;
/// Default (warning) issue code.
pub const ISSUE_DEFAULT_WARNING: i32 = 19;
/// Issue code of a retract to limit on a machine without linear limits.
pub const ISSUE_RETRACT_WITHOUT_LIMITS: i32 = 23;

fn pts(v: &[f64]) -> String {
    v.iter()
        .map(|x| format_g17(*x))
        .collect::<Vec<_>>()
        .join(" ")
}

impl Record {
    /// The record as one line without its LF.
    #[must_use]
    pub fn to_line(&self) -> String {
        match self {
            Record::ApiVersion(a, b) => format!("ApiVersion: {a} {b}"),
            Record::NcContext => "NCContext: 1".to_string(),
            Record::NcTool => "NCTool: 1".to_string(),
            Record::AxisOrdering(list) => {
                let mut s = format!("AxisOrdering: 2 {}", list.len());
                for (n, p) in list {
                    s.push(' ');
                    s.push_str(&escape(n.as_bytes()));
                    s.push(' ');
                    s.push_str(&escape(p.as_bytes()));
                }
                s
            }
            Record::AxisValues(v) => {
                if v.is_empty() {
                    "AxisValues: 1 0".to_string()
                } else {
                    format!("AxisValues: 1 {} {}", v.len(), pts(v))
                }
            }
            Record::Command(c) => format!("Command: 1 {c}"),
            Record::Issue { code, text } => {
                let kw = if severity_of_issue(*code) == 2 {
                    "Warning:"
                } else {
                    "Error:"
                };
                format!("{kw} 1 {code} {}", escape(text.as_bytes()))
            }
            Record::Helical {
                helix,
                end,
                feed,
                flags,
            } => format!(
                "Helical: 1 {} {} {} {flags}",
                pts(&helix.to_reals()),
                pts(end),
                format_g17(*feed)
            ),
            Record::Linear {
                target,
                feed,
                flags,
            } => format!("Linear: 1 {} {} {flags}", pts(target), format_g17(*feed)),
            Record::Linear5D {
                target,
                axis,
                feed,
                flags,
            } => format!(
                "Linear5D: 1 {} {} {} {flags}",
                pts(target),
                pts(axis),
                format_g17(*feed)
            ),
            Record::Rapid { target, flags } => format!("Rapid: 1 {} {flags}", pts(target)),
            Record::Rapid5D {
                target,
                axis,
                flags,
            } => format!("Rapid5D: 1 {} {} {flags}", pts(target), pts(axis)),
            Record::MachineId(v) => format!("MachineId: 1 {v}"),
            Record::NcProgramId(v) => format!("NcProgramId: 1 {v}"),
            Record::OperationId(v) => format!("OperationId: 1 {v}"),
            Record::WorkOffset(v) => format!("WorkOffset: 1 {v}"),
            Record::PatternOpen(v) => format!("PatternOpen: 1 {v}"),
            Record::PatternClose(v) => format!("PatternClose: 1 {v}"),
            Record::PatternChildInstance(v) => format!("PatternChildInstance: 1 {v}"),
            Record::Section(t) => format!("Section: 1 {}", t.token()),
            Record::SectionEnd => "SectionEnd: 1".to_string(),
            Record::SimGroup(n) => format!("SimGroup: 1 {}", escape(n.as_bytes())),
            Record::SimGroupEnd(n) => format!("SimGroupEnd: 1 {}", escape(n.as_bytes())),
            Record::NcOutput(t) => format!("NcOutput: 1 {}", escape(t.as_bytes())),
            Record::SpindleSpeed(v) => format!("SpindleSpeed: 1 {}", format_g17(*v)),
            Record::TaggedFrame { tag, base, frame } => format!(
                "TaggedFrame: 1 {} {} {} {} {}",
                escape(until_nul(tag)),
                escape(until_nul(base)),
                pts(&frame.origin),
                pts(&frame.x),
                pts(&frame.z)
            ),
        }
    }
}

/// The bytes of a string up to its first NUL.
fn until_nul(s: &str) -> &[u8] {
    let b = s.as_bytes();
    &b[..b.iter().position(|&c| c == 0).unwrap_or(b.len())]
}

/// Writer of the text stream. Before its first record it writes `ApiVersion: 1 0` unless that
/// record is itself an `ApiVersion`. A write error clears `is_ok`, after which nothing more is
/// written.
#[derive(Debug)]
pub struct TextFileSimulationStream<W: Write> {
    out: W,
    is_ok: bool,
    api_version_seen: bool,
}

impl<W: Write> TextFileSimulationStream<W> {
    /// Starts a stream: writes the signature line `TextFileSimulationStream: 1 0`.
    pub fn new(out: W) -> Self {
        let mut s = TextFileSimulationStream {
            out,
            is_ok: true,
            api_version_seen: false,
        };
        s.line(&format!("{SIGNATURE} 1 0"));
        s
    }

    fn line(&mut self, l: &str) {
        if !self.is_ok {
            return;
        }
        if self.out.write_all(l.as_bytes()).is_err() || self.out.write_all(b"\n").is_err() {
            self.is_ok = false;
        }
    }

    /// Writes one record.
    pub fn write(&mut self, r: &Record) {
        if !self.api_version_seen {
            self.api_version_seen = true;
            if !matches!(r, Record::ApiVersion(..)) {
                self.line(&Record::ApiVersion(1, 0).to_line());
            }
        }
        self.line(&r.to_line());
    }

    /// False after a write error.
    #[must_use]
    pub fn is_ok(&self) -> bool {
        self.is_ok
    }

    /// Flushes and returns the sink.
    pub fn finish(mut self) -> W {
        let _ = self.out.flush();
        self.out
    }
}

/// Writes records to a `.sim` file (single LF line ends, binary mode).
///
/// # Errors
/// I/O errors creating or writing the file.
pub fn write_file(path: &Path, records: &[Record]) -> io::Result<()> {
    let f = io::BufWriter::with_capacity(32 * 1024, std::fs::File::create(path)?);
    let mut s = TextFileSimulationStream::new(f);
    for r in records {
        s.write(r);
    }
    let ok = s.is_ok();
    let mut f = s.finish();
    f.flush()?;
    if ok {
        Ok(())
    } else {
        Err(io::Error::other(
            "the simulation stream could not be written",
        ))
    }
}

/// Result of reading a stream.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ReadResult {
    /// Events in order.
    pub records: Vec<Record>,
    /// False when the signature was bad or an `AxisValues:` record did not match the ordering.
    pub is_ok: bool,
}

/// Incremental reader state (one instance per stream).
#[derive(Debug, Default)]
pub struct StreamReader {
    axis_count: usize,
    signature_read: bool,
    /// Events so far.
    pub records: Vec<Record>,
    /// Status.
    pub is_ok: bool,
}

impl StreamReader {
    /// A reader before the signature line.
    #[must_use]
    pub fn new() -> Self {
        StreamReader {
            is_ok: true,
            ..StreamReader::default()
        }
    }

    /// Feeds one line (without LF). Returns false once reading must stop.
    pub fn feed_line(&mut self, line: &[u8]) -> bool {
        if !self.is_ok {
            return false;
        }
        let mut c = LineCursor::new(line);
        if !self.signature_read {
            self.signature_read = true;
            let sig = c.read_string();
            let major = c.read_long();
            let minor = c.read_long();
            if sig != SIGNATURE.as_bytes() || major != 1 || minor > 0 {
                self.is_ok = false;
            }
            return self.is_ok;
        }
        let kw = c.read_string();
        if let Some(r) = self.parse(&kw, &mut c) {
            self.records.push(r);
        }
        self.is_ok
    }

    fn parse(&mut self, kw: &[u8], c: &mut LineCursor<'_>) -> Option<Record> {
        if kw == b"ApiVersion:" {
            let a = c.read_long();
            let b = c.read_long();
            return Some(Record::ApiVersion(a, b));
        }
        let known = matches!(
            kw,
            b"AxisOrdering:"
                | b"AxisValues:"
                | b"Command:"
                | b"Error:"
                | b"Warning:"
                | b"Helical:"
                | b"Linear:"
                | b"Linear5D:"
                | b"Rapid:"
                | b"Rapid5D:"
                | b"MachineId:"
                | b"NcProgramId:"
                | b"OperationId:"
                | b"WorkOffset:"
                | b"PatternOpen:"
                | b"PatternClose:"
                | b"PatternChildInstance:"
                | b"Section:"
                | b"SectionEnd:"
                | b"SimGroup:"
                | b"SimGroupEnd:"
                | b"NcOutput:"
                | b"SpindleSpeed:"
                | b"TaggedFrame:"
                | b"NCContext:"
                | b"NCTool:"
        );
        if !known {
            return None;
        }
        let version = c.read_long();
        if kw == b"AxisOrdering:" {
            if version != 1 && version != 2 {
                return None;
            }
            let n = c.read_long();
            if n <= 0 {
                return None;
            }
            let mut list = Vec::new();
            for _ in 0..n {
                let name = c.read_text();
                let part = if version == 2 {
                    c.read_text()
                } else {
                    String::new()
                };
                list.push((name, part));
            }
            self.axis_count = list.len();
            return Some(Record::AxisOrdering(list));
        }
        if version != 1 {
            return None;
        }
        let p3 = |c: &mut LineCursor<'_>| [c.read_f64(), c.read_f64(), c.read_f64()];
        let int = |c: &mut LineCursor<'_>| c.read_long();
        Some(match kw {
            b"AxisValues:" => {
                let n = c.read_long();
                if n == 0 {
                    return None;
                }
                if self.axis_count == 0 || n < 0 || n as usize != self.axis_count {
                    self.is_ok = false;
                    return None;
                }
                Record::AxisValues((0..n).map(|_| c.read_f64()).collect())
            }
            b"Command:" => Record::Command(int(c)),
            b"Error:" | b"Warning:" => {
                // The code is read as 64 bits and then truncated.
                let code = c.read_i64() as i32;
                Record::Issue {
                    code,
                    text: c.read_text(),
                }
            }
            b"Helical:" => {
                let mut a = [0.0; 15];
                for v in &mut a {
                    *v = c.read_f64();
                }
                let end = p3(c);
                let feed = c.read_f64();
                Record::Helical {
                    helix: Helix::from_reals(&a),
                    end,
                    feed,
                    flags: c.read_ulong(),
                }
            }
            b"Linear:" => {
                let target = p3(c);
                let feed = c.read_f64();
                Record::Linear {
                    target,
                    feed,
                    flags: c.read_ulong(),
                }
            }
            b"Linear5D:" => {
                let target = p3(c);
                let axis = p3(c);
                let feed = c.read_f64();
                Record::Linear5D {
                    target,
                    axis,
                    feed,
                    flags: c.read_ulong(),
                }
            }
            b"Rapid:" => {
                let target = p3(c);
                Record::Rapid {
                    target,
                    flags: c.read_ulong(),
                }
            }
            b"Rapid5D:" => {
                let target = p3(c);
                let axis = p3(c);
                Record::Rapid5D {
                    target,
                    axis,
                    flags: c.read_ulong(),
                }
            }
            b"MachineId:" => Record::MachineId(int(c)),
            b"NcProgramId:" => Record::NcProgramId(int(c)),
            b"OperationId:" => Record::OperationId(int(c)),
            b"WorkOffset:" => Record::WorkOffset(int(c)),
            b"PatternOpen:" => Record::PatternOpen(int(c)),
            b"PatternClose:" => Record::PatternClose(int(c)),
            b"PatternChildInstance:" => Record::PatternChildInstance(int(c)),
            b"Section:" => Record::Section(SectionType::from_token(&c.read_string())?),
            b"SectionEnd:" => Record::SectionEnd,
            b"SimGroup:" => Record::SimGroup(c.read_text()),
            b"SimGroupEnd:" => Record::SimGroupEnd(c.read_text()),
            b"NcOutput:" => Record::NcOutput(c.read_text()),
            b"SpindleSpeed:" => Record::SpindleSpeed(c.read_f64()),
            b"TaggedFrame:" => {
                let tag = c.read_text();
                let base = c.read_text();
                let o = p3(c);
                let x = p3(c);
                let z = p3(c);
                Record::TaggedFrame {
                    tag,
                    base,
                    frame: Frame::make(o, x, z).unwrap_or(Frame::IDENTITY),
                }
            }
            // NCContext: and NCTool: parse their version and emit nothing.
            _ => return None,
        })
    }

    /// Finishes reading.
    #[must_use]
    pub fn finish(self) -> ReadResult {
        ReadResult {
            records: self.records,
            is_ok: self.is_ok && self.signature_read,
        }
    }
}

/// Reads a complete stream from memory.
#[must_use]
pub fn read_stream<R: BufRead>(mut input: R) -> ReadResult {
    let mut r = StreamReader::new();
    let mut line = Vec::new();
    loop {
        line.clear();
        match input.read_until(b'\n', &mut line) {
            Ok(0) | Err(_) => break,
            Ok(_) => {
                if line.last() == Some(&b'\n') {
                    line.pop();
                } else if r.signature_read {
                    // A last line without its LF is not read (the signature line excepted).
                    break;
                }
                if !r.feed_line(&line) {
                    break;
                }
            }
        }
    }
    r.finish()
}

/// Reads a `.sim` file in tail mode: at end of file the reader asks `is_post_completed`; with
/// no callback, or when it reports completion, it makes one final read attempt and stops;
/// otherwise it waits one second and tries again, so a stream still being written by the post is
/// consumed as it grows.
///
/// # Errors
/// The file cannot be opened.
pub fn import_file(
    path: &Path,
    mut is_post_completed: Option<&mut dyn FnMut() -> bool>,
) -> io::Result<ReadResult> {
    let mut file = std::fs::File::open(path)?;
    let mut r = StreamReader::new();
    let mut pending: Vec<u8> = Vec::new();
    let mut buf = vec![0u8; 32 * 1024];
    let mut final_attempt = false;
    loop {
        let n = file.read(&mut buf).unwrap_or(0);
        if n > 0 {
            pending.extend_from_slice(&buf[..n]);
            while let Some(i) = pending.iter().position(|&b| b == b'\n') {
                let line: Vec<u8> = pending.drain(..=i).collect();
                if !r.feed_line(&line[..line.len() - 1]) {
                    return Ok(r.finish());
                }
            }
            continue;
        }
        if final_attempt {
            break;
        }
        let done = match is_post_completed.as_mut() {
            None => true,
            Some(cb) => cb(),
        };
        if done {
            final_attempt = true;
        } else {
            std::thread::sleep(std::time::Duration::from_secs(1));
        }
    }
    // A last line without its LF is not read, unless it is the signature line.
    if !pending.is_empty() && !r.signature_read {
        r.feed_line(&pending);
    }
    Ok(r.finish())
}

/// The `machine::MotionSettings` word written after each motion record.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MotionSettings(pub u32);

/// Mask of the bits 28-31 kept by `set_movement`.
pub const MOTION_HIGH_MASK: u32 = 0xF000_0000;

impl MotionSettings {
    /// `getMovementFlags(m)` = ((m & 0xF) << 16) | ((m >> 2) & 4).
    #[must_use]
    pub const fn movement_flags(m: u32) -> u32 {
        ((m & 0xF) << 16) | ((m >> 2) & 4)
    }

    /// `getMovement(flags)` = ((flags >> 16) & 0xF) | ((flags & 4) << 2).
    #[must_use]
    pub const fn movement_of(flags: u32) -> u32 {
        ((flags >> 16) & 0xF) | ((flags & 4) << 2)
    }

    /// The movement.
    #[must_use]
    pub const fn movement(self) -> u32 {
        Self::movement_of(self.0)
    }

    /// Keeps bits 28-31 (clearing the disjoint bit) and ORs in the movement flags.
    pub fn set_movement(&mut self, m: u32) {
        self.0 = (self.0 & MOTION_HIGH_MASK) | Self::movement_flags(m);
    }

    /// Clears bits 2 and 16-19 and keeps everything else.
    pub fn make_rapid(&mut self) {
        self.0 &= 0xFFF0_FFFB;
    }

    /// Replaces the word when none of bits 28-31 is set; false (unchanged) otherwise.
    pub fn set_flags_checked(&mut self, v: u32) -> bool {
        if self.0 & MOTION_HIGH_MASK != 0 {
            return false;
        }
        self.0 = v;
        true
    }

    /// Disjoint motion (bit 26).
    #[must_use]
    pub const fn is_disjoint(self) -> bool {
        self.0 & (1 << 26) != 0
    }

    /// Sets or clears bit 26.
    pub fn set_disjoint(&mut self, b: bool) {
        if b {
            self.0 |= 1 << 26;
        } else {
            self.0 &= !(1 << 26);
        }
    }

    /// Kinematic interpolation mode (bits 28-29).
    #[must_use]
    pub const fn interpolation_mode(self) -> u32 {
        (self.0 >> 28) & 3
    }

    /// Sets bits 28-29.
    pub fn set_interpolation_mode(&mut self, m: u32) {
        self.0 = (self.0 & !(3 << 28)) | ((m & 3) << 28);
    }

    /// Replaces the interpolation mode with `m` only when the stored mode is 2 ("use the
    /// machine's mode").
    pub fn merge_machine_interpolation(&mut self, m: u32) {
        if self.interpolation_mode() == 2 {
            self.set_interpolation_mode(m);
        }
    }

    /// Rotary traverse mode (bit 30): 0 shortest, 1 programmed direction.
    #[must_use]
    pub const fn rotary_traverse_mode(self) -> u32 {
        (self.0 >> 30) & 1
    }

    /// Sets bit 30.
    pub fn set_rotary_traverse_mode(&mut self, programmed: bool) {
        if programmed {
            self.0 |= 1 << 30;
        } else {
            self.0 &= !(1 << 30);
        }
    }
}

/// Movement group words for movements 0 to 21.
pub const MOVEMENT_GROUPS: [u32; 22] = [
    10, 2, 1, 2, 2, 2, 6, 6, 6, 6, 2, 2, 2, 1, 1, 10, 1, 2, 1, 1, 2, 10,
];

/// True for movements below 22.
#[must_use]
pub const fn is_movement(m: u32) -> bool {
    m < 22
}

/// The group word of a movement (0 for non-movements).
#[must_use]
pub fn movement_group(m: u32) -> u32 {
    MOVEMENT_GROUPS.get(m as usize).copied().unwrap_or(0)
}

/// True for cutting (process) movements: bit 0 of the group word.
#[must_use]
pub fn is_cutting_movement(m: u32) -> bool {
    movement_group(m) & 1 != 0
}

/// NC stream commands (`Command:` values) with names; 40-46 and above 47 have no name.
pub const NC_COMMANDS: &[(i32, &str)] = &[
    (0, "INVALID"),
    (1, "STOP"),
    (2, "OPTIONAL_STOP"),
    (3, "END"),
    (4, "SPINDLE_CLOCKWISE"),
    (5, "SPINDLE_COUNTERCLOCKWISE"),
    (6, "START_SPINDLE"),
    (7, "STOP_SPINDLE"),
    (8, "ORIENTATE_SPINDLE"),
    (9, "LOAD_TOOL"),
    (10, "COOLANT_ON"),
    (11, "COOLANT_OFF"),
    (12, "ACTIVATE_SPEED_FEED_SYNCHRONIZATION"),
    (13, "DEACTIVATE_SPEED_FEED_SYNCHRONIZATION"),
    (14, "LOCK_MULTI_AXIS"),
    (15, "UNLOCK_MULTI_AXIS"),
    (16, "EXACT_STOP"),
    (17, "START_CHIP_TRANSPORT"),
    (18, "STOP_CHIP_TRANSPORT"),
    (19, "OPEN_DOOR"),
    (20, "CLOSE_DOOR"),
    (21, "BREAK_CONTROL"),
    (22, "TOOL_MEASURE"),
    (23, "CALIBRATE"),
    (24, "VERIFY"),
    (25, "CLEAN"),
    (26, "ALARM"),
    (27, "ALERT"),
    (28, "CHANGE_PALLET"),
    (29, "POWER_ON"),
    (30, "POWER_OFF"),
    (31, "MAIN_CHUCK_OPEN"),
    (32, "MAIN_CHUCK_CLOSE"),
    (33, "SECONDARY_CHUCK_OPEN"),
    (34, "SECONDARY_CHUCK_CLOSE"),
    (35, "ACTIVATE_SECONDARY_SPINDLE_SYNCHRONIZATION"),
    (36, "DEACTIVATE_SECONDARY_SPINDLE_SYNCHRONIZATION"),
    (37, "SYNC_CHANNELS"),
    (38, "PROBE_ON"),
    (39, "PROBE_OFF"),
    (47, "LIVE_ALIGNMENT"),
];

/// Name of a command value.
#[must_use]
pub fn command_name(c: i32) -> Option<&'static str> {
    NC_COMMANDS.iter().find(|(v, _)| *v == c).map(|(_, n)| *n)
}

/// The opposite command (on/off pairs), 0 when there is none.
#[must_use]
pub fn opposite_command(c: i32) -> i32 {
    const PAIRS: [(i32, i32); 10] = [
        (10, 11),
        (12, 13),
        (14, 15),
        (17, 18),
        (19, 20),
        (29, 30),
        (31, 32),
        (33, 34),
        (35, 36),
        (38, 39),
    ];
    for (a, b) in PAIRS {
        if c == a {
            return b;
        }
        if c == b {
            return a;
        }
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Vec<Record> {
        vec![
            Record::ApiVersion(1, 2),
            Record::AxisOrdering(vec![("X".into(), "x".into()), ("A".into(), "a\"1".into())]),
            Record::AxisValues(vec![0.1, -2.0]),
            Record::Command(10),
            Record::Issue {
                code: 19,
                text: "careful".into(),
            },
            Record::Issue {
                code: 8,
                text: "solve failed é".into(),
            },
            Record::Helical {
                helix: Helix {
                    center: [0.0; 3],
                    u: [1.0, 0.0, 0.0],
                    v: [0.0, 1.0, 0.0],
                    displacement: [0.0, 0.0, -1.0],
                    start_radius: 2.0,
                    end_radius: 2.0,
                    sweep: std::f64::consts::PI,
                },
                end: [-2.0, 0.0, -1.0],
                feed: 1000.0,
                flags: MotionSettings::movement_flags(2),
            },
            Record::Linear {
                target: [1.0, 2.0, 3.0],
                feed: 500.0,
                flags: 0x0002_0000,
            },
            Record::Linear5D {
                target: [1.0, 2.0, 3.0],
                axis: [0.0, 0.0, 1.0],
                feed: 1.0 / 3.0,
                flags: 0,
            },
            Record::Rapid {
                target: [0.0, 0.0, 10.0],
                flags: 0,
            },
            Record::Rapid5D {
                target: [0.0, 0.0, 10.0],
                axis: [0.0, 1.0, 0.0],
                flags: 1 << 30,
            },
            Record::MachineId(3),
            Record::NcProgramId(4),
            Record::OperationId(5),
            Record::WorkOffset(54),
            Record::PatternOpen(1),
            Record::PatternChildInstance(2),
            Record::PatternClose(1),
            Record::Section(SectionType::BeforeOperation),
            Record::SectionEnd,
            Record::SimGroup("g".into()),
            Record::SimGroupEnd("g".into()),
            Record::NcOutput("G1 X1\tY2".into()),
            Record::SpindleSpeed(12000.0),
            Record::TaggedFrame {
                tag: "ToolReference".into(),
                base: "ToolCS".into(),
                frame: Frame::IDENTITY,
            },
        ]
    }

    #[test]
    fn write_then_read_round_trips() {
        let mut s = TextFileSimulationStream::new(Vec::new());
        for r in sample() {
            s.write(&r);
        }
        let bytes = s.finish();
        assert!(bytes.starts_with(b"TextFileSimulationStream: 1 0\nApiVersion: 1 2\n"));
        assert!(!bytes.contains(&b'\r'));
        let text = String::from_utf8_lossy(&bytes);
        assert!(text.contains("Warning: 1 19 \"careful\"\n"));
        assert!(text.contains("Error: 1 8 \"solve failed \\303\\251\"\n"));
        assert!(text.contains("Linear5D: 1 1 2 3 0 0 1 0.33333333333333331 0\n"));
        let back = read_stream(&bytes[..]);
        assert!(back.is_ok);
        assert_eq!(back.records, sample());
    }

    #[test]
    fn writer_adds_the_api_version_and_stops_after_an_error() {
        let mut s = TextFileSimulationStream::new(Vec::new());
        s.write(&Record::Command(9));
        s.write(&Record::TaggedFrame {
            tag: "Work\0CS".into(),
            base: "ModelCS".into(),
            frame: Frame::IDENTITY,
        });
        let text = String::from_utf8(s.finish()).unwrap();
        assert!(text.starts_with("TextFileSimulationStream: 1 0\nApiVersion: 1 0\nCommand: 1 9\n"));
        assert!(text.contains("TaggedFrame: 1 \"Work\" \"ModelCS\""));

        struct Failing(usize);
        impl Write for Failing {
            fn write(&mut self, b: &[u8]) -> io::Result<usize> {
                self.0 += 1;
                if self.0 == 3 {
                    Err(io::Error::other("full"))
                } else {
                    Ok(b.len())
                }
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        let mut s = TextFileSimulationStream::new(Failing(0));
        s.write(&Record::Command(1));
        let calls = s.out.0;
        s.write(&Record::Command(2));
        assert!(!s.is_ok());
        assert_eq!(s.out.0, calls);
    }

    #[test]
    fn context_and_tool_records_are_bare_lines() {
        assert_eq!(Record::NcContext.to_line(), "NCContext: 1");
        assert_eq!(Record::NcTool.to_line(), "NCTool: 1");
        // Reading them back gives no record.
        let r = read_stream(&b"TextFileSimulationStream: 1 0\nNCContext: 1\nNCTool: 1\n"[..]);
        assert!(r.is_ok);
        assert!(r.records.is_empty());
    }

    #[test]
    fn last_line_without_lf_is_skipped() {
        let r = read_stream(&b"TextFileSimulationStream: 1 0\nCommand: 1 4\nCommand: 1 5"[..]);
        assert_eq!(r.records, vec![Record::Command(4)]);
        // The signature line alone is still read.
        assert!(read_stream(&b"TextFileSimulationStream: 1 0"[..]).is_ok);
        assert!(!read_stream(&b"Bad: 1 0"[..]).is_ok);
        // Flags saturate at the unsigned 32-bit maximum.
        let r = read_stream(&b"TextFileSimulationStream: 1 0\nRapid: 1 0 0 0 99999999999\n"[..]);
        assert_eq!(
            r.records,
            vec![Record::Rapid {
                target: [0.0; 3],
                flags: u32::MAX
            }]
        );
    }

    #[test]
    fn signature_rules() {
        assert!(read_stream(&b"TextFileSimulationStream: 1\n"[..]).is_ok);
        assert!(read_stream(&b"TextFileSimulationStream: 1 -3\n"[..]).is_ok);
        assert!(!read_stream(&b"TextFileSimulationStream: 2 0\n"[..]).is_ok);
        assert!(!read_stream(&b"TextFileSimulationStream: 1 1\n"[..]).is_ok);
        let r = read_stream(&b"Bogus: 1 0\nCommand: 1 3\n"[..]);
        assert!(!r.is_ok);
        assert!(r.records.is_empty());
    }

    #[test]
    fn reader_versions_and_axis_values() {
        let text = b"TextFileSimulationStream: 1 0\n\
Command: 2 5\n\
Unknown: 1 2\n\
NCContext: 1\n\
NCTool: 1\n\
Parameter: 1 \"x\" 2\n\
Section: 1 Weird\n\
Section: 1\n\
AxisValues: 1 0\n\
AxisOrdering: 1 2 X Y\n\
AxisValues: 1 2 1.5\n\
AxisValues: 1 3 1 2 3\n\
Command: 1 4\n";
        let r = read_stream(&text[..]);
        assert!(!r.is_ok);
        assert_eq!(
            r.records,
            vec![
                Record::Section(SectionType::Operation),
                Record::AxisOrdering(vec![
                    ("X".into(), String::new()),
                    ("Y".into(), String::new())
                ]),
                Record::AxisValues(vec![1.5, 0.0]),
            ]
        );
    }

    #[test]
    fn invalid_frame_reads_as_identity() {
        let text =
            b"TextFileSimulationStream: 1 0\nTaggedFrame: 1 \"WorkCS\" \"\" 1 2 3 1 0 0 1 1 0\n";
        let r = read_stream(&text[..]);
        assert_eq!(
            r.records,
            vec![Record::TaggedFrame {
                tag: "WorkCS".into(),
                base: String::new(),
                frame: Frame::IDENTITY
            }]
        );
        assert!(Frame::make([0.0; 3], [2.0, 0.0, 0.0], [0.0, 0.0, 3.0]).is_some());
        assert!(Frame::make([0.0; 3], [0.0; 3], [0.0, 0.0, 1.0]).is_none());
    }

    #[test]
    fn motion_settings() {
        for m in 0..32 {
            assert_eq!(
                MotionSettings::movement_of(MotionSettings::movement_flags(m)),
                m
            );
        }
        let mut s = MotionSettings(0);
        s.set_interpolation_mode(2);
        s.set_disjoint(true);
        s.set_movement(17);
        assert_eq!(s.movement(), 17);
        assert!(!s.is_disjoint());
        assert_eq!(s.interpolation_mode(), 2);
        assert!(!s.set_flags_checked(5));
        s.merge_machine_interpolation(1);
        assert_eq!(s.interpolation_mode(), 1);
        s.make_rapid();
        assert_eq!(s.movement(), 0);
        let mut t = MotionSettings(0);
        assert!(t.set_flags_checked(0x1234));
        assert_eq!(t.0, 0x1234);
        assert!(is_cutting_movement(2));
        assert!(!is_cutting_movement(0));
        assert!(!is_movement(22));
    }

    #[test]
    fn commands() {
        assert_eq!(opposite_command(10), 11);
        assert_eq!(opposite_command(39), 38);
        assert_eq!(opposite_command(1), 0);
        assert_eq!(command_name(47), Some("LIVE_ALIGNMENT"));
        assert_eq!(command_name(42), None);
        assert_eq!(severity_of_issue(19), 2);
        assert_eq!(severity_of_issue(23), 3);
    }

    #[test]
    fn tail_mode_reads_lines_appended_before_completion() {
        let dir = std::env::temp_dir().join(format!("cw-cam-sim-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("tail.sim");
        write_file(&path, &[Record::Command(1)]).unwrap();
        let p2 = path.clone();
        let mut calls = 0;
        let mut cb = move || {
            calls += 1;
            if calls == 1 {
                let mut f = std::fs::OpenOptions::new().append(true).open(&p2).unwrap();
                f.write_all(b"Command: 1 3\nCommand: 1 4").unwrap();
            }
            true
        };
        let r = import_file(&path, Some(&mut cb)).unwrap();
        // The writer added the API version; the unterminated last line is not read.
        assert_eq!(
            r.records,
            vec![
                Record::ApiVersion(1, 0),
                Record::Command(1),
                Record::Command(3)
            ]
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
