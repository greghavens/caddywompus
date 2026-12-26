//! §12 The design compute server surface: its option groups, the `Compute.*` switches
//! and the `Fusion.*` compute text commands.
//!
//! The dependency-graph engine itself is cw-design's recompute module; this module owns
//! what §12 adds on top of it: the three option groups (persisted per machine), the
//! parallel-compute gate, the two `Compute.*` switches and the `Fusion.*` text commands
//! that read and drive the options and the active design. [`ComputeServer`] holds the
//! state and runs the commands ([`ComputeServer::run`]); the messages are our own words.

use std::fmt::Write as _;
use std::path::Path;
use std::time::Instant;

use cw_design::{Design, DesignType, EditedNode, HealthState};

// ---------------------------------------------------------------- option groups

/// The compute-preview option group (§12.2): three preview switches, default true, and
/// a minimum compute time, default 0.2 s.
#[derive(Clone, Debug, PartialEq)]
pub struct PreviewOptions {
    /// `computeInPreview`, default true.
    pub compute_in_preview: bool,
    /// `computeInMouseDrag`, default true.
    pub compute_in_mouse_drag: bool,
    /// `computeInThread`, default true.
    pub compute_in_thread: bool,
    /// `minimumComputeTime` in seconds, default 0.2.
    pub minimum_compute_time: f64,
}

impl Default for PreviewOptions {
    fn default() -> Self {
        Self {
            compute_in_preview: true,
            compute_in_mouse_drag: true,
            compute_in_thread: true,
            minimum_compute_time: 0.2,
        }
    }
}

impl PreviewOptions {
    /// Sets the minimum compute time; the setter writes only when the value changes
    /// (§12.2). Returns whether it wrote. NaN never equals itself, so storing NaN
    /// always writes.
    pub fn set_minimum_compute_time(&mut self, value: f64) -> bool {
        if self.minimum_compute_time == value {
            false
        } else {
            self.minimum_compute_time = value;
            true
        }
    }
}

/// The parallel-computing option group (§12.2): `multiThread`, default false, and
/// `minimumSpeedUp`, default 1.1.
#[derive(Clone, Debug, PartialEq)]
pub struct ParallelComputingOptions {
    /// `multiThread`, default false.
    pub multi_thread: bool,
    /// `minimumSpeedUp` ratio, default 1.1.
    pub minimum_speed_up: f64,
}

impl Default for ParallelComputingOptions {
    fn default() -> Self {
        Self {
            multi_thread: false,
            minimum_speed_up: 1.1,
        }
    }
}

impl ParallelComputingOptions {
    /// Sets the minimum speed-up ratio; writes only when the value changes (§12.2).
    pub fn set_minimum_speed_up(&mut self, value: f64) -> bool {
        if self.minimum_speed_up == value {
            false
        } else {
            self.minimum_speed_up = value;
            true
        }
    }
}

/// The external-reference option group (§12.2): `xRefPlace`, default true.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct XRefOptions {
    /// `xRefPlace`, default true.
    pub x_ref_place: bool,
}

impl Default for XRefOptions {
    fn default() -> Self {
        Self { x_ref_place: true }
    }
}

/// The range test of `minimumComputeTime` (§12.2): rejected when `<= 0.0`. The test is
/// an ordered comparison, so NaN and positive infinity pass and negative infinity fails.
#[must_use]
pub fn minimum_compute_time_rejected(value: f64) -> bool {
    value <= 0.0
}

/// The range test of `minimumSpeedUp` (§12.2): rejected when `< 1.0`, so exactly 1.0 is
/// accepted; NaN passes.
#[must_use]
pub fn minimum_speed_up_rejected(value: f64) -> bool {
    value < 1.0
}

/// The parallel-compute gate (§12.2): parallel cluster compute runs only when both the
/// application-wide multi-thread option and this server's `multiThread` are on, and then
/// only when `minimumSpeedUp <= serial / parallel` (inclusive), the ratio being 1.0 when
/// the parallel time is exactly 0.
#[must_use]
pub fn parallel_gate(
    application_multi_thread: bool,
    parallel_computing_multi_thread: bool,
    minimum_speed_up: f64,
    serial_time: f64,
    parallel_time: f64,
) -> bool {
    application_multi_thread
        && parallel_computing_multi_thread
        && minimum_speed_up <= compute_time_ratio(serial_time, parallel_time)
}

/// The serial/parallel ratio (§12.2, §12.3): 1.0 when the parallel time is exactly 0.
#[must_use]
pub fn compute_time_ratio(serial: f64, parallel: f64) -> f64 {
    if parallel == 0.0 {
        1.0
    } else {
        serial / parallel
    }
}

// ---------------------------------------------------------------- persistence

/// The option ids the three groups persist (§12.2), in file order.
pub const OPTION_IDS: [&str; 7] = [
    "ComputeInPreviewOptionId",
    "ComputeInMouseDragOptionId",
    "ComputeInThreadOptionId",
    "MinimumComputeTimeOptionId",
    "ParallelComputingOptionId",
    "MinimumSpeedUpRatioOptionId",
    "XRefPlaceOptionId",
];

/// The file the per-machine compute options are kept in, inside the options directory.
pub const OPTIONS_FILE_NAME: &str = "compute-options.xml";

/// The XML `Value` attribute of a bool option: `1` or `0` (§12.2).
#[must_use]
pub fn bool_option_attr(value: bool) -> &'static str {
    if value { "1" } else { "0" }
}

// ---------------------------------------------------------------- text commands

/// The `Compute.*` switch that enables compute-minimum while editing (§12.2).
pub const CMD_ENABLE_COMPUTE_MIN_FOR_EDITING: &str = "Compute.enableComputeMinForEditing";
/// The `Compute.*` switch that lists every computed feature after a compute (§12.2).
pub const CMD_ENABLE_SHOW_COMPUTED_FEATURE: &str = "Compute.enableShowComputedFeature";
/// Pattern A switch (§12.3).
pub const CMD_COMPUTE_IN_PREVIEW: &str = "Fusion.ComputeInPreview";
/// Pattern A switch (§12.3).
pub const CMD_COMPUTE_IN_MOUSE_DRAG: &str = "Fusion.ComputeInMouseDrag";
/// Pattern A switch (§12.3).
pub const CMD_COMPUTE_IN_THREAD: &str = "Fusion.ComputeInThread";
/// Pattern A switch (§12.3).
pub const CMD_PARALLEL_COMPUTING: &str = "Fusion.ParallelComputing";
/// Pattern A switch (§12.3).
pub const CMD_XREF_PLACE: &str = "Fusion.XRefPlace";
/// Prints the parallel-computing state in one word (§12.3).
pub const CMD_PARALLEL_COMPUTING_STATE: &str = "Fusion.ParallelComputingState";
/// Pattern B numeric command (§12.3).
pub const CMD_MINIMUM_COMPUTE_TIME: &str = "Fusion.MinimumComputeTime";
/// Pattern B numeric command (§12.3).
pub const CMD_MINIMUM_SPEED_UP_RATIO: &str = "Fusion.MinimumSpeedUpRatio";
/// Pattern C document command (§12.3).
pub const CMD_COMPUTE_ALL: &str = "Fusion.ComputeAll";
/// Pattern C document command (§12.3).
pub const CMD_COMPUTE_MINIMUM: &str = "Fusion.ComputeMinimum";
/// Pattern C document command (§12.3).
pub const CMD_COMPUTE_TIME: &str = "Fusion.ComputeTime";
/// Pattern C document command (§12.3).
pub const CMD_CHECK_NO_EDITED_NODES: &str = "Fusion.CheckNoEditedNodes";
/// Pattern C document command (§12.3).
pub const CMD_DUMP_FEATURES_BY_COMPUTE_TIME: &str = "Fusion.DumpFeaturesByComputeTime";
/// Pattern C document command (§12.3).
pub const CMD_ENABLE_COMPUTE_EARLIEST: &str = "Fusion.EnableComputeEarliestForProjectFace";

/// Every command the compute server answers.
pub const COMMANDS: [&str; 16] = [
    CMD_ENABLE_COMPUTE_MIN_FOR_EDITING,
    CMD_ENABLE_SHOW_COMPUTED_FEATURE,
    CMD_COMPUTE_IN_PREVIEW,
    CMD_COMPUTE_IN_MOUSE_DRAG,
    CMD_COMPUTE_IN_THREAD,
    CMD_PARALLEL_COMPUTING,
    CMD_XREF_PLACE,
    CMD_PARALLEL_COMPUTING_STATE,
    CMD_MINIMUM_COMPUTE_TIME,
    CMD_MINIMUM_SPEED_UP_RATIO,
    CMD_COMPUTE_ALL,
    CMD_COMPUTE_MINIMUM,
    CMD_COMPUTE_TIME,
    CMD_CHECK_NO_EDITED_NODES,
    CMD_DUMP_FEATURES_BY_COMPUTE_TIME,
    CMD_ENABLE_COMPUTE_EARLIEST,
];

/// The result of one text command: its status and the lines it printed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CommandOutput {
    /// Whether the command reported success.
    pub ok: bool,
    /// The printed lines.
    pub lines: Vec<String>,
}

impl CommandOutput {
    fn ok(line: impl Into<String>) -> Self {
        Self {
            ok: true,
            lines: vec![line.into()],
        }
    }

    fn failed(line: impl Into<String>) -> Self {
        Self {
            ok: false,
            lines: vec![line.into()],
        }
    }
}

/// The switch grammar of pattern A and the `Compute.*` switches (§12.2, §12.3): `/on`
/// sets true, otherwise `/off` sets false, with neither the value is kept; with both
/// `/on` wins.
#[must_use]
pub fn apply_switch(current: bool, parameters: &[String]) -> bool {
    if parameters.iter().any(|p| p == "/on") {
        true
    } else if parameters.iter().any(|p| p == "/off") {
        false
    } else {
        current
    }
}

/// The whole-string number parser of the numeric commands (§12.3). The entire string
/// must be a number, with no white space anywhere; a leading `+` or `-` is accepted; a
/// string ending in `+`, `-`, `e` or `E` is refused even when it is otherwise valid (a hex
/// digit `e` included). `inf` and `infinity` in any case, and `nan` in any case optionally
/// followed by a parenthesised part, are recognised; hexadecimal numbers (`0x1A`,
/// `0x1p3`) are accepted. A value out of the double range (overflow, or a nonzero value
/// that underflows) is a failure, not an infinity or zero.
#[must_use]
pub fn parse_whole_string_number(text: &str) -> Option<f64> {
    if text
        .chars()
        .last()
        .is_none_or(|last| matches!(last, '+' | '-' | 'e' | 'E'))
    {
        return None;
    }
    let (negative, body) = match text.as_bytes()[0] {
        b'+' => (false, &text[1..]),
        b'-' => (true, &text[1..]),
        _ => (false, text),
    };
    let sign = if negative { -1.0 } else { 1.0 };
    let lower = body.to_ascii_lowercase();
    if lower == "inf" || lower == "infinity" {
        return Some(sign * f64::INFINITY);
    }
    if let Some(rest) = lower.strip_prefix("nan") {
        let valid_suffix = rest.is_empty()
            || (rest.starts_with('(')
                && rest.ends_with(')')
                && rest[1..rest.len() - 1]
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || c == '_'));
        return valid_suffix.then_some(f64::NAN);
    }
    let magnitude = if let Some(hex) = lower.strip_prefix("0x") {
        parse_hex_float(hex)?
    } else {
        parse_decimal(body)?
    };
    Some(sign * magnitude)
}

/// A decimal number without sign: digits with an optional fraction and exponent.
fn parse_decimal(body: &str) -> Option<f64> {
    let bytes = body.as_bytes();
    let mut i = 0;
    let mut mantissa_digits = 0;
    let mut nonzero = false;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        nonzero |= bytes[i] != b'0';
        mantissa_digits += 1;
        i += 1;
    }
    if i < bytes.len() && bytes[i] == b'.' {
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            nonzero |= bytes[i] != b'0';
            mantissa_digits += 1;
            i += 1;
        }
    }
    if mantissa_digits == 0 {
        return None;
    }
    if i < bytes.len() && (bytes[i] == b'e' || bytes[i] == b'E') {
        i += 1;
        if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
            i += 1;
        }
        let start = i;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            i += 1;
        }
        if i == start {
            return None;
        }
    }
    if i != bytes.len() {
        return None;
    }
    let value: f64 = body.parse().ok()?;
    in_range(value, nonzero)
}

/// A hexadecimal number after `0x`: hex digits with an optional fraction and an optional
/// binary exponent `p`.
fn parse_hex_float(hex: &str) -> Option<f64> {
    let (mantissa, exponent) = match hex.split_once('p') {
        Some((m, e)) => (m, Some(e)),
        None => (hex, None),
    };
    let (int_part, frac_part) = mantissa.split_once('.').unwrap_or((mantissa, ""));
    if int_part.is_empty() && frac_part.is_empty() {
        return None;
    }
    let mut value = 0.0_f64;
    let mut nonzero = false;
    for c in int_part.chars() {
        let digit = c.to_digit(16)?;
        nonzero |= digit != 0;
        value = value * 16.0 + f64::from(digit);
    }
    let mut scale = 1.0 / 16.0;
    for c in frac_part.chars() {
        let digit = c.to_digit(16)?;
        nonzero |= digit != 0;
        value += f64::from(digit) * scale;
        scale /= 16.0;
    }
    if let Some(exponent) = exponent {
        let (negative, digits) = match exponent.as_bytes().first() {
            Some(b'+') => (false, &exponent[1..]),
            Some(b'-') => (true, &exponent[1..]),
            _ => (false, exponent),
        };
        if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        let power: i32 = digits.parse().unwrap_or(i32::MAX);
        value *= 2.0_f64.powi(if negative { -power } else { power });
    }
    in_range(value, nonzero)
}

/// The range check of a parsed magnitude: overflow to infinity, or a nonzero input that
/// lands on zero or a subnormal value, is a failure.
fn in_range(value: f64, nonzero: bool) -> Option<f64> {
    if value.is_infinite() || (nonzero && value < f64::MIN_POSITIVE) {
        None
    } else {
        Some(value)
    }
}

/// The compute server state: the three option groups, the two `Compute.*` switches and
/// the project-face flag, plus the application-wide multi-thread option the gate reads.
#[derive(Clone, Debug, PartialEq)]
pub struct ComputeServer {
    /// The compute-preview group.
    pub preview: PreviewOptions,
    /// The parallel-computing group.
    pub parallel: ParallelComputingOptions,
    /// The external-reference group.
    pub xref: XRefOptions,
    /// `Compute.enableComputeMinForEditing`, default off, not persisted.
    pub compute_min_for_editing: bool,
    /// `Compute.enableShowComputedFeature`, default off, not persisted.
    pub show_computed_feature: bool,
    /// The application-wide multi-thread option the parallel gate also requires.
    pub application_multi_thread: bool,
}

impl Default for ComputeServer {
    fn default() -> Self {
        Self {
            preview: PreviewOptions::default(),
            parallel: ParallelComputingOptions::default(),
            xref: XRefOptions::default(),
            compute_min_for_editing: false,
            show_computed_feature: false,
            application_multi_thread: true,
        }
    }
}

impl ComputeServer {
    /// A server with the default options.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Whether `name` is one of the compute server's commands.
    #[must_use]
    pub fn handles(name: &str) -> bool {
        COMMANDS.contains(&name)
    }

    /// Runs one command with its parameters against the active design, if any.
    pub fn run(
        &mut self,
        name: &str,
        parameters: &[String],
        design: Option<&mut Design>,
    ) -> CommandOutput {
        match name {
            CMD_ENABLE_COMPUTE_MIN_FOR_EDITING => {
                self.compute_min_for_editing =
                    apply_switch(self.compute_min_for_editing, parameters);
                CommandOutput::ok(state_line(
                    "Compute minimum while editing",
                    self.compute_min_for_editing,
                ))
            }
            CMD_ENABLE_SHOW_COMPUTED_FEATURE => {
                self.show_computed_feature = apply_switch(self.show_computed_feature, parameters);
                CommandOutput::ok(state_line(
                    "Listing computed features",
                    self.show_computed_feature,
                ))
            }
            CMD_COMPUTE_IN_PREVIEW => {
                let o = &mut self.preview.compute_in_preview;
                *o = apply_switch(*o, parameters);
                CommandOutput::ok(state_line("Compute in preview", *o))
            }
            CMD_COMPUTE_IN_MOUSE_DRAG => {
                let o = &mut self.preview.compute_in_mouse_drag;
                *o = apply_switch(*o, parameters);
                CommandOutput::ok(state_line("Compute in mouse drag", *o))
            }
            CMD_COMPUTE_IN_THREAD => {
                let o = &mut self.preview.compute_in_thread;
                *o = apply_switch(*o, parameters);
                CommandOutput::ok(state_line("Compute in thread", *o))
            }
            CMD_PARALLEL_COMPUTING => {
                let o = &mut self.parallel.multi_thread;
                *o = apply_switch(*o, parameters);
                CommandOutput::ok(state_line("Parallel computing", *o))
            }
            CMD_XREF_PLACE => {
                let o = &mut self.xref.x_ref_place;
                *o = apply_switch(*o, parameters);
                CommandOutput::ok(state_line("External reference placement", *o))
            }
            CMD_PARALLEL_COMPUTING_STATE => CommandOutput::ok(if self.parallel.multi_thread {
                "on"
            } else {
                "off"
            }),
            CMD_MINIMUM_COMPUTE_TIME => self.numeric(true, parameters),
            CMD_MINIMUM_SPEED_UP_RATIO => self.numeric(false, parameters),
            _ => self.document_command(name, parameters, design),
        }
    }

    /// Pattern B (§12.3): no parameter prints the current value; otherwise parameter 0
    /// alone is parsed, range-tested and stored.
    fn numeric(&mut self, time: bool, parameters: &[String]) -> CommandOutput {
        let (label, current) = if time {
            ("Minimum compute time", self.preview.minimum_compute_time)
        } else {
            ("Minimum speed-up ratio", self.parallel.minimum_speed_up)
        };
        let Some(first) = parameters.first() else {
            return CommandOutput::ok(format!("{label} is {current}."));
        };
        let Some(value) = parse_whole_string_number(first) else {
            return CommandOutput::failed(format!("'{first}' is not a number."));
        };
        let rejected = if time {
            minimum_compute_time_rejected(value)
        } else {
            minimum_speed_up_rejected(value)
        };
        if rejected {
            return CommandOutput::failed(if time {
                format!("{label} must be greater than 0.")
            } else {
                format!("{label} must be at least 1.")
            });
        }
        if time {
            self.preview.set_minimum_compute_time(value);
        } else {
            self.parallel.set_minimum_speed_up(value);
        }
        CommandOutput::ok(format!("{label} set to {value}."))
    }

    /// Pattern C (§12.3): the document commands. Each first needs an active design and a
    /// parametric one, checked in that order.
    fn document_command(
        &mut self,
        name: &str,
        parameters: &[String],
        design: Option<&mut Design>,
    ) -> CommandOutput {
        if !Self::handles(name) {
            return CommandOutput::failed(format!("Unknown command {name}."));
        }
        let Some(design) = design else {
            return CommandOutput::failed("There is no active design.");
        };
        if design.design_type() != DesignType::Parametric {
            return CommandOutput::failed("The active design has no parametric history.");
        }
        match name {
            CMD_COMPUTE_ALL => match design.compute_all() {
                Ok(true) => self.after_compute(design, CommandOutput::ok("Compute all finished.")),
                _ => CommandOutput::failed(
                    "Compute all was aborted: the design's dependencies form a cycle.",
                ),
            },
            CMD_COMPUTE_MINIMUM => match design.compute_minimum() {
                Ok(()) => {
                    self.after_compute(design, CommandOutput::ok("Compute minimum finished."))
                }
                Err(error) => CommandOutput::failed(error.message()),
            },
            CMD_COMPUTE_TIME => self.compute_time(design, parameters),
            CMD_CHECK_NO_EDITED_NODES => check_no_edited_nodes(design),
            CMD_DUMP_FEATURES_BY_COMPUTE_TIME => dump_features_by_compute_time(design, parameters),
            CMD_ENABLE_COMPUTE_EARLIEST => {
                let on = apply_switch(design.compute_earliest_for_project_face(), parameters);
                design.set_compute_earliest_for_project_face(on);
                CommandOutput::ok(state_line("Compute earliest for project face", on))
            }
            _ => CommandOutput::failed(format!("Unknown command {name}.")),
        }
    }

    /// Appends the computed-feature listing when `Compute.enableShowComputedFeature` is
    /// on (§12.2): every entry the compute computed, with its id, name and owning
    /// component, between a start and an end line.
    fn after_compute(&self, design: &Design, mut output: CommandOutput) -> CommandOutput {
        if self.show_computed_feature {
            let component = root_component_name(design);
            output.lines.push("Computed features:".to_owned());
            for key in design.last_computed_entries() {
                let name = design.entry_name(key).unwrap_or_default();
                output
                    .lines
                    .push(format!("  {} {name} ({component})", key.index()));
            }
            output.lines.push("End of computed features.".to_owned());
        }
        output
    }

    /// `Fusion.ComputeTime` (§12.3). Without `/f` nothing is computed: the serial and
    /// parallel times are the design's prediction from the last compute times. With `/f`
    /// a compute-all is timed with the parallel option off and another with it on, then
    /// the option is restored. Both modes print the CPU count, the serial and parallel
    /// times and their ratio (1 when the parallel time is 0).
    fn compute_time(&mut self, design: &mut Design, parameters: &[String]) -> CommandOutput {
        let cpus = std::thread::available_parallelism().map_or(1, std::num::NonZero::get);
        let (serial, parallel) = if parameters.iter().any(|p| p == "/f") {
            let saved = self.parallel.multi_thread;
            self.parallel.multi_thread = false;
            let start = Instant::now();
            let serial_ok = design.compute_all().unwrap_or(false);
            let serial = start.elapsed().as_secs_f64();
            self.parallel.multi_thread = true;
            let start = Instant::now();
            let parallel_ok = design.compute_all().unwrap_or(false);
            let parallel = start.elapsed().as_secs_f64();
            self.parallel.multi_thread = saved;
            if !(serial_ok && parallel_ok) {
                return CommandOutput::failed(
                    "Compute all was aborted: the design's dependencies form a cycle.",
                );
            }
            (serial, parallel)
        } else {
            match design.compute_time_in_theory(cpus) {
                Some(times) => times,
                None => {
                    return CommandOutput::failed("The active design has no parametric history.");
                }
            }
        };
        let mut line = String::new();
        let _ = write!(
            line,
            "CPUs {cpus}, serial {serial:.6} s, parallel {parallel:.6} s, ratio {:.3}",
            compute_time_ratio(serial, parallel)
        );
        CommandOutput::ok(line)
    }

    /// Writes the three option groups to `<directory>/compute-options.xml` (§12.2): one
    /// element per option id with its `Value` attribute (`1`/`0` for switches).
    ///
    /// # Errors
    /// The file write failed.
    pub fn save_options(&self, directory: &Path) -> std::io::Result<()> {
        let values = [
            bool_option_attr(self.preview.compute_in_preview).to_owned(),
            bool_option_attr(self.preview.compute_in_mouse_drag).to_owned(),
            bool_option_attr(self.preview.compute_in_thread).to_owned(),
            self.preview.minimum_compute_time.to_string(),
            bool_option_attr(self.parallel.multi_thread).to_owned(),
            self.parallel.minimum_speed_up.to_string(),
            bool_option_attr(self.xref.x_ref_place).to_owned(),
        ];
        let mut xml = String::from("<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<Options>\n");
        for (id, value) in OPTION_IDS.iter().zip(values) {
            let _ = writeln!(xml, "  <{id} Value=\"{value}\"/>");
        }
        xml.push_str("</Options>\n");
        std::fs::write(directory.join(OPTIONS_FILE_NAME), xml)
    }

    /// Reads the options written by [`Self::save_options`]; a missing file or option
    /// keeps the default, an unreadable value keeps the default too.
    #[must_use]
    pub fn load_options(directory: &Path) -> Self {
        let mut server = Self::default();
        let Ok(text) = std::fs::read_to_string(directory.join(OPTIONS_FILE_NAME)) else {
            return server;
        };
        let value_of = |id: &str| -> Option<String> {
            let start = text.find(&format!("<{id} Value=\""))? + id.len() + 9;
            let end = start + text[start..].find('"')?;
            Some(text[start..end].to_owned())
        };
        let flag = |id: &str, default: bool| match value_of(id).as_deref() {
            Some("1") => true,
            Some("0") => false,
            _ => default,
        };
        let number = |id: &str, default: f64| {
            value_of(id)
                .and_then(|v| v.parse::<f64>().ok())
                .unwrap_or(default)
        };
        server.preview.compute_in_preview = flag(OPTION_IDS[0], true);
        server.preview.compute_in_mouse_drag = flag(OPTION_IDS[1], true);
        server.preview.compute_in_thread = flag(OPTION_IDS[2], true);
        server.preview.minimum_compute_time = number(OPTION_IDS[3], 0.2);
        server.parallel.multi_thread = flag(OPTION_IDS[4], false);
        server.parallel.minimum_speed_up = number(OPTION_IDS[5], 1.1);
        server.xref.x_ref_place = flag(OPTION_IDS[6], true);
        server
    }
}

/// The name of the design's root component.
fn root_component_name(design: &Design) -> String {
    design
        .component_name(design.root_component_key())
        .unwrap_or_default()
}

/// `Fusion.CheckNoEditedNodes` (§12.3): fails when the dependency sort is not current
/// (the listing could not be trusted); otherwise lists every node still flagged for
/// recompute, one line per node with its id and name, and fails, or reports that none
/// is flagged and succeeds.
fn check_no_edited_nodes(design: &Design) -> CommandOutput {
    if !design.sort_is_current() {
        return CommandOutput::failed(
            "The dependency sort is not current, so the edited flags cannot be trusted.",
        );
    }
    let nodes = design.edited_nodes();
    if nodes.is_empty() {
        return CommandOutput::ok("No node is flagged for recompute.");
    }
    let mut output = CommandOutput::failed("Nodes still flagged for recompute:");
    for node in nodes {
        let (id, name) = match node {
            EditedNode::Entry(key) => (key.index(), design.entry_name(key).unwrap_or_default()),
            EditedNode::Parameter(key) => {
                (key.index(), design.parameter_name(key).unwrap_or_default())
            }
        };
        output.lines.push(format!("  {id} {name}"));
    }
    output
}

/// A number the way a default C++ stream writes it: six significant digits, no
/// trailing zeros, scientific notation below 1e-4 or from 1e6.
fn general_number(value: f64) -> String {
    if value == 0.0 || !value.is_finite() {
        return format!("{value}");
    }
    let trim = |text: &str| {
        if text.contains('.') {
            text.trim_end_matches('0').trim_end_matches('.').to_owned()
        } else {
            text.to_owned()
        }
    };
    // The exponent after rounding to six significant digits decides the style: below
    // -4 or from 6 up the value prints in scientific form, otherwise in fixed form.
    let scientific = format!("{value:.5e}");
    let (mantissa, exponent) = scientific.split_once('e').unwrap_or((&scientific, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    if !(-4..6).contains(&exponent) {
        let sign = if exponent < 0 { '-' } else { '+' };
        let mut text = trim(mantissa);
        let _ = write!(text, "e{sign}{:02}", exponent.abs());
        return text;
    }
    let decimals = usize::try_from(5 - exponent).unwrap_or(0);
    trim(&format!("{value:.decimals$}"))
}

/// `Fusion.DumpFeaturesByComputeTime` (§12.3): the root component's features with the
/// time of their last compute, ascending by time (ties keep creation order). Each line
/// holds the component name, the feature name, the time and the status (`error`,
/// `warning`, otherwise `OK`), separated by tabs, or by commas with `/csv` or `/CSV`.
fn dump_features_by_compute_time(design: &Design, parameters: &[String]) -> CommandOutput {
    let csv = parameters.iter().any(|p| p == "/csv" || p == "/CSV");
    let separator = if csv { "," } else { "\t" };
    let component = root_component_name(design);
    let mut rows: Vec<(f64, String, &'static str)> = design
        .entries()
        .into_iter()
        .filter(|key| design.feature_id(*key).is_some())
        .map(|key| {
            let time = design.entry_compute_time(key).ok().flatten().unwrap_or(0.0);
            let status = match design.health_state(key) {
                Ok(HealthState::ErrorFeatureHealthState) => "error",
                Ok(HealthState::WarningFeatureHealthState) => "warning",
                _ => "OK",
            };
            (time, design.entry_name(key).unwrap_or_default(), status)
        })
        .collect();
    rows.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut output = CommandOutput::ok(String::new());
    output.lines = rows
        .into_iter()
        .map(|(time, name, status)| {
            [component.as_str(), &name, &general_number(time), status].join(separator)
        })
        .collect();
    output
}

/// The one-line state of a switch.
fn state_line(label: &str, on: bool) -> String {
    format!("{label} is {}.", if on { "on" } else { "off" })
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::NewDesignOptions;

    fn params(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_owned()).collect()
    }

    #[test]
    fn option_group_defaults() {
        let server = ComputeServer::new();
        assert!(server.preview.compute_in_preview);
        assert!(server.preview.compute_in_mouse_drag);
        assert!(server.preview.compute_in_thread);
        assert_eq!(server.preview.minimum_compute_time, 0.2);
        assert!(!server.parallel.multi_thread);
        assert_eq!(server.parallel.minimum_speed_up, 1.1);
        assert!(server.xref.x_ref_place);
        assert!(!server.compute_min_for_editing);
        assert!(!server.show_computed_feature);
    }

    #[test]
    fn setters_write_only_on_change() {
        let mut preview = PreviewOptions::default();
        assert!(!preview.set_minimum_compute_time(0.2));
        assert!(preview.set_minimum_compute_time(0.5));
        assert_eq!(preview.minimum_compute_time, 0.5);
        let mut parallel = ParallelComputingOptions::default();
        assert!(!parallel.set_minimum_speed_up(1.1));
        assert!(parallel.set_minimum_speed_up(2.0));
    }

    #[test]
    fn range_checks() {
        assert!(minimum_compute_time_rejected(0.0));
        assert!(minimum_compute_time_rejected(-1.0));
        assert!(minimum_compute_time_rejected(f64::NEG_INFINITY));
        assert!(!minimum_compute_time_rejected(0.2));
        assert!(!minimum_compute_time_rejected(f64::NAN));
        assert!(!minimum_compute_time_rejected(f64::INFINITY));
        assert!(minimum_speed_up_rejected(0.99));
        assert!(minimum_speed_up_rejected(f64::NEG_INFINITY));
        assert!(!minimum_speed_up_rejected(1.0));
        assert!(!minimum_speed_up_rejected(f64::NAN));
    }

    #[test]
    fn parallel_gate_rules() {
        assert!(!parallel_gate(false, true, 1.1, 10.0, 1.0));
        assert!(!parallel_gate(true, false, 1.1, 10.0, 1.0));
        assert!(parallel_gate(true, true, 10.0, 10.0, 1.0));
        assert!(!parallel_gate(true, true, 10.0 + 1e-9, 10.0, 1.0));
        assert!(parallel_gate(true, true, 1.0, 5.0, 0.0));
        assert!(!parallel_gate(true, true, 1.0 + 1e-9, 5.0, 0.0));
        assert_eq!(compute_time_ratio(10.0, 2.0), 5.0);
    }

    #[test]
    fn numeric_parser_rules() {
        assert_eq!(parse_whole_string_number("1.5"), Some(1.5));
        assert_eq!(parse_whole_string_number("-2"), Some(-2.0));
        assert_eq!(parse_whole_string_number("+3"), Some(3.0));
        assert_eq!(parse_whole_string_number(".5"), Some(0.5));
        assert_eq!(parse_whole_string_number("2e3"), Some(2000.0));
        // No white space, no trailing characters.
        assert_eq!(parse_whole_string_number(" 1"), None);
        assert_eq!(parse_whole_string_number("1 "), None);
        assert_eq!(parse_whole_string_number("1.5x"), None);
        assert_eq!(parse_whole_string_number(""), None);
        assert_eq!(parse_whole_string_number("+"), None);
        // A trailing +, -, e or E is refused, a hex digit e included.
        assert_eq!(parse_whole_string_number("12+"), None);
        assert_eq!(parse_whole_string_number("1e"), None);
        assert_eq!(parse_whole_string_number("1E"), None);
        assert_eq!(parse_whole_string_number("0x1e"), None);
        // Infinity and NaN spellings in any case, with a sign.
        assert_eq!(parse_whole_string_number("inf"), Some(f64::INFINITY));
        assert_eq!(parse_whole_string_number("Infinity"), Some(f64::INFINITY));
        assert_eq!(parse_whole_string_number("INF"), Some(f64::INFINITY));
        assert_eq!(
            parse_whole_string_number("-infinity"),
            Some(f64::NEG_INFINITY)
        );
        assert!(parse_whole_string_number("nan").unwrap().is_nan());
        assert!(parse_whole_string_number("-NaN").unwrap().is_nan());
        assert!(parse_whole_string_number("nan()").unwrap().is_nan());
        assert!(parse_whole_string_number("NAN(x1)").unwrap().is_nan());
        assert_eq!(parse_whole_string_number("nan(x"), None);
        // Hexadecimal numbers.
        assert_eq!(parse_whole_string_number("0x1A"), Some(26.0));
        assert_eq!(parse_whole_string_number("0x1p3"), Some(8.0));
        assert_eq!(parse_whole_string_number("-0x1.8p1"), Some(-3.0));
        assert_eq!(parse_whole_string_number("0x"), None);
        // Out of range is a failure.
        assert_eq!(parse_whole_string_number("1e999"), None);
        assert_eq!(parse_whole_string_number("1e-999"), None);
        assert_eq!(parse_whole_string_number("0e-999"), Some(0.0));
    }

    #[test]
    fn switch_commands() {
        let mut server = ComputeServer::new();
        let out = server.run(CMD_COMPUTE_IN_PREVIEW, &params(&["/off"]), None);
        assert!(out.ok);
        assert!(!server.preview.compute_in_preview);
        // Both flags: /on wins.
        server.run(CMD_COMPUTE_IN_PREVIEW, &params(&["/off", "/on"]), None);
        assert!(server.preview.compute_in_preview);
        // Neither: the value is kept and printed.
        let out = server.run(CMD_PARALLEL_COMPUTING, &[], None);
        assert_eq!(out.lines, ["Parallel computing is off."]);
        server.run(CMD_PARALLEL_COMPUTING, &params(&["/on"]), None);
        let out = server.run(CMD_PARALLEL_COMPUTING_STATE, &[], None);
        assert_eq!(out.lines, ["on"]);
        server.run(CMD_XREF_PLACE, &params(&["/off"]), None);
        assert!(!server.xref.x_ref_place);
        server.run(CMD_ENABLE_COMPUTE_MIN_FOR_EDITING, &params(&["/on"]), None);
        assert!(server.compute_min_for_editing);
    }

    #[test]
    fn numeric_commands() {
        let mut server = ComputeServer::new();
        let out = server.run(CMD_MINIMUM_COMPUTE_TIME, &[], None);
        assert!(out.ok);
        assert_eq!(out.lines, ["Minimum compute time is 0.2."]);
        // Only parameter 0 is used.
        let out = server.run(CMD_MINIMUM_COMPUTE_TIME, &params(&["0.5", "junk"]), None);
        assert!(out.ok);
        assert_eq!(server.preview.minimum_compute_time, 0.5);
        // A parse failure and a range failure leave the option unchanged.
        assert!(
            !server
                .run(CMD_MINIMUM_COMPUTE_TIME, &params(&["abc"]), None)
                .ok
        );
        assert!(
            !server
                .run(CMD_MINIMUM_COMPUTE_TIME, &params(&["0"]), None)
                .ok
        );
        assert_eq!(server.preview.minimum_compute_time, 0.5);
        // Exactly 1.0 is accepted for the ratio; 0.5 is not.
        assert!(
            server
                .run(CMD_MINIMUM_SPEED_UP_RATIO, &params(&["1.0"]), None)
                .ok
        );
        assert_eq!(server.parallel.minimum_speed_up, 1.0);
        assert!(
            !server
                .run(CMD_MINIMUM_SPEED_UP_RATIO, &params(&["0.5"]), None)
                .ok
        );
        // NaN passes the ordered test and is stored; negative infinity does not.
        assert!(
            server
                .run(CMD_MINIMUM_COMPUTE_TIME, &params(&["nan"]), None)
                .ok
        );
        assert!(server.preview.minimum_compute_time.is_nan());
        assert!(
            !server
                .run(CMD_MINIMUM_SPEED_UP_RATIO, &params(&["-inf"]), None)
                .ok
        );
    }

    #[test]
    fn document_commands_need_a_parametric_design() {
        let mut server = ComputeServer::new();
        let out = server.run(CMD_COMPUTE_ALL, &[], None);
        assert!(!out.ok);
        assert_eq!(out.lines, ["There is no active design."]);
        let mut direct = Design::new_direct();
        let out = server.run(CMD_COMPUTE_ALL, &[], Some(&mut direct));
        assert_eq!(out.lines, ["The active design has no parametric history."]);
        let mut design = Design::new(NewDesignOptions::default());
        let out = server.run(CMD_COMPUTE_ALL, &[], Some(&mut design));
        assert!(out.ok, "{out:?}");
        // Unknown names are refused.
        assert!(!server.run("Fusion.Nope", &[], Some(&mut design)).ok);
    }

    #[test]
    fn show_computed_feature_lists_the_features() {
        let mut server = ComputeServer::new();
        server.run(CMD_ENABLE_SHOW_COMPUTED_FEATURE, &params(&["/on"]), None);
        let mut design = Design::new(NewDesignOptions::default());
        design
            .add_feature(cw_features::FeatureClass::Box, &["1cm", "2cm", "3cm"])
            .expect("box");
        let out = server.run(CMD_COMPUTE_ALL, &[], Some(&mut design));
        assert!(out.ok);
        assert_eq!(out.lines.len(), 4, "{out:?}");
        assert_eq!(out.lines[1], "Computed features:");
        let name = design.entry_name(design.entries()[0]).unwrap();
        assert!(out.lines[2].contains(&format!(" {name} (")), "{out:?}");
    }

    #[test]
    fn compute_time_forced_mode_restores_the_option() {
        let mut server = ComputeServer::new();
        let mut design = Design::new(NewDesignOptions::default());
        // Without /f the times are predicted; nothing is computed.
        let out = server.run(CMD_COMPUTE_TIME, &[], Some(&mut design));
        assert!(out.ok, "{out:?}");
        assert!(out.lines[0].starts_with("CPUs "));
        let out = server.run(CMD_COMPUTE_TIME, &params(&["/f"]), Some(&mut design));
        assert!(out.ok, "{out:?}");
        assert!(out.lines[0].starts_with("CPUs "));
        assert!(!server.parallel.multi_thread);
    }

    #[test]
    fn edited_nodes_check_and_compute_time_dump() {
        let mut server = ComputeServer::new();
        let mut design = Design::new(NewDesignOptions::default());
        design
            .add_feature(cw_features::FeatureClass::Box, &["1cm", "2cm", "3cm"])
            .expect("box");
        let out = server.run(CMD_CHECK_NO_EDITED_NODES, &[], Some(&mut design));
        assert!(out.ok, "{out:?}");
        assert!(server.run(CMD_COMPUTE_MINIMUM, &[], Some(&mut design)).ok);
        let out = server.run(
            CMD_DUMP_FEATURES_BY_COMPUTE_TIME,
            &params(&["/csv"]),
            Some(&mut design),
        );
        assert!(out.ok);
        assert_eq!(out.lines.len(), 1);
        let columns: Vec<&str> = out.lines[0].split(',').collect();
        assert_eq!(columns.len(), 4);
        assert_eq!(columns[3], "OK");
        let out = server.run(CMD_DUMP_FEATURES_BY_COMPUTE_TIME, &[], Some(&mut design));
        assert_eq!(out.lines[0].split('\t').count(), 4);
    }

    #[test]
    fn numbers_print_like_a_default_stream() {
        assert_eq!(general_number(0.000_123_456_7), "0.000123457");
        assert_eq!(general_number(0.000_012_3), "1.23e-05");
        assert_eq!(general_number(1.5), "1.5");
        assert_eq!(general_number(1_234_567.0), "1.23457e+06");
        assert_eq!(general_number(0.0), "0");
    }

    #[test]
    fn project_face_flag_switches() {
        let mut server = ComputeServer::new();
        let mut design = Design::new(NewDesignOptions::default());
        let out = server.run(
            CMD_ENABLE_COMPUTE_EARLIEST,
            &params(&["/on"]),
            Some(&mut design),
        );
        assert!(out.ok);
        assert!(design.compute_earliest_for_project_face());
    }

    #[test]
    fn options_round_trip_through_the_file() {
        let dir = std::env::temp_dir().join(format!("cw-ai-compute-{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("dir");
        let mut server = ComputeServer::new();
        server.preview.compute_in_thread = false;
        server.preview.minimum_compute_time = 0.75;
        server.parallel.multi_thread = true;
        server.xref.x_ref_place = false;
        server.compute_min_for_editing = true;
        server.save_options(&dir).expect("save");
        let text = std::fs::read_to_string(dir.join(OPTIONS_FILE_NAME)).expect("read");
        assert!(text.contains("<ComputeInThreadOptionId Value=\"0\"/>"));
        assert!(text.contains("<ParallelComputingOptionId Value=\"1\"/>"));
        let loaded = ComputeServer::load_options(&dir);
        assert!(!loaded.preview.compute_in_thread);
        assert_eq!(loaded.preview.minimum_compute_time, 0.75);
        assert!(loaded.parallel.multi_thread);
        assert!(!loaded.xref.x_ref_place);
        // The switches are not persisted.
        assert!(!loaded.compute_min_for_editing);
        // A missing file gives the defaults.
        let empty = ComputeServer::load_options(&dir.join("absent"));
        assert_eq!(empty, ComputeServer::default());
        std::fs::remove_dir_all(&dir).expect("cleanup");
    }
}
