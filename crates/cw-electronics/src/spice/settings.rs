//! Simulation settings: the analysis, its sweep or time range, the
//! simulator options, and their checks.
//!
//! Every value is kept as the text the user typed. Values are read through
//! [`normalize`] (units and scale suffixes) whenever they are checked or put
//! into the netlist. The settings are stored in the schematic as global
//! attributes (`SIM_TYPE`, `SIM_TEMPERATURE`, …).

use super::number::{normalize, parse_float, parse_int, sweep_step};
use crate::eagle::xml::{Element, Node};

/// The analyses.
pub const ANALYSES: [&str; 4] = ["OP", "DC", "AC", "TRAN"];

/// Simulation settings.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SimSettings {
    /// `OP`, `DC`, `AC` or `TRAN`.
    pub analysis: String,
    /// Temperature in degrees Celsius (`.TEMP`).
    pub temperature: String,
    /// Number of points of a sweep or time range.
    pub num_points: String,
    /// Largest number of points allowed.
    pub max_points: String,
    /// `ABSTOL` option.
    pub abstol: String,
    /// `GMIN` option.
    pub gmin: String,
    /// `PIVREL` option.
    pub pivrel: String,
    /// `ITL1` option.
    pub itl1: String,
    /// `ITL2` option.
    pub itl2: String,
    /// `PIVTOL` option.
    pub pivtol: String,
    /// `RELTOL` option.
    pub reltol: String,
    /// `VNTOL` option.
    pub vntol: String,
    /// `ON` adds a 10 GΩ shunt resistance to every node (`OFF`).
    pub rshunt: String,
    /// `CHGTOL` option.
    pub chgtol: String,
    /// `ITL4` option.
    pub itl4: String,
    /// `TRAP` or `GEAR`.
    pub method: String,
    /// `SRCSTEPS` option.
    pub srcsteps: String,
    /// `TRTOL` option.
    pub trtol: String,
    /// DC sweep source: the netlist name of a voltage or current source
    /// (`V_V1`).
    pub dc_source: String,
    /// DC sweep start value.
    pub dc_start: String,
    /// DC sweep end value.
    pub dc_end: String,
    /// AC sweep type, `Lin` or `Dec`.
    pub ac_type: String,
    /// AC start frequency.
    pub ac_start: String,
    /// AC end frequency.
    pub ac_end: String,
    /// Transient start time.
    pub tran_start: String,
    /// Transient end time.
    pub tran_end: String,
    /// Largest transient time step (empty: the time step).
    pub tran_tmax: String,
    /// Plot theme of the results (`dark` or `light`), kept with the
    /// settings.
    pub theme: String,
}

impl Default for SimSettings {
    fn default() -> Self {
        SimSettings {
            analysis: "OP".into(),
            temperature: "25.0".into(),
            num_points: "500".into(),
            max_points: "2000".into(),
            abstol: "1e-12".into(),
            gmin: "1e-12".into(),
            pivrel: "1e-3".into(),
            itl1: "100".into(),
            itl2: "50".into(),
            pivtol: "1e-13".into(),
            reltol: "1e-3".into(),
            vntol: "1e-6".into(),
            rshunt: "OFF".into(),
            chgtol: "1e-15".into(),
            itl4: "10".into(),
            method: "TRAP".into(),
            srcsteps: "0".into(),
            trtol: "7".into(),
            dc_source: String::new(),
            dc_start: String::new(),
            dc_end: String::new(),
            ac_type: "Dec".into(),
            ac_start: "1".into(),
            ac_end: String::new(),
            tran_start: String::new(),
            tran_end: String::new(),
            tran_tmax: String::new(),
            theme: "dark".into(),
        }
    }
}

/// The schematic attribute that holds each stored setting.
const ATTRIBUTES: [&str; 28] = [
    "SIM_TYPE",
    "SIM_TEMPERATURE",
    "SIM_DC_SOURCE",
    "SIM_DC_START",
    "SIM_DC_END",
    "SIM_AC_SWEEP_TYPE",
    "SIM_TRAN_AC_START",
    "SIM_TRAN_AC_END",
    "SIM_TRAN_START",
    "SIM_TRAN_END",
    "SIM_TRAN_TMAX",
    "SIM_NUMPOINTS",
    "SIM_MAX_LIMIT",
    "SIM_ABSTOL",
    "SIM_GMIN",
    "SIM_PIVREL",
    "SIM_ITL1",
    "SIM_ITL2",
    "SIM_PIVTOL",
    "SIM_RELTOL",
    "SIM_VNTOL",
    "SIM_RSHUNT",
    "SIM_CHGTOL",
    "SIM_ITL4",
    "SIM_METHOD",
    "SIM_SRCSTEPS",
    "SIM_TRTOL",
    "SIM_THEME",
];

fn empty_or_bad(text: &str) -> bool {
    text.is_empty()
}

/// A non-negative number setting.
fn check_float(value: &str, name: &str, errors: &mut Vec<String>) -> bool {
    let v = normalize(value);
    match parse_float(&v) {
        Some(f) if !empty_or_bad(&v) && f >= 0.0 => true,
        _ => {
            errors.push(format!("Invalid {name}: it should be a positive number."));
            false
        }
    }
}

/// A non-negative integer setting (the integer is read from the text as
/// typed; emptiness is judged after normalising).
fn check_int(value: &str, name: &str, errors: &mut Vec<String>) -> bool {
    let v = normalize(value);
    match parse_int(value) {
        Some(i) if !empty_or_bad(&v) && i >= 0 => true,
        _ => {
            errors.push(format!("Invalid {name}: it should be a positive number."));
            false
        }
    }
}

/// A float read after normalising, with emptiness counting as failure.
fn read(value: &str) -> Option<f32> {
    let v = normalize(value);
    if v.is_empty() {
        return None;
    }
    parse_float(&v)
}

/// The DC sweep range.
pub fn check_dc_range(start: &str, end: &str, errors: &mut Vec<String>) -> bool {
    let Some(s) = read(start) else {
        errors.push("DC Start must be a floating point value.".into());
        return false;
    };
    let Some(e) = read(end) else {
        errors.push("DC End must be a floating point value.".into());
        return false;
    };
    if e == s {
        errors.push("DC End must not equal DC Start value.".into());
        return false;
    }
    true
}

/// The AC frequency range.
pub fn check_ac_range(start: &str, end: &str, errors: &mut Vec<String>) -> bool {
    let s = match read(start) {
        Some(s) if s > 0.0 => s,
        _ => {
            errors.push("AC Start value must be a positive floating point value.".into());
            return false;
        }
    };
    let e = match read(end) {
        Some(e) if e > 0.0 => e,
        _ => {
            errors.push("AC End value must be a positive floating point value.".into());
            return false;
        }
    };
    if e <= s {
        errors.push("AC End frequency must be > AC Start frequency.".into());
        return false;
    }
    true
}

/// The transient time range.
pub fn check_tran_range(start: &str, end: &str, errors: &mut Vec<String>) -> bool {
    let s = match read(start) {
        Some(s) if s >= 0.0 => s,
        _ => {
            errors.push("TRAN Start value must be a positive number.".into());
            return false;
        }
    };
    let e = match read(end) {
        Some(e) if e >= 0.0 => e,
        _ => {
            errors.push("TRAN Stop value must be a positive number.".into());
            return false;
        }
    };
    if e <= s {
        errors.push("TRAN Stop time must be > TRAN Start time".into());
        return false;
    }
    true
}

/// The point limit: an integer above 1.
pub fn check_max_points(value: &str, errors: &mut Vec<String>) -> bool {
    let v = normalize(value);
    match parse_int(&v) {
        Some(i) if !v.is_empty() && i >= 2 => true,
        _ => {
            errors.push("PointLimit must be an integer value > 1.".into());
            false
        }
    }
}

/// The number of points: an integer from 1 to the point limit.
pub fn check_num_points(value: &str, max_points: &str, errors: &mut Vec<String>) -> bool {
    let v = normalize(value);
    let Some(i) = parse_int(&v).filter(|_| !v.is_empty()) else {
        errors.push("# Points must be an integer value.".into());
        return false;
    };
    let max = parse_int(&normalize(max_points)).unwrap_or(0);
    if 0 < i && i <= max {
        return true;
    }
    errors.push(format!(
        "The number of points should be between 1 and {max_points}."
    ));
    false
}

/// The temperature: a floating point number.
pub fn check_temperature(value: &str, errors: &mut Vec<String>) -> bool {
    if parse_float(value).is_some() {
        return true;
    }
    errors.push("Temperature must be a floating point value.".into());
    false
}

/// The largest time step: empty, or a non-negative number.
pub fn check_tmax(value: &str, errors: &mut Vec<String>) -> bool {
    let v = normalize(value);
    if !v.is_empty() && !parse_float(&v).is_some_and(|f| f >= 0.0) {
        errors.push("TMAX value must be a positive number.".into());
        return false;
    }
    true
}

fn decimal_point(s: &mut String) {
    *s = s.replace(',', ".");
}

impl SimSettings {
    /// Reads the settings stored in a schematic's global attributes; `None`
    /// when the schematic has none (no `SIM_TYPE`).
    pub fn from_schematic(schematic: &Element) -> Option<SimSettings> {
        let attrs = schematic.child("attributes")?;
        let get = |name: &str| {
            attrs
                .children_named("attribute")
                .find(|a| a.attr("name") == Some(name))
                .map(|a| a.attr("value").unwrap_or("").to_string())
        };
        let analysis = get("SIM_TYPE")?;
        let text = |name: &str| get(name).unwrap_or_default();
        let defaults = SimSettings::default();
        let choose = |name: &str, options: &[&str], fallback: &str| {
            let v = text(name);
            options
                .iter()
                .find(|o| o.eq_ignore_ascii_case(&v))
                .map(|o| o.to_string())
                .unwrap_or_else(|| fallback.to_string())
        };
        Some(SimSettings {
            analysis: choose("SIM_TYPE", &ANALYSES, &analysis),
            temperature: text("SIM_TEMPERATURE"),
            dc_source: text("SIM_DC_SOURCE"),
            dc_start: text("SIM_DC_START"),
            dc_end: text("SIM_DC_END"),
            ac_type: choose("SIM_AC_SWEEP_TYPE", &["Lin", "Dec"], &defaults.ac_type),
            ac_start: text("SIM_TRAN_AC_START"),
            ac_end: text("SIM_TRAN_AC_END"),
            tran_start: text("SIM_TRAN_START"),
            tran_end: text("SIM_TRAN_END"),
            tran_tmax: text("SIM_TRAN_TMAX"),
            num_points: text("SIM_NUMPOINTS"),
            max_points: text("SIM_MAX_LIMIT"),
            abstol: text("SIM_ABSTOL"),
            gmin: text("SIM_GMIN"),
            pivrel: text("SIM_PIVREL"),
            itl1: text("SIM_ITL1"),
            itl2: text("SIM_ITL2"),
            pivtol: text("SIM_PIVTOL"),
            reltol: text("SIM_RELTOL"),
            vntol: text("SIM_VNTOL"),
            rshunt: choose("SIM_RSHUNT", &["ON", "OFF"], &defaults.rshunt),
            chgtol: text("SIM_CHGTOL"),
            itl4: text("SIM_ITL4"),
            method: choose("SIM_METHOD", &["TRAP", "GEAR"], &defaults.method),
            srcsteps: text("SIM_SRCSTEPS"),
            trtol: text("SIM_TRTOL"),
            theme: choose("SIM_THEME", &["dark", "light"], &defaults.theme),
        })
    }

    /// The stored attributes, in storing order.
    pub fn attributes(&self) -> Vec<(&'static str, String)> {
        let values = [
            &self.analysis,
            &self.temperature,
            &self.dc_source,
            &self.dc_start,
            &self.dc_end,
            &self.ac_type,
            &self.ac_start,
            &self.ac_end,
            &self.tran_start,
            &self.tran_end,
            &self.tran_tmax,
            &self.num_points,
            &self.max_points,
            &self.abstol,
            &self.gmin,
            &self.pivrel,
            &self.itl1,
            &self.itl2,
            &self.pivtol,
            &self.reltol,
            &self.vntol,
            &self.rshunt,
            &self.chgtol,
            &self.itl4,
            &self.method,
            &self.srcsteps,
            &self.trtol,
            &self.theme,
        ];
        ATTRIBUTES
            .iter()
            .zip(values)
            .map(|(n, v)| (*n, v.clone()))
            .collect()
    }

    /// Stores the settings in a schematic's global attributes, replacing
    /// stored ones.
    pub fn store(&self, schematic: &mut Element) {
        if schematic.child("attributes").is_none() {
            // `<attributes>` follows `<description>` and `<libraries>`.
            let at = schematic
                .children
                .iter()
                .rposition(|n| {
                    matches!(n, Node::Element(e) if e.name == "description" || e.name == "libraries")
                })
                .map(|i| i + 1)
                .unwrap_or(0);
            schematic
                .children
                .insert(at, Node::Element(Element::new("attributes")));
        }
        let attrs = schematic.child_mut("attributes").expect("just ensured");
        for (name, value) in self.attributes() {
            if let Some(a) = attrs
                .elements_mut()
                .find(|a| a.name == "attribute" && a.attr("name") == Some(name))
            {
                a.set_attr("value", value);
            } else {
                attrs.children.push(Node::Element(
                    Element::new("attribute")
                        .with_attr("name", name)
                        .with_attr("value", value),
                ));
            }
        }
    }

    /// Checks the settings for the selected analysis, putting dots for
    /// decimal commas in the checked numbers and, for a transient analysis
    /// without a largest time step, using the time step. Returns the
    /// messages to show when a check fails (`show` adds the message of a
    /// missing DC source).
    pub fn validate(&mut self, show: bool) -> Result<(), Vec<String>> {
        let mut errors = Vec::new();
        let mut ok = check_max_points(&self.max_points, &mut errors)
            && check_num_points(&self.num_points, &self.max_points, &mut errors)
            && check_temperature(&self.temperature, &mut errors)
            && check_float(&self.abstol, "ABSTOL", &mut errors)
            && check_float(&self.gmin, "GMIN", &mut errors)
            && check_int(&self.itl1, "ITL1", &mut errors)
            && check_float(&self.pivrel, "PIVREL", &mut errors)
            && check_float(&self.pivtol, "PIVTOL", &mut errors)
            && check_float(&self.reltol, "RELTOL", &mut errors)
            && check_float(&self.vntol, "VNTOL", &mut errors);
        if ok {
            for v in [
                &mut self.abstol,
                &mut self.gmin,
                &mut self.pivrel,
                &mut self.pivtol,
                &mut self.reltol,
                &mut self.vntol,
            ] {
                decimal_point(v);
            }
        }
        match self.analysis.as_str() {
            "DC" => {
                if normalize(&self.dc_source).is_empty() {
                    if show {
                        errors.push("DC source must be specified.".into());
                    }
                    ok = false;
                } else {
                    ok = ok
                        && check_dc_range(&self.dc_start, &self.dc_end, &mut errors)
                        && check_int(&self.itl2, "ITL2", &mut errors);
                    if ok {
                        decimal_point(&mut self.dc_start);
                        decimal_point(&mut self.dc_end);
                    }
                }
            }
            "AC" => {
                ok = ok && check_ac_range(&self.ac_start, &self.ac_end, &mut errors);
                if ok {
                    decimal_point(&mut self.ac_start);
                    decimal_point(&mut self.ac_end);
                }
            }
            "TRAN" => {
                ok = ok
                    && check_tran_range(&self.tran_start, &self.tran_end, &mut errors)
                    && check_tmax(&self.tran_tmax, &mut errors);
                if ok && self.tran_tmax.is_empty() {
                    self.tran_tmax = sweep_step(
                        &normalize(&self.tran_start),
                        &normalize(&self.tran_end),
                        &normalize(&self.num_points),
                    );
                }
                ok = ok
                    && check_float(&self.chgtol, "CHGTOL", &mut errors)
                    && check_float(&self.trtol, "TRTOL", &mut errors)
                    && check_int(&self.itl4, "ITL4", &mut errors)
                    && check_int(&self.srcsteps, "SRCSTEPS", &mut errors);
                if ok {
                    for v in [
                        &mut self.tran_start,
                        &mut self.tran_end,
                        &mut self.tran_tmax,
                        &mut self.chgtol,
                        &mut self.trtol,
                    ] {
                        decimal_point(v);
                    }
                }
            }
            _ => {}
        }
        if ok { Ok(()) } else { Err(errors) }
    }

    /// The settings a run uses: as stored, except that the DC source (stored
    /// as the part name shown in the settings) becomes the netlist name of
    /// the source it selects, empty when it selects none.
    pub fn for_run(&self, design: &super::design::SpiceDesign<'_>) -> SimSettings {
        let mut run = self.clone();
        run.dc_source = design.dc_source_netlist_name(&self.dc_source);
        run
    }

    /// The analysis command (`.OP`, `.DC …`, `.AC …`, `.TRAN …`); `None`
    /// for an unknown analysis.
    pub fn analysis_line(&self) -> Option<String> {
        match self.analysis.as_str() {
            "OP" => Some(".OP".into()),
            "DC" => {
                let start = normalize(&self.dc_start);
                let end = normalize(&self.dc_end);
                let step = sweep_step(&start, &end, &self.num_points);
                Some(format!(".DC {} {start} {end} {step} ", self.dc_source))
            }
            "AC" => Some(format!(
                ".AC {} {} {} {} ",
                self.ac_type,
                self.num_points,
                normalize(&self.ac_start),
                normalize(&self.ac_end)
            )),
            "TRAN" => {
                let start = normalize(&self.tran_start);
                let end = normalize(&self.tran_end);
                let step = sweep_step(&start, &end, &self.num_points);
                let mut line = format!(".TRAN {step} {end} {start} ");
                if !self.tran_tmax.is_empty() {
                    line.push_str(&normalize(&self.tran_tmax));
                    line.push(' ');
                }
                Some(line)
            }
            _ => None,
        }
    }

    /// The `.OPTIONS` line.
    pub fn options_line(&self) -> String {
        let rshunt = if self.rshunt.eq_ignore_ascii_case("ON") {
            "RSHUNT=10e9 "
        } else {
            ""
        };
        format!(
            ".OPTIONS ABSTOL={} GMIN={} PIVREL={} ITL1={} ITL2={} PIVTOL={} RELTOL={} VNTOL={} \
             {rshunt}CHGTOL={} ITL4={} METHOD={} SRCSTEPS={} TRTOL={} NODE",
            self.abstol,
            self.gmin,
            self.pivrel,
            self.itl1,
            self.itl2,
            self.pivtol,
            self.reltol,
            self.vntol,
            self.chgtol,
            self.itl4,
            self.method,
            self.srcsteps,
            self.trtol
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tran(start: &str, end: &str, tmax: &str) -> SimSettings {
        SimSettings {
            analysis: "TRAN".into(),
            tran_start: start.into(),
            tran_end: end.into(),
            tran_tmax: tmax.into(),
            ..SimSettings::default()
        }
    }

    #[test]
    fn analysis_lines() {
        let mut t = tran("0", "5m", "");
        t.validate(true).unwrap();
        assert_eq!(t.tran_tmax, "1e-05");
        assert_eq!(t.analysis_line().unwrap(), ".TRAN 1e-05 0.005 0 1e-05 ");
        let mut t = tran("0", "1m", "1u");
        t.validate(true).unwrap();
        assert_eq!(t.analysis_line().unwrap(), ".TRAN 2e-06 0.001 0 1e-06 ");
        let ac = SimSettings {
            analysis: "AC".into(),
            ac_start: "1".into(),
            ac_end: "1Meg".into(),
            ..SimSettings::default()
        };
        assert_eq!(ac.analysis_line().unwrap(), ".AC Dec 500 1 1e+06 ");
        let ac = SimSettings {
            analysis: "AC".into(),
            ac_type: "Lin".into(),
            ac_start: "10".into(),
            ac_end: "100k".into(),
            ..SimSettings::default()
        };
        assert_eq!(ac.analysis_line().unwrap(), ".AC Lin 500 10 100000 ");
        let dc = SimSettings {
            analysis: "DC".into(),
            dc_source: "V_V1".into(),
            dc_start: "0".into(),
            dc_end: "5".into(),
            ..SimSettings::default()
        };
        assert_eq!(dc.analysis_line().unwrap(), ".DC V_V1 0 5 0.01 ");
        assert_eq!(SimSettings::default().analysis_line().unwrap(), ".OP");
    }

    #[test]
    fn options_line() {
        assert_eq!(
            SimSettings::default().options_line(),
            ".OPTIONS ABSTOL=1e-12 GMIN=1e-12 PIVREL=1e-3 ITL1=100 ITL2=50 PIVTOL=1e-13 \
             RELTOL=1e-3 VNTOL=1e-6 CHGTOL=1e-15 ITL4=10 METHOD=TRAP SRCSTEPS=0 TRTOL=7 NODE"
        );
    }

    #[test]
    fn validation_messages() {
        let mut t = tran("1m", "1m", "");
        assert_eq!(
            t.validate(true),
            Err(vec!["TRAN Stop time must be > TRAN Start time".to_string()])
        );
        let mut t = tran("0", "1m", "-1");
        assert_eq!(
            t.validate(true),
            Err(vec!["TMAX value must be a positive number.".to_string()])
        );
        let mut d = SimSettings {
            analysis: "DC".into(),
            ..SimSettings::default()
        };
        assert_eq!(
            d.validate(true),
            Err(vec!["DC source must be specified.".to_string()])
        );
        assert_eq!(d.validate(false), Err(vec![]));
        let mut s = SimSettings {
            reltol: "abc".into(),
            ..SimSettings::default()
        };
        assert_eq!(
            s.validate(true),
            Err(vec![
                "Invalid RELTOL: it should be a positive number.".to_string()
            ])
        );
        let mut s = SimSettings {
            num_points: "3000".into(),
            ..SimSettings::default()
        };
        assert_eq!(
            s.validate(true),
            Err(vec![
                "The number of points should be between 1 and 2000.".to_string()
            ])
        );
        let mut s = SimSettings {
            abstol: "1,5e-12".into(),
            ..SimSettings::default()
        };
        s.validate(true).unwrap();
        assert_eq!(s.abstol, "1.5e-12");
    }

    #[test]
    fn stored_in_the_schematic() {
        let mut sch = Element::new("schematic");
        assert!(SimSettings::from_schematic(&sch).is_none());
        let s = tran("0", "5m", "");
        s.store(&mut sch);
        assert_eq!(SimSettings::from_schematic(&sch), Some(s.clone()));
        let mut t = s.clone();
        t.tran_end = "1m".into();
        t.store(&mut sch);
        assert_eq!(SimSettings::from_schematic(&sch), Some(t));
    }
}
