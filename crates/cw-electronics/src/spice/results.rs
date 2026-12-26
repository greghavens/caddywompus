//! Reading the simulator's results: its ASCII raw file (`write` output with
//! `filetype=ascii`).
//!
//! The raw file has a header (title, date, plot name, flags, number of
//! variables, number of points), a `Variables:` list (`index name type`,
//! tab separated) and a `Values:` list (one value per line; the first value
//! of each point is preceded by the point index). Complex values are
//! `re,im`.

/// One variable of a results file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Variable {
    /// Name as read back: lower case; the sweep variable is named
    /// `x-axis:<name>` (`x-axis:time`, `x-axis:frequency`,
    /// `x-axis:v-sweep`); node voltages of sweeps read `v(<node>)`;
    /// `i(i(x))` reads `i(x)`.
    pub name: String,
    /// The variable's type (`time`, `frequency`, `voltage`, `current`, …).
    pub kind: String,
}

/// Parsed simulation results.
#[derive(Clone, Debug, PartialEq)]
pub struct Results {
    /// The analysis the plot name names (`DC`, `AC`, `TRAN`, `OP`), if any.
    pub analysis: Option<String>,
    /// The variables in file order.
    pub variables: Vec<Variable>,
    /// Values of each variable, in variable order. Complex values are kept
    /// as their magnitude, phases (`cph(…)`) as their real part.
    pub values: Vec<Vec<f32>>,
}

impl Results {
    /// The sweep variable (time, frequency or swept source) and its values.
    pub fn x_axis(&self) -> Option<(&str, &[f32])> {
        let mut found = None;
        for (v, vals) in self.variables.iter().zip(&self.values) {
            if v.name.contains("x-axis") {
                found = Some((v.name.as_str(), vals.as_slice()));
            }
        }
        found
    }

    /// Currents (`i(…)`) with their values.
    pub fn currents(&self) -> Vec<(&str, &[f32])> {
        self.series(true)
    }

    /// Node voltages and other non-current vectors with their values.
    pub fn voltages(&self) -> Vec<(&str, &[f32])> {
        self.series(false)
    }

    fn series(&self, currents: bool) -> Vec<(&str, &[f32])> {
        self.variables
            .iter()
            .zip(&self.values)
            .filter(|(v, _)| !v.name.contains("x-axis"))
            .filter(|(v, _)| v.name.to_lowercase().starts_with("i(") == currents)
            .map(|(v, vals)| (v.name.as_str(), vals.as_slice()))
            .collect()
    }
}

/// A single-precision number in the C locale; 0 for text that is not one or
/// is out of range.
fn c_float(text: &str) -> f32 {
    let t = text.trim();
    let Ok(d) = t.parse::<f64>() else {
        return 0.0;
    };
    if d.is_finite() && d.abs() > f32::MAX as f64 {
        return 0.0;
    }
    let f = d as f32;
    if d != 0.0 && f == 0.0 {
        return 0.0;
    }
    f
}

fn contains_ci(s: &str, needle: &str) -> bool {
    s.to_lowercase().contains(&needle.to_lowercase())
}

fn starts_ci(s: &str, prefix: &str) -> bool {
    s.to_lowercase().starts_with(&prefix.to_lowercase())
}

/// The value after a `No. …: ` label.
fn count(line: &str, label: &str) -> Option<i32> {
    let mut t = line.trim().to_string();
    if let Some(at) = t.to_lowercase().find(&label.to_lowercase()) {
        t.replace_range(at..at + label.len(), "");
    }
    super::number::parse_int(&t)
}

/// Reads a results file. `None` when it is not a complete results file.
pub fn parse(text: &str) -> Option<Results> {
    let lines: Vec<&str> = text.lines().filter(|l| !l.is_empty()).collect();
    if lines.len() < 7 {
        return None;
    }
    let plot = lines[2].trim();
    let flags = lines[3].trim();
    let n = count(lines[4], "No. Variables: ")?;
    let points = usize::try_from(count(lines[5], "No. Points: ")?).ok()?;
    if n <= 0 {
        return None;
    }
    let n = n as usize;
    let analysis = [
        ("DC transfer characteristic", "DC"),
        ("AC Analysis", "AC"),
        ("Transient Analysis", "TRAN"),
        ("Operating Point", "OP"),
    ]
    .iter()
    .find(|(text, _)| contains_ci(plot, text))
    .map(|(_, a)| a.to_string());
    let voltage_name = super::pattern::Pattern::new(r"v[\(]{1}.*[\)]{1}").expect("valid pattern");
    let mut variables: Vec<Variable> = Vec::new();
    let mut values: Vec<Vec<f32>> = Vec::new();
    let mut state = 0;
    let mut index = 0usize;
    for raw in &lines[6..] {
        let line = raw.trim();
        if state == 0 && starts_ci(line, "Variables:") {
            state = 1;
            index = 0;
        } else if state == 1 {
            let words: Vec<&str> = line.split('\t').filter(|w| !w.is_empty()).collect();
            if words.len() < 3 {
                return None;
            }
            let mut name = words[1].trim().to_string();
            let kind = words[2].trim().to_string();
            if index == 0 {
                if contains_ci(&kind, "time") || contains_ci(&kind, "frequency") {
                    name = format!("x-axis:{name}");
                } else if contains_ci(&kind, "voltage") && contains_ci(&name, "v-sweep") {
                    name = "x-axis:v-sweep".into();
                }
            }
            let op = analysis
                .as_deref()
                .is_some_and(|a| a.eq_ignore_ascii_case("OP"));
            if kind == "voltage" && !op && voltage_name.find(&name).is_none() {
                name = format!("v({name})");
            }
            if starts_ci(&name, "i(i(") && name.to_lowercase().ends_with("))") {
                let inner: String = name.chars().skip(2).collect();
                let mut chars: Vec<char> = inner.chars().collect();
                chars.pop();
                name = chars.into_iter().collect();
            }
            variables.push(Variable {
                name: name.to_lowercase(),
                kind,
            });
            values.push(Vec::new());
            index += 1;
            if index.is_multiple_of(n) {
                state = 0;
            }
        } else if state == 0 && starts_ci(line, "Values:") {
            state = 2;
            index = 0;
        } else if state == 2 {
            let words: Vec<&str> = line.split('\t').filter(|w| !w.is_empty()).collect();
            let text = if index == 0 && words.len() == 2 {
                words[1]
            } else if words.len() == 1 {
                words[0]
            } else {
                return None;
            };
            let text = text.trim();
            let value = if contains_ci(flags, "real") {
                c_float(text)
            } else if contains_ci(flags, "complex") {
                let parts: Vec<&str> = text.split(',').filter(|p| !p.is_empty()).collect();
                if parts.len() != 2 {
                    return None;
                }
                let re = c_float(parts[0]);
                let im = c_float(parts[1]);
                let magnitude = (re * re + im * im).sqrt();
                let phase = variables
                    .get(index)
                    .is_some_and(|v| starts_ci(&v.name, "cph("));
                if im == 0.0 && phase { re } else { magnitude }
            } else {
                return None;
            };
            if let Some(series) = values.get_mut(index) {
                series.push(value);
            }
            index = (index + 1) % n;
        }
    }
    if state != 2 || variables.len() != n || values.iter().any(|v| v.len() != points) {
        return None;
    }
    Some(Results {
        analysis,
        variables,
        values,
    })
}

/// One row of the operating-point table.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OperatingPointRow {
    /// Variable type (`voltage`, `current`).
    pub kind: String,
    /// Variable name.
    pub name: String,
    /// Value as written in the results file.
    pub value: String,
}

/// The operating-point table of a results file: one row per variable.
/// `None` when the file has no `Variables:` or `Values:` line.
pub fn operating_point(text: &str) -> Option<Vec<OperatingPointRow>> {
    let lines: Vec<&str> = text.split(['\r', '\n']).filter(|l| !l.is_empty()).collect();
    let v = lines.iter().position(|l| *l == "Variables:")?;
    let w = lines.iter().position(|l| *l == "Values:")?;
    let words = |s: &str| -> Vec<String> { s.split_whitespace().map(str::to_string).collect() };
    let mut rows = Vec::new();
    for (value_line, line) in (w + 1..).zip(lines.iter().take(w).skip(v + 1)) {
        let var = words(line);
        let val = lines.get(value_line).map(|l| words(l)).unwrap_or_default();
        rows.push(OperatingPointRow {
            kind: var.get(2).cloned().unwrap_or_default(),
            name: var.get(1).cloned().unwrap_or_default(),
            value: val.last().cloned().unwrap_or_default(),
        });
    }
    Some(rows)
}

/// The operating-point table as comma-separated text (`Type,Name,Value`
/// header, rows joined by line breaks).
pub fn operating_point_csv(rows: &[OperatingPointRow]) -> String {
    let mut lines = vec!["Type,Name,Value".to_string()];
    lines.extend(
        rows.iter()
            .map(|r| format!("{},{},{}", r.kind, r.name, r.value)),
    );
    lines.join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;

    const TRAN: &str = "Title: * spicenetlist\nDate: Wed Dec 23 17:57:00  2026\n\
Plotname: Transient Analysis\nFlags: real\nNo. Variables: 3\nNo. Points: 2\nVariables:\n\
\t0\ttime\ttime\n\t1\tin\tvoltage\n\t2\ti(v_v1)\tcurrent\nValues:\n\
 0\t0.000000000000000e+00\n\t0.000000000000000e+00\n\t-1.5e-04\n\n\
 1\t1.000000000000000e-05\n\t6.279052e-02\n\t-2.5e-05\n\n";

    #[test]
    fn transient_results() {
        let r = parse(TRAN).unwrap();
        assert_eq!(r.analysis.as_deref(), Some("TRAN"));
        let names: Vec<&str> = r.variables.iter().map(|v| v.name.as_str()).collect();
        assert_eq!(names, ["x-axis:time", "v(in)", "i(v_v1)"]);
        assert_eq!(r.x_axis().unwrap().1, &[0.0, 1e-5]);
        assert_eq!(r.voltages(), vec![("v(in)", &[0.0f32, 6.279052e-2][..])]);
        assert_eq!(r.currents(), vec![("i(v_v1)", &[-1.5e-4f32, -2.5e-5][..])]);
    }

    #[test]
    fn complex_values() {
        let ac = "Title: x\nDate: d\nPlotname: AC Analysis\nFlags: complex\nNo. Variables: 3\n\
No. Points: 1\nVariables:\n\t0\tfrequency\tfrequency grid=3\n\t1\tout\tvoltage\n\
\t2\tcph(v(out))\tnotype\nValues:\n 0\t1.0e+00,0.0e+00\n\t3.0e+00,4.0e+00\n\t-0.5,0.0\n";
        let r = parse(ac).unwrap();
        assert_eq!(r.variables[1].name, "v(out)");
        assert_eq!(r.values, vec![vec![1.0], vec![5.0], vec![-0.5]]);
        assert!(parse("short\n").is_none());
    }

    #[test]
    fn operating_point_table() {
        let op = "Title: x\nDate: d\nPlotname: Operating Point\nFlags: real\nNo. Variables: 2\n\
No. Points: 1\nVariables:\n\t0\tin\tvoltage\n\t1\ti(v_v1)\tcurrent\nValues:\n 0\t1.0e+00\n\t-2.0e-03\n";
        let rows = operating_point(op).unwrap();
        assert_eq!(
            operating_point_csv(&rows),
            "Type,Name,Value\nvoltage,in,1.0e+00\ncurrent,i(v_v1),-2.0e-03"
        );
        let r = parse(op).unwrap();
        assert_eq!(r.variables[0].name, "in");
    }
}
