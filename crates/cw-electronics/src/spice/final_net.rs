//! The netlist the simulator runs, made from the exported netlist and the
//! simulation settings.
//!
//! Line by line:
//!
//! - comment and empty lines are copied; after the `.OPTIONS` comment the
//!   options line follows, and after the simulation comment of an `OP`
//!   analysis the control block;
//! - `.TEMP=` takes the temperature setting (and a blank line after it);
//! - the `.print` line of the selected analysis becomes the control block
//!   (`.control`, `set filetype=ascii`, the analysis, `write <results>
//!   <probes>`, `.endc`); the other `.print` lines become empty. For an AC
//!   analysis phase probes `VP(n)` become `CPH(V(n))`; otherwise they are
//!   left out. Digital probes are left out except for a transient analysis;
//! - when the run works in a temporary folder, a digital source's
//!   `input_file` keeps only its file name;
//! - a transient analysis gets `UIC` when a line before the simulation
//!   section sets an initial condition (`IC=`).
//!
//! Model file names with white space make the netlist unrunnable.
//!
//! Then digital nodes probed in a transient analysis get an analog copy: a
//! digital-to-analog bridge subcircuit instance `X_D<k> <net> DIG_<net>`
//! before the models, the probe `DIG(<net>)` read as `V(DIG_<net>)`, and the
//! bridge subcircuit itself before the simulation section.

use super::pattern::Pattern;
use super::settings::SimSettings;

/// Placeholder for the bridge subcircuit's name until it is known.
const BRIDGE_PLACEHOLDER: &str = "{DTOAB__MODEL__INSERT}";

/// The simulator's netlist.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FinalNet {
    /// Netlist text.
    pub text: String,
    /// False when a model file name has white space (the simulator cannot
    /// read it).
    pub runnable: bool,
    /// Probed digital nets and their analog copies, lower case, in bridge
    /// order.
    pub digital_nodes: Vec<(String, String)>,
}

/// The last path component (after the last `/`).
pub fn file_name(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

/// Byte position of `needle` in `hay` from byte `from`, ignoring ASCII case.
fn find_ci(hay: &str, needle: &str, from: usize) -> Option<usize> {
    if from > hay.len() {
        return None;
    }
    hay.to_ascii_lowercase()[from..]
        .find(&needle.to_ascii_lowercase())
        .map(|i| i + from)
}

fn find_cs(hay: &str, needle: &str, from: usize) -> Option<usize> {
    if from > hay.len() {
        return None;
    }
    hay[from..].find(needle).map(|i| i + from)
}

fn starts_ci(s: &str, prefix: &str) -> bool {
    find_ci(s, prefix, 0) == Some(0)
}

/// Removes every `<open>…)` group, the open text matched with or without
/// case. Stops when a group has no closing parenthesis.
fn remove_groups(line: &mut String, open: &str, ignore_case: bool) {
    let find = |s: &str, n: &str, from: usize| {
        if ignore_case {
            find_ci(s, n, from)
        } else {
            find_cs(s, n, from)
        }
    };
    while let Some(i) = find(line, open, 0) {
        let Some(j) = find(line, ")", i) else {
            break;
        };
        line.replace_range(i..=j, "");
    }
}

/// The `.print` line of the analysis becomes the control block; `None` when
/// it is the `.print` line of another analysis.
fn control_block(
    line: &str,
    analysis: &str,
    analysis_line: &mut String,
    results_file: &str,
) -> Option<String> {
    let selected = (analysis.eq_ignore_ascii_case("AC") && line.starts_with(".print AC "))
        || (analysis.eq_ignore_ascii_case("DC") && line.starts_with(".print DC "))
        || (analysis.eq_ignore_ascii_case("TRAN") && line.starts_with(".print TRAN "));
    if !selected {
        return None;
    }
    let mut line = line.to_string();
    if analysis.eq_ignore_ascii_case("AC") {
        while let Some(i) = find_ci(&line, " VP(", 0) {
            let Some(j) = find_ci(&line, ")", i) else {
                break;
            };
            let after = &line[i + 4..];
            let inner = after.find(')').map(|k| &after[..k]).unwrap_or(after);
            line = format!("{} CPH(V({inner})) {}", &line[..i], &line[j + 1..]);
        }
    } else {
        while line.contains("Vp") {
            let Some(i) = find_cs(&line, "Vp(", 0) else {
                break;
            };
            let Some(j) = find_cs(&line, ")", i) else {
                break;
            };
            line.replace_range(i..=j, "");
        }
    }
    if analysis != "TRAN" {
        remove_groups(&mut line, "DIG(", true);
    }
    let first = line.find(' ');
    let second = match first {
        Some(f) => find_cs(&line, " ", f + 1),
        None => find_cs(&line, " ", 0),
    };
    let probes = match second {
        Some(s) => line[s + 1..].trim().to_string(),
        None => line.trim().to_string(),
    };
    if analysis_line.starts_with('.') {
        analysis_line.remove(0);
    }
    Some(format!(
        ".control\nset filetype=ascii\n{analysis_line}\nwrite {results_file} {probes}\n.endc\n"
    ))
}

/// Model file comment lines: true when the named file has white space in
/// its name.
fn model_file_has_space(line: &str) -> bool {
    let space = |name: &str| name.chars().any(char::is_whitespace);
    if let Some(rest) = line.strip_prefix("* model file: Base: ") {
        // The comma is found in the text as is and cut from the trimmed
        // text.
        if let Some(k) = rest.chars().position(|c| c == ',') {
            let name: String = rest.trim().chars().take(k).collect();
            let name = name.trim();
            if let Some(slash) = name.rfind('/') {
                return space(&name[slash + 1..]);
            }
        }
        return false;
    }
    if let Some(rest) = line.strip_prefix("* model file: ") {
        let name = rest.trim();
        if let Some(slash) = name.rfind('/') {
            return space(&name[slash + 1..]);
        }
    }
    false
}

/// A digital source line with only the file name of its input file.
fn local_input_file(line: &str) -> String {
    let lower = line.to_ascii_lowercase();
    let key = "input_file=\"";
    let first = lower.find(key);
    let count = lower.matches(key).count();
    let (Some(at), 1) = (first, count) else {
        return line.to_string();
    };
    let before = &line[..at];
    let after = &line[at + key.len()..];
    let mut parts = after.split('"');
    let path = parts.next().unwrap_or("");
    let rest: Vec<&str> = parts.collect();
    format!("{before}{key}{}\"{}", file_name(path), rest.join("\""))
}

/// Makes the simulator's netlist from an exported netlist. `results_file`
/// is the file name the results are written to; `temporary_folder` tells
/// whether the run works in a temporary folder. `None` for an unknown
/// analysis.
pub fn final_netlist(
    netlist: &str,
    settings: &SimSettings,
    results_file: &str,
    temporary_folder: bool,
) -> Option<FinalNet> {
    let analysis_text = settings.analysis_line()?;
    let analysis = settings.analysis.as_str();
    let mut out = String::new();
    let mut initial_condition = false;
    let mut has_space = false;
    let mut analysis_line = String::new();
    for line in netlist.lines() {
        let comment = line.is_empty() || line.starts_with('*');
        if !comment {
            let written = if starts_ci(line, ".print ") {
                control_block(line, analysis, &mut analysis_line, results_file).unwrap_or_default()
            } else if starts_ci(line, ".TEMP=") {
                format!(".TEMP={}\n", settings.temperature)
            } else if starts_ci(line, ".model")
                && find_ci(line, "d_source", 0).is_some()
                && temporary_folder
            {
                local_input_file(line)
            } else {
                line.to_string()
            };
            out.push_str(&written);
            out.push('\n');
            if written.contains("IC=") {
                initial_condition = true;
            }
            continue;
        }
        out.push_str(line);
        out.push('\n');
        if line.contains("--------- simulation ---------") {
            analysis_line = analysis_text.clone();
            if analysis.eq_ignore_ascii_case("TRAN") && initial_condition {
                analysis_line.push_str(" UIC ");
            }
            if analysis.eq_ignore_ascii_case("OP") {
                out.push_str(&format!(
                    ".control\nset filetype=ascii\nOP\nwrite {results_file}\n.endc\n"
                ));
            }
        } else if find_ci(line, "--------- .OPTIONS ---------", 0).is_some() {
            out.push_str(&settings.options_line());
            out.push_str("\n\n");
        } else if model_file_has_space(line) {
            has_space = true;
        }
    }
    let (text, digital_nodes) = bridge_digital_probes(&out);
    Some(FinalNet {
        text,
        runnable: !has_space,
        digital_nodes,
    })
}

/// The bridge subcircuit.
fn bridge_subcircuit(name: &str) -> String {
    format!(
        "**********************\n* SPICE Model File\n**********************\n.SUBCKT {name} D A\n\
         abridge [D] [A] dac_buff\n .model dac_buff dac_bridge(out_low = 0.3 out_high = 2.5)\n.ENDS \
         {name}\n\n"
    )
}

/// The probe words of the `write` line, or `None` when the netlist has no
/// `write` line or no transient analysis line.
fn write_words(lines: &[&str], write: &Pattern) -> Option<Vec<String>> {
    let w = write.index_in(lines)?;
    Some(
        lines[w]
            .split(' ')
            .filter(|s| !s.is_empty())
            .map(str::to_string)
            .collect(),
    )
}

/// Adds analog copies of the digital nodes probed in a transient analysis.
fn bridge_digital_probes(text: &str) -> (String, Vec<(String, String)>) {
    let write = Pattern::new(r"^write[\s]+[\w.]+.*").expect("valid pattern");
    let tran = Pattern::new(r"^TRAN[\s]+.*").expect("valid pattern");
    let digital = Pattern::new(r"^DIG\(.*").expect("valid pattern");
    let mut text = text.to_string();
    let mut nodes = Vec::new();
    let lines: Vec<&str> = text.split('\n').collect();
    if write.index_in(&lines).is_none() || tran.index_in(&lines).is_none() {
        return (text, nodes);
    }
    let mut words = write_words(&lines, &write).unwrap_or_default();
    let mut bridged = false;
    while let Some(i) = digital.index_in(&words) {
        let word = &words[i];
        let net: String = word.chars().skip(4).collect();
        let net: String = {
            let mut c: Vec<char> = net.chars().collect();
            c.pop();
            c.into_iter().collect()
        };
        bridged = true;
        let Some(models) = text.find("* --------- models ---------") else {
            break;
        };
        let lines: Vec<String> = text.split('\n').map(str::to_string).collect();
        let mut k = 1;
        while Pattern::new(&format!("^X_D{k}[\\s]{{1}}.*"))
            .expect("valid pattern")
            .index_in(&lines)
            .is_some()
        {
            k += 1;
        }
        let instance = format!("X_D{k}");
        let mut suffix = " ".to_string();
        let mut j = 1;
        // The net name goes into the pattern as it is.
        while Pattern::new(&format!(" DIG_{net}{suffix}"))
            .map(|p| p.index_in(&lines).is_some())
            .unwrap_or(false)
        {
            suffix = format!("{j} ");
            j += 1;
        }
        let analog = format!("DIG_{net}{suffix}").trim().to_string();
        text = format!(
            "{}{instance} {net} {analog} {BRIDGE_PLACEHOLDER}\n{}",
            &text[..models],
            &text[models..]
        );
        nodes.push((net.to_lowercase(), analog.to_lowercase()));
        let replaced: Vec<String> = text
            .split('\n')
            .map(|l| l.replace(&format!(" DIG({net})"), &format!(" V({analog})")))
            .collect();
        text = replaced.join("\n");
        let lines: Vec<&str> = text.split('\n').collect();
        words = write_words(&lines, &write).unwrap_or_default();
    }
    if bridged {
        let mut name = "DTOAB".to_string();
        let mut k = 1;
        while text.contains(&format!(".SUBCKT {name} D A")) {
            k += 1;
            name = format!("DTOAB{k}");
        }
        if let Some(s) = text.find("* --------- simulation ---------") {
            text.insert_str(s, &bridge_subcircuit(&name));
        }
        text = text.replace(BRIDGE_PLACEHOLDER, &name);
    }
    (text, nodes)
}

#[cfg(test)]
mod tests {
    use super::*;

    const EXPORTED: &str = "* SpiceNetList\n* \n* Exported from sp_rc.sch at 12/23/2026 5:56 PM\n\
* \n* PROGRAM\n* \n.TEMP=25.0\n* --------- .OPTIONS ---------\n* --------- .PARAMS ---------\n\n\
* --------- devices ---------\nV_V1 IN 0 SIN(0 1 1k) AC 1 \nR_R1 IN OUT 1k \nR_R2 N_1 0 2.2k \n\
C_C1 OUT N_1 100n IC=0.5 \n\n* --------- simulation ---------\n\
.print DC V(IN) V(OUT) I(V_V1)\n.print AC V(IN) V(OUT) I(V_V1)\n.print TRAN V(IN) V(OUT) I(V_V1)\n\
.END\n\n\n\n\n\n\n\n\n\n\n";

    fn settings(analysis: &str) -> SimSettings {
        let mut s = SimSettings {
            analysis: analysis.into(),
            tran_start: "0".into(),
            tran_end: "5m".into(),
            ac_start: "1".into(),
            ac_end: "1Meg".into(),
            dc_source: "V_V1".into(),
            dc_start: "0".into(),
            dc_end: "5".into(),
            ..SimSettings::default()
        };
        s.validate(true).unwrap();
        s
    }

    #[test]
    fn transient_netlist_as_the_simulator_gets_it() {
        let f = final_netlist(EXPORTED, &settings("TRAN"), "circuit.sch.sim", true).unwrap();
        let expected = "* SpiceNetList\n* \n* Exported from sp_rc.sch at 12/23/2026 5:56 PM\n\
* \n* PROGRAM\n* \n.TEMP=25.0\n\n* --------- .OPTIONS ---------\n\
.OPTIONS ABSTOL=1e-12 GMIN=1e-12 PIVREL=1e-3 ITL1=100 ITL2=50 PIVTOL=1e-13 RELTOL=1e-3 \
VNTOL=1e-6 CHGTOL=1e-15 ITL4=10 METHOD=TRAP SRCSTEPS=0 TRTOL=7 NODE\n\n\
* --------- .PARAMS ---------\n\n* --------- devices ---------\nV_V1 IN 0 SIN(0 1 1k) AC 1 \n\
R_R1 IN OUT 1k \nR_R2 N_1 0 2.2k \nC_C1 OUT N_1 100n IC=0.5 \n\n\
* --------- simulation ---------\n\n\n.control\nset filetype=ascii\n\
TRAN 1e-05 0.005 0 1e-05  UIC \nwrite circuit.sch.sim V(IN) V(OUT) I(V_V1)\n.endc\n\n\
.END\n\n\n\n\n\n\n\n\n\n\n";
        assert_eq!(f.text, expected);
        assert!(f.runnable);
    }

    #[test]
    fn operating_point_and_sweeps() {
        let f = final_netlist(EXPORTED, &settings("OP"), "circuit.sch.sim", true).unwrap();
        assert!(f.text.contains(
            "* --------- simulation ---------\n.control\nset filetype=ascii\nOP\n\
             write circuit.sch.sim\n.endc\n\n\n\n.END\n"
        ));
        let f = final_netlist(EXPORTED, &settings("AC"), "circuit.sch.sim", true).unwrap();
        assert!(
            f.text
                .contains("\nAC Dec 500 1 1e+06 \nwrite circuit.sch.sim V(IN)")
        );
        let f = final_netlist(EXPORTED, &settings("DC"), "circuit.sch.sim", true).unwrap();
        assert!(f.text.contains("\nDC V_V1 0 5 0.01 \nwrite"));
    }

    #[test]
    fn probe_kinds() {
        let net = EXPORTED.replace(
            ".print AC V(IN) V(OUT) I(V_V1)",
            ".print AC V(IN) VP(OUT) DIG(D1)",
        );
        let f = final_netlist(&net, &settings("AC"), "r.sim", true).unwrap();
        assert!(f.text.contains("write r.sim V(IN) CPH(V(OUT))\n"));
        let net = EXPORTED
            .replace(
                ".print TRAN V(IN) V(OUT) I(V_V1)",
                ".print TRAN V(IN) Vp(OUT) DIG(D1)",
            )
            .replace(
                "\n* --------- simulation",
                "\n* --------- models ---------\n\n* --------- simulation",
            );
        let f = final_netlist(&net, &settings("TRAN"), "r.sim", true).unwrap();
        assert!(f.text.contains("write r.sim V(IN)  V(DIG_D1)\n"));
        assert_eq!(
            f.digital_nodes,
            vec![("d1".to_string(), "dig_d1".to_string())]
        );
    }

    #[test]
    fn digital_bridge() {
        let net = EXPORTED
            .replace(
                ".print TRAN V(IN) V(OUT) I(V_V1)",
                ".print TRAN V(IN) DIG(D1)",
            )
            .replace(
                "\n* --------- simulation",
                "\n* --------- models ---------\n.model x d_and\n\n* --------- simulation",
            );
        let f = final_netlist(&net, &settings("TRAN"), "r.sim", true).unwrap();
        assert!(
            f.text
                .contains("\nX_D1 D1 DIG_D1 DTOAB\n* --------- models ---------\n")
        );
        assert!(f.text.contains(
            "**********************\n* SPICE Model File\n**********************\n\
             .SUBCKT DTOAB D A\nabridge [D] [A] dac_buff\n .model dac_buff \
             dac_bridge(out_low = 0.3 out_high = 2.5)\n.ENDS DTOAB\n\n\
             * --------- simulation ---------"
        ));
    }

    #[test]
    fn digital_sources_and_model_files() {
        let net = EXPORTED.replace(
            "C_C1 OUT N_1 100n IC=0.5 \n",
            "C_C1 OUT N_1 100n \n.model SRC d_source(input_file=\"/data/sources/s1.txt\" rows=2)\n\
             * model file: /lib/my model.mdl\n",
        );
        let f = final_netlist(&net, &settings("TRAN"), "r.sim", true).unwrap();
        assert!(
            f.text
                .contains(".model SRC d_source(input_file=\"s1.txt\" rows=2)\n")
        );
        assert!(!f.runnable);
        assert!(f.text.contains("TRAN 1e-05 0.005 0 1e-05 \n"));
        let f = final_netlist(&net, &settings("TRAN"), "r.sim", false).unwrap();
        assert!(f.text.contains("input_file=\"/data/sources/s1.txt\""));
    }
}
