//! Checks a SPICE netlist before it is simulated: the `.END` line, a ground
//! node, every element line against the element rules, balanced subcircuit
//! definitions and a definition for every subcircuit instance.
//!
//! Element lines are recognised by their first letter. A line is accepted
//! when it has more fields than a rule of its letter asks for and the rule's
//! pattern is found in the text after the element name. Lines inside a
//! `.control` block, comments, continuation lines and the dot commands of
//! [`SKIPPED_PREFIXES`] are not checked; the first line (the title) is never
//! checked.

use super::pattern::Pattern;

/// One element rule.
#[derive(Clone, Copy, Debug)]
pub struct Rule {
    /// First letter of the element name.
    pub letter: char,
    /// Element type.
    pub name: &'static str,
    /// Unit of the element's value.
    pub unit: &'static str,
    /// Fields after the element name the line needs (it must have more).
    pub fields: usize,
    /// Fewest pins.
    pub min_pins: u32,
    /// Most pins (`u32::MAX`: any number).
    pub max_pins: u32,
    /// Pin names.
    pub pins: &'static [&'static str],
    /// Pattern searched for in the text after the element name.
    pub pattern: &'static str,
}

/// Line starts (ignoring case) that are not element lines.
pub const SKIPPED_PREFIXES: [&str; 18] = [
    "+", "*", ".SUBCKT", ".ENDS", ".MODEL", ".NODESET", ".IC", ".OP", ".PRINT", ".TEMP", ".DC",
    ".AC", ".TRAN", ".END", ".SAVE", ".PARAM", ".CONTROL", ".ENDC",
];

/// The element rules, in the order they are tried for each letter.
pub const RULES: &[Rule] = &[
    Rule {
        letter: 'A',
        name: "CodeModel",
        unit: "",
        fields: 2,
        min_pins: 1,
        max_pins: u32::MAX,
        pins: &["N1", "<N2, N3 ...>"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+(?!([\s]+([\w\+\-\.\{\}]+){1})*$)*[\s]*[\w\+\-\.\{\}]+"#,
    },
    Rule {
        letter: 'R',
        name: "Resistor",
        unit: "ohm",
        fields: 3,
        min_pins: 2,
        max_pins: 2,
        pins: &["N1", "N2"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+"#,
    },
    Rule {
        letter: 'R',
        name: "Semiconductor Resistor",
        unit: "ohm",
        fields: 3,
        min_pins: 2,
        max_pins: 2,
        pins: &["N1", "N2"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+([\s]*[\w\+\-\.\{\}]+|[\s]*[\w\+\-\.\{\}]+([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+){1}){1}([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*){1}"#,
    },
    Rule {
        letter: 'C',
        name: "Capacitor",
        unit: "farad [F]",
        fields: 3,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*"#,
    },
    Rule {
        letter: 'C',
        name: "Semiconductor Capacitor",
        unit: "farad [F]",
        fields: 3,
        min_pins: 2,
        max_pins: 2,
        pins: &["N1", "N2"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+([\s]*[\w\+\-\.\{\}]+|[\s]*[\w\+\-\.\{\}]+([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+){1}){1}([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*){1}"#,
    },
    Rule {
        letter: 'L',
        name: "Inductor",
        unit: "henry [H]",
        fields: 3,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*"#,
    },
    Rule {
        letter: 'K',
        name: "Coupled Inductors",
        unit: "",
        fields: 3,
        min_pins: 4,
        max_pins: 4,
        pins: &["LYYYYYYY", "LZZZZZZZ"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+"#,
    },
    Rule {
        letter: 'X',
        name: "Subcircuit",
        unit: "",
        fields: 2,
        min_pins: 1,
        max_pins: u32::MAX,
        pins: &["N1", "<N2, N3 ...>"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+(?!([\s]+([\w\+\-\.\{\}]+){1})*$)*[\s]*[\w\+\-\.\{\}]+([\s]*PARAMS:)*([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*"#,
    },
    Rule {
        letter: 'S',
        name: "Voltage-Controlled Switch",
        unit: "",
        fields: 5,
        min_pins: 4,
        max_pins: 4,
        pins: &["N+", "N-", "NC+", "NC-"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){4}[\s]*[\w\+\-\.\{\}]+([\s]*[\w\+\-\.\{\}]+)*([\s]*[\w\+\-\.\{\}]+)*"#,
    },
    Rule {
        letter: 'W',
        name: "Current-Controlled Switch",
        unit: "",
        fields: 4,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){4}([\s]*[\w\+\-\.\{\}]+)*([\s]*[\w\+\-\.\{\}]+)*"#,
    },
    Rule {
        letter: 'V',
        name: "Independent Voltage Source",
        unit: "volt [V]",
        fields: 2,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+(([\s]*DC )*[\s]*([\s]*[\w\+\-\.\{\}]+)*(([\s]+PULSE[\s]*\(([\s]*[\w\+\-\.\{\}]+[\s]*){7}[\s]*\)){1}|([\s]+SIN[\s]*\(([\s]*[\w\+\-\.\{\}]+[\s]*){5}[\s]*\)){1}|([\s]+EXP[\s]*\(([\s]*[\w\+\-\.\{\}]+[\s]*){6}[\s]*\)){1}|([\s]+PWL[\s]*\((([\s]*[\w\+\-\.\{\}]+[\s]*){2})+[\s]*\)){1}|([\s]+SFFM[\s]*\(([\s]*[\w\+\-\.\{\}]+[\s]*){5}[\s]*\)){1})*)*(([\s]*AC ){1}[\s]*([\s]*[\w\+\-\.\{\}]+)*([\s]*[\w\+\-\.\{\}]+)*)*"#,
    },
    Rule {
        letter: 'I',
        name: "Independent Current Source",
        unit: "ampere [A]",
        fields: 2,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+(([\s]*DC )*[\s]*([\s]*[\w\+\-\.\{\}]+)*(([\s]+PULSE[\s]*\(([\s]*[\w\+\-\.\{\}]+[\s]*){7}[\s]*\)){1}|([\s]+SIN[\s]*\(([\s]*[\w\+\-\.\{\}]+[\s]*){5}[\s]*\)){1}|([\s]+EXP[\s]*\(([\s]*[\w\+\-\.\{\}]+[\s]*){6}[\s]*\)){1}|([\s]+PWL[\s]*\((([\s]*[\w\+\-\.\{\}]+[\s]*){2})+[\s]*\)){1}|([\s]+SFFM[\s]*\(([\s]*[\w\+\-\.\{\}]+[\s]*){5}[\s]*\)){1})*)*(([\s]*AC ){1}[\s]*([\s]*[\w\+\-\.\{\}]+)*([\s]*[\w\+\-\.\{\}]+)*)*"#,
    },
    Rule {
        letter: 'G',
        name: "Voltage-Controlled Current Source",
        unit: "ampere / volt",
        fields: 3,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){2}[\s]*([\w\+\-\.\{\}]+|(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*|[\s]*(TABLE){1}[\s]*[{]{1}.*[}]{1}[\s]*[=]{1}[\s]*([\(]{1}[\w\+\-\.\{\}]+[,]{1}[\w\+\-\.\{\}]+.*[\)]{1}[\s]*)+)+"#,
    },
    Rule {
        letter: 'E',
        name: "Voltage-Controlled Voltage Source",
        unit: "volt / volt",
        fields: 3,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){2}[\s]*([\w\+\-\.\{\}]+|(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*|[\s]*(TABLE){1}[\s]*[{]{1}.*[}]{1}[\s]*[=]{1}[\s]*([\(]{1}[\w\+\-\.\{\}]+[,]{1}[\w\+\-\.\{\}]+.*[\)]{1}[\s]*)+)+"#,
    },
    Rule {
        letter: 'F',
        name: "Current-Controlled Current Source",
        unit: "ampere / ampere",
        fields: 4,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){3}[\s]*([\w\+\-\.\{\}]+|(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*|[\s]*(TABLE){1}[\s]*[{]{1}.*[}]{1}[\s]*[=]{1}[\s]*([\(]{1}[\w\+\-\.\{\}]+[,]{1}[\w\+\-\.\{\}]+.*[\)]{1}[\s]*)+)+"#,
    },
    Rule {
        letter: 'H',
        name: "Current-Controlled Voltage Source",
        unit: "volt / ampere",
        fields: 4,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){3}[\s]*([\w\+\-\.\{\}]+|(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*|[\s]*(TABLE){1}[\s]*[{]{1}.*[}]{1}[\s]*[=]{1}[\s]*([\(]{1}[\w\+\-\.\{\}]+[,]{1}[\w\+\-\.\{\}]+.*[\)]{1}[\s]*)+)+"#,
    },
    Rule {
        letter: 'B',
        name: "Arbitrary Source",
        unit: "",
        fields: 3,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*"#,
    },
    Rule {
        letter: 'T',
        name: "Lossless Transmission Line",
        unit: "",
        fields: 5,
        min_pins: 4,
        max_pins: 4,
        pins: &["N1", "N2", "N3", "N4"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){4}([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+){1}){1}([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*([\s]+(([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+){1}){1}([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*){1})*([\s]+(IC[\s]*[=]{1}[\s]*[\s]*[\w\+\-\.\{\}]+[\s]*[,]{1}[\s]*[\s]*[\w\+\-\.\{\}]+[\s]*[,]{1}[\s]*[\s]*[\w\+\-\.\{\}]+[\s]*[,]{1}[\s]*[\s]*[\w\+\-\.\{\}]+){1})*"#,
    },
    Rule {
        letter: 'O',
        name: "Lossy Transmission Line",
        unit: "",
        fields: 5,
        min_pins: 4,
        max_pins: 4,
        pins: &["N1", "N2", "N3", "N4"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){4}[\s]*[\w\+\-\.\{\}]+"#,
    },
    Rule {
        letter: 'U',
        name: "Uniform Distributed RC Line",
        unit: "",
        fields: 5,
        min_pins: 3,
        max_pins: 3,
        pins: &["N1", "N2", "N3"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){4}([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+){1}){1}([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*"#,
    },
    Rule {
        letter: 'D',
        name: "Diode",
        unit: "",
        fields: 3,
        min_pins: 2,
        max_pins: 2,
        pins: &["N+", "N-"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+([\s]*[\w\+\-\.\{\}]+)*([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*([\s]*[\w\+\-\.\{\}]+)*"#,
    },
    Rule {
        letter: 'Q',
        name: "Bipolar Junction Transistor",
        unit: "",
        fields: 4,
        min_pins: 3,
        max_pins: 4,
        pins: &["NC", "NB", "NE", "NS"],
        pattern: r#"[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+[\s]*[\w\+\-\.\{\}]+([\s]*[\w\+\-\.\{\}]+)*[\s]*[\w\+\-\.\{\}]+([\s]*[\w\+\-\.\{\}]+)*([\s]+(IC[\s]*[=]{1}[\s]*[\s]*[\w\+\-\.\{\}]+[\s]*[,]{1}[\s]*[\s]*[\w\+\-\.\{\}]+){1})*([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*"#,
    },
    Rule {
        letter: 'J',
        name: "Junction Field-Effect Transistor",
        unit: "",
        fields: 4,
        min_pins: 3,
        max_pins: 3,
        pins: &["ND", "NG", "NS"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){4}([\s]*[\w\+\-\.\{\}]+)*([\s]+(IC[\s]*[=]{1}[\s]*[\s]*[\w\+\-\.\{\}]+[\s]*[,]{1}[\s]*[\s]*[\w\+\-\.\{\}]+){1})*([\s]*[\w\+\-\.\{\}]+)*"#,
    },
    Rule {
        letter: 'M',
        name: "MOSFET",
        unit: "",
        fields: 5,
        min_pins: 3,
        max_pins: 4,
        pins: &["ND", "NG", "NS", "NB"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){4}[\s]*[\w\+\-\.\{\}]+([\s]*(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+)*)*([\s]*[\w\+\-\.\{\}]+)*([\s]+(IC[\s]*[=]{1}[\s]*[\s]*[\w\+\-\.\{\}]+[\s]*[,]{1}[\s]*[\s]*[\w\+\-\.\{\}]+[\s]*[,]{1}[\s]*[\s]*[\w\+\-\.\{\}]+){1})*([\s]*[\s]*)*"#,
    },
    Rule {
        letter: 'Z',
        name: "MESFET",
        unit: "",
        fields: 4,
        min_pins: 3,
        max_pins: 3,
        pins: &["ND", "NG", "NS"],
        pattern: r#"([\s]*[\w\+\-\.\{\}]+){4}([\s]*[\w\+\-\.\{\}]+)*([\s]*[\w\+\-\.\{\}]+)*([\s]+(IC[\s]*[=]{1}[\s]*[\s]*[\w\+\-\.\{\}]+[\s]*[,]{1}[\s]*[\s]*[\w\+\-\.\{\}]+){1})*"#,
    },
];

/// Parameter assignments after a subcircuit name (`name=value …`).
const PARAMETER_PATTERN: &str = r"(([\w\+\-\.\{\}]+){1}[=]{1}[\w\s{}\(\)\+\-\*\/,']+){1}";

/// The rules for an element letter.
pub fn rules_for(letter: char) -> impl Iterator<Item = &'static Rule> {
    RULES.iter().filter(move |r| r.letter == letter)
}

fn words(s: &str) -> Vec<&str> {
    s.split(' ').filter(|w| !w.is_empty()).collect()
}

fn starts_with_ci(s: &str, prefix: &str) -> bool {
    s.len() >= prefix.len()
        && s.is_char_boundary(prefix.len())
        && s[..prefix.len()].eq_ignore_ascii_case(prefix)
}

fn contains_ci(s: &str, needle: &str) -> bool {
    s.to_lowercase().contains(&needle.to_lowercase())
}

/// The subcircuit an `X` line instantiates: its last field before any
/// `PARAMS:` and parameter assignments.
fn subcircuit_name(line: &str, parameters: &Pattern) -> Option<String> {
    let mut s = line.to_string();
    if let Some(k) = s.to_lowercase().rfind("params:") {
        s.truncate(k);
    }
    let mut s = s.trim().to_string();
    if let Some(at) = parameters.find(&s) {
        s = s.chars().take(at).collect();
    }
    let s = s.trim();
    let last = words(s).last().map(|w| w.trim().to_string())?;
    (!last.is_empty()).then_some(last)
}

/// Checks a netlist. `need_end` asks for the `.END` line and a ground node;
/// `has_ground` tells whether the netlist written last reached a ground
/// part or a digital part. Returns the messages of the failed checks.
pub fn verify(text: &str, need_end: bool, has_ground: bool) -> Result<(), Vec<String>> {
    if need_end && !has_ground {
        return Err(vec!["No ground node in netlist.".into()]);
    }
    let text = text
        .replace("\n+", " ")
        .replace('\t', " ")
        .replace(" =", "=")
        .replace("= ", "=")
        .replace("  ", " ");
    if need_end && !contains_ci(&text, "\n.END\n") {
        return Err(vec![".END line missing in netlist".into()]);
    }
    let lines: Vec<&str> = text.split('\n').collect();
    if lines.len() < 3 {
        return Err(vec![
            "Netlist does not contain enough information to simulate.  If this \
             was entered manually, check that the netlist is correct, or consider \
             re-generating a new netlist from the configuration tab."
                .into(),
        ]);
    }
    let parameters = Pattern::new(PARAMETER_PATTERN).expect("valid pattern");
    let mut subcircuits: Vec<String> = Vec::new();
    let mut joined = String::new();
    let mut control = false;
    for (index, raw) in lines.iter().enumerate() {
        let number = index + 1;
        let line = raw.trim();
        if line.is_empty() || number < 2 {
            continue;
        }
        let skipped = SKIPPED_PREFIXES.iter().any(|p| starts_with_ci(line, p));
        if starts_with_ci(line, ".CONTROL") {
            control = true;
        } else if starts_with_ci(line, ".ENDC") {
            control = false;
        }
        if !skipped && !control {
            check_element(line, number, &parameters, &mut subcircuits)?;
        }
        if let Some(rest) = line.strip_prefix('+') {
            joined.push_str(rest);
            joined.push('\n');
        } else if !line.starts_with('*') {
            joined.push_str(line);
            joined.push('\n');
        }
    }
    let joined = joined.replace(['\n', '\r', '\t'], " ").replace("  ", " ");
    let mut errors = Vec::new();
    let mut depth: i32 = 0;
    let mut negative = false;
    for w in words(&joined) {
        if contains_ci(w, ".SUBCKT") {
            depth += 1;
        }
        if contains_ci(w, ".ENDS") {
            depth -= 1;
        }
        if depth < 0 {
            negative = true;
        }
    }
    if negative || depth != 0 {
        errors.push(format!(
            "Invalid SUBCKT stack in netlist [{} {}].",
            if negative { "N" } else { "" },
            depth
        ));
    }
    for name in &subcircuits {
        if !contains_ci(&joined, &format!(".SUBCKT {name}")) {
            errors.push(format!("Missing SUBCKT: '{name}"));
            break;
        }
    }
    if errors.is_empty() {
        Ok(())
    } else {
        Err(errors)
    }
}

/// Checks one element line against the rules of its letter.
fn check_element(
    line: &str,
    number: usize,
    parameters: &Pattern,
    subcircuits: &mut Vec<String>,
) -> Result<(), Vec<String>> {
    let letter = line
        .chars()
        .next()
        .map(|c| c.to_uppercase().next().unwrap_or(c))
        .unwrap_or(' ');
    let mut rules = rules_for(letter).peekable();
    if rules.peek().is_none() {
        return Err(vec![format!("Invalid line in netlist: '{line}'")]);
    }
    if letter == 'X'
        && let Some(name) = subcircuit_name(line, parameters)
    {
        subcircuits.push(name);
    }
    let fields = words(line).len();
    let rest = line.split_once(' ').map(|(_, r)| r).unwrap_or(line);
    let mut element_type = "";
    for rule in rules {
        element_type = rule.name;
        if rule.fields < fields {
            let p = Pattern::new(rule.pattern).expect("valid rule pattern");
            if p.find(rest).is_some() {
                return Ok(());
            }
        }
    }
    Err(vec![format!(
        "Netlist line {number} cannot be simulated.\nApply valid model and/or check value and \
         connections. \nElement type: {element_type}\nInvalid Line: {line}\n"
    )])
}

#[cfg(test)]
mod tests {
    use super::*;

    const RC: &str = "* SpiceNetList\n* \n.TEMP=25.0\n* --------- .OPTIONS ---------\n\
* --------- .PARAMS ---------\n\n* --------- devices ---------\nV_V1 IN 0 SIN(0 1 1k) AC 1 \n\
R_R1 IN OUT 1k \nR_R2 N_1 0 2.2k \nC_C1 OUT N_1 100n IC=0.5 \n\n\
* --------- simulation ---------\n.print DC V(IN) V(OUT) I(V_V1)\n.END\n\n";

    #[test]
    fn every_rule_compiles() {
        for r in RULES {
            assert!(Pattern::new(r.pattern).is_ok(), "{}", r.name);
        }
        assert_eq!(RULES.len(), 25);
    }

    #[test]
    fn accepts_a_simple_circuit() {
        assert_eq!(verify(RC, true, true), Ok(()));
    }

    #[test]
    fn needs_ground_and_end() {
        assert_eq!(
            verify(RC, true, false),
            Err(vec!["No ground node in netlist.".to_string()])
        );
        let no_end = RC.replace(".END\n", "");
        assert_eq!(
            verify(&no_end, true, true),
            Err(vec![".END line missing in netlist".to_string()])
        );
        assert_eq!(verify(&no_end, false, false), Ok(()));
    }

    #[test]
    fn rejects_bad_element_lines() {
        let bad = RC.replace("R_R2 N_1 0 2.2k ", "R_R2 N_1 0");
        let err = verify(&bad, true, true).unwrap_err();
        assert_eq!(
            err[0],
            "Netlist line 10 cannot be simulated.\nApply valid model and/or check value and \
             connections. \nElement type: Semiconductor Resistor\nInvalid Line: R_R2 N_1 0\n"
        );
        let unknown = RC.replace("R_R2 N_1 0 2.2k ", "Y_1 A B");
        assert_eq!(
            verify(&unknown, true, true).unwrap_err(),
            vec!["Invalid line in netlist: 'Y_1 A B'".to_string()]
        );
    }

    #[test]
    fn checks_subcircuits() {
        let x = RC.replace("R_R2 N_1 0 2.2k ", "X_U1 N_1 0 OPAMP PARAMS: GAIN=2");
        assert_eq!(
            verify(&x, true, true).unwrap_err(),
            vec!["Missing SUBCKT: 'OPAMP".to_string()]
        );
        let defined = x.replace(
            ".END\n",
            ".SUBCKT OPAMP A B\nR1 A B 1k\n.ENDS OPAMP\n.END\n",
        );
        assert_eq!(verify(&defined, true, true), Ok(()));
        let open = x.replace(".END\n", ".SUBCKT OPAMP A B\n.END\n");
        assert_eq!(
            verify(&open, true, true).unwrap_err(),
            vec!["Invalid SUBCKT stack in netlist [ 1].".to_string()]
        );
    }

    #[test]
    fn control_blocks_are_not_checked() {
        let c = RC.replace(
            ".print DC V(IN) V(OUT) I(V_V1)\n",
            ".control\nset filetype=ascii\nTRAN 1e-05 0.005\nwrite a.sim V(IN)\n.endc\n",
        );
        assert_eq!(verify(&c, true, true), Ok(()));
    }
}
