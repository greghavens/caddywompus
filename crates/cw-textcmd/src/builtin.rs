//! The `TextCommands` subject area: the commands that manage the processor itself.
//!
//! * `TextCommands.Hide <area>` hides every area whose name equals the parameter (any case).
//! * `TextCommands.Show [/All] [<area>]` shows one area, or every area with `/All`.
//! * `TextCommands.Timing [/On] [/Off]` reports or switches the display of elapsed times.
//! * `TextCommands.Run <file>` replays a transcript file through the installed replayer.
//! * `TextCommands.List [/Hidden] [/regex] [<filter>]` lists the available commands with
//!   their help texts, area by area (see [`list`]).
//!
//! Only `TextCommands.Run` can be run from outside the palette.

use std::rc::{Rc, Weak};

use crate::{CommandResult, CommandSpec, Parameters, TextCommandProcessor};

/// The column the help texts of `TextCommands.List` start at, counted from the full name.
const LIST_NAME_COLUMN: usize = 48;

/// Adds the `TextCommands` area and its commands to `processor`.
pub fn register(processor: &Rc<TextCommandProcessor>) {
    processor.register_area(
        "TextCommands",
        false,
        "Commands for controlling text commands",
    );
    let weak = Rc::downgrade(processor);
    add(
        processor,
        CommandSpec::new(
            "TextCommands",
            "Hide",
            "<SubjectArea> Hides a subject area, so it is not listed and does not appear in \
             autocompletion",
        )
        .access(false, false),
        &weak,
        hide,
    );
    add(
        processor,
        CommandSpec::new(
            "TextCommands",
            "List",
            "[/Hidden] [/regex] [<partial module>.<partial func> | <partial of module or func> \
             | <regex (no case)>] Provides a listing of some or all the text commands",
        )
        .access(false, false),
        &weak,
        list,
    );
    add(
        processor,
        CommandSpec::new(
            "TextCommands",
            "Run",
            "<FileName> Runs the commands in a file (like a DOS batch file)",
        ),
        &weak,
        run,
    );
    add(
        processor,
        CommandSpec::new(
            "TextCommands",
            "Show",
            "[/All] [<SubjectArea>] Makes one or all subject areas non hidden, so it is listed \
             and appears in autocompletion",
        )
        .access(false, false),
        &weak,
        show,
    );
    add(
        processor,
        CommandSpec::new(
            "TextCommands",
            "Timing",
            "[/On] [/Off] Shows whether timing is on or off, or switches it on or off",
        )
        .access(false, false),
        &weak,
        timing,
    );
}

fn add(
    processor: &TextCommandProcessor,
    spec: CommandSpec,
    weak: &Weak<TextCommandProcessor>,
    body: fn(&TextCommandProcessor, &Parameters) -> CommandResult,
) {
    let weak = weak.clone();
    processor.register(
        spec,
        Rc::new(move |parameters: &Parameters| match weak.upgrade() {
            Some(processor) => body(&processor, parameters),
            None => CommandResult::failed(""),
        }),
    );
}

fn hide(processor: &TextCommandProcessor, parameters: &Parameters) -> CommandResult {
    let Some(name) = parameters.get(0) else {
        return CommandResult::failed(
            "You need to provide a subject area as a parameter; use ? to get a list of non \
             hidden subject areas",
        );
    };
    if processor.set_area_hidden(name, true) {
        CommandResult::ok("")
    } else {
        CommandResult::failed(
            "No matching subject area was found; use ? to get a list of non hidden subject \
             areas",
        )
    }
}

fn show(processor: &TextCommandProcessor, parameters: &Parameters) -> CommandResult {
    if parameters.has_flag("All") {
        processor.show_all_areas();
        return CommandResult::ok("");
    }
    let Some(name) = parameters.get(0) else {
        return CommandResult::failed(
            "You need to use the /All flag or provide a subject area as a parameter (use ?? to \
             get a list of hidden subject areas)",
        );
    };
    if processor.set_area_hidden(name, false) {
        CommandResult::ok("")
    } else {
        CommandResult::failed(
            "No matching subject area was found (use ?? to get a list of hidden subject areas)",
        )
    }
}

fn timing(processor: &TextCommandProcessor, parameters: &Parameters) -> CommandResult {
    let on = parameters.has_flag("On");
    let off = parameters.has_flag("Off");
    match (on, off) {
        (true, true) => CommandResult::failed("We cant switch timing on and off!"),
        (true, false) => {
            processor.set_display_timing(true);
            CommandResult::ok("Timing is now on")
        }
        (false, true) => {
            processor.set_display_timing(false);
            CommandResult::ok("Timing is now off")
        }
        (false, false) => CommandResult::ok(if processor.display_timing() {
            "Timing is currently on"
        } else {
            "Timing is currently off"
        }),
    }
}

fn run(processor: &TextCommandProcessor, parameters: &Parameters) -> CommandResult {
    let Some(file) = parameters.get(0) else {
        return CommandResult::failed("Need to specify a filename!");
    };
    let replayer = processor.state.borrow().replayer.clone();
    let Some(replayer) = replayer else {
        return CommandResult::failed(format!("Transcripts cannot be replayed: {file}"));
    };
    match replayer(file) {
        Ok(()) => CommandResult::ok(""),
        Err(message) => CommandResult::failed(message),
    }
}

/// What `TextCommands.List` keeps.
enum Filter {
    /// Everything.
    All,
    /// Commands whose lower-cased name, or whose area's lower-cased name, contains the text.
    Either(String),
    /// Areas whose lower-cased name contains the first text, and of them the commands whose
    /// lower-cased name contains the second.
    Split(String, String),
    /// Lines whose lower-cased text the expression finds a match in.
    Regex(regress::Regex),
}

/// `TextCommands.List`.
///
/// The filter parameter is lower-cased. With `/regex` it is a regular expression (ECMAScript
/// syntax) searched in each lower-cased listing line; without the parameter `/regex` fails.
/// Otherwise it is split at `.` (empty pieces between dots dropped): one piece must occur in
/// the command name or the area name, two or more pieces filter the area name by the first
/// and the command name by the second. `/Hidden` adds the hidden areas when the general
/// option to show all commands is on.
///
/// Each area with at least one listed command gives its name and a line break, then for
/// each available command two spaces, the full name, one space, more spaces up to the help
/// column, `- `, the help text and a line break.
pub fn list(processor: &TextCommandProcessor, parameters: &Parameters) -> CommandResult {
    let with_hidden = parameters.has_flag("Hidden") && processor.show_all_commands.get();
    let regex = parameters.has_flag("regex");
    let filter = if parameters.count() == 1 {
        let text = parameters.get(0).unwrap_or_default().to_lowercase();
        if regex {
            match regress::Regex::new(&text) {
                Ok(expression) => Filter::Regex(expression),
                Err(error) => return CommandResult::failed(error.to_string()),
            }
        } else {
            let pieces = split_compressed(&text);
            match pieces.as_slice() {
                [] => Filter::All,
                [one] => Filter::Either(one.clone()),
                [area, command, ..] => Filter::Split(area.clone(), command.clone()),
            }
        }
    } else if regex {
        return CommandResult::failed("Expected regular expression missing");
    } else {
        Filter::All
    };
    let mut out = String::new();
    for area in processor.areas() {
        if area.hidden && !with_hidden {
            continue;
        }
        let area_lower = area.name.to_lowercase();
        if let Filter::Split(area_filter, _) = &filter
            && !area_filter.is_empty()
            && !area_lower.contains(area_filter.as_str())
        {
            continue;
        }
        let mut block = format!("{}\r\n", area.name);
        let mut lines = 0;
        for command in processor.area_commands(&area_lower) {
            if !command.is_available() {
                continue;
            }
            let name_lower = command.spec.name.to_lowercase();
            let keep = match &filter {
                Filter::Either(text) => {
                    name_lower.contains(text.as_str()) || area_lower.contains(text.as_str())
                }
                Filter::Split(_, command_filter) => {
                    command_filter.is_empty() || name_lower.contains(command_filter.as_str())
                }
                Filter::All | Filter::Regex(_) => true,
            };
            if !keep {
                continue;
            }
            let full_name = command.spec.full_name();
            let mut line = format!("  {full_name} ");
            for _ in full_name.chars().count()..LIST_NAME_COLUMN {
                line.push(' ');
            }
            line.push_str("- ");
            line.push_str(&command.spec.help);
            if let Filter::Regex(expression) = &filter
                && expression.find(&line.to_lowercase()).is_none()
            {
                continue;
            }
            block.push_str(&line);
            block.push_str("\r\n");
            lines += 1;
        }
        if lines > 0 {
            out.push_str(&block);
        }
    }
    CommandResult::ok(out)
}

/// Splits `text` at `.`, with runs of dots counting as one; a dot at either end leaves an
/// empty piece there.
fn split_compressed(text: &str) -> Vec<String> {
    let mut pieces: Vec<String> = Vec::new();
    let mut current = String::new();
    let mut after_dot = false;
    for c in text.chars() {
        if c == '.' {
            if !after_dot {
                pieces.push(std::mem::take(&mut current));
            }
            after_dot = true;
        } else {
            current.push(c);
            after_dot = false;
        }
    }
    pieces.push(current);
    if text.is_empty() {
        return Vec::new();
    }
    pieces
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Origin, ResultCode};

    fn processor() -> Rc<TextCommandProcessor> {
        let p = TextCommandProcessor::new();
        register(&p);
        p.register_area("Scripts", false, "Running programs");
        p.register_area("Secret", true, "Hidden things");
        let ok = || Rc::new(|_: &Parameters| CommandResult::ok("done")) as crate::Handler;
        p.register(CommandSpec::new("Scripts", "Stop", "stop it"), ok());
        p.register(CommandSpec::new("Scripts", "StopAll", "stop all"), ok());
        p.register(CommandSpec::new("Secret", "Thing", "hidden thing"), ok());
        p
    }

    #[test]
    fn hide_and_show() {
        let p = processor();
        let r = p.execute("TextCommands.Hide", Origin::Palette);
        assert_eq!(r.code, ResultCode::Failure);
        assert!(r.text.starts_with("You need to provide a subject area"));
        assert_eq!(
            p.execute("TextCommands.Hide nope", Origin::Palette).text,
            "No matching subject area was found; use ? to get a list of non hidden subject areas"
        );
        assert!(
            p.execute("TextCommands.Hide SCRIPTS", Origin::Palette)
                .is_ok()
        );
        assert!(
            p.areas()
                .iter()
                .find(|a| a.name == "Scripts")
                .unwrap()
                .hidden
        );
        assert!(
            p.execute("TextCommands.Show scripts", Origin::Palette)
                .is_ok()
        );
        assert!(
            !p.areas()
                .iter()
                .find(|a| a.name == "Scripts")
                .unwrap()
                .hidden
        );
        assert_eq!(
            p.execute("TextCommands.Show", Origin::Palette).code,
            ResultCode::Failure
        );
        assert!(p.execute("TextCommands.Show /All", Origin::Palette).is_ok());
        assert!(p.areas().iter().all(|a| !a.hidden));
        // Not exported.
        assert_eq!(
            p.execute("TextCommands.Show /All", Origin::External).code,
            ResultCode::Failure
        );
    }

    #[test]
    fn timing_switches() {
        let p = processor();
        assert_eq!(
            p.execute("TextCommands.Timing", Origin::Palette).text,
            "Timing is currently off"
        );
        assert_eq!(
            p.execute("TextCommands.Timing /On /Off", Origin::Palette)
                .text,
            "We cant switch timing on and off!"
        );
        // The switching command is itself timed once timing is on.
        let on = p.execute("TextCommands.Timing /On", Origin::Palette).text;
        assert!(
            on.starts_with("<< ") && on.ends_with(" seconds >>  Timing is now on"),
            "{on}"
        );
        let timed = p.execute("Scripts.Stop", Origin::Palette).text;
        assert!(
            timed.starts_with("<< ") && timed.ends_with(" seconds >>  done"),
            "{timed}"
        );
        let off = p.execute("TextCommands.Timing /Off", Origin::Palette).text;
        assert_eq!(off, "Timing is now off");
    }

    #[test]
    fn run_needs_a_file_and_a_replayer() {
        let p = processor();
        assert_eq!(
            p.execute("TextCommands.Run", Origin::Palette).text,
            "Need to specify a filename!"
        );
        p.set_transcript_replayer(Some(Rc::new(|file: &str| {
            if file == "good" {
                Ok(())
            } else {
                Err(format!("cannot read {file}"))
            }
        })));
        assert!(p.execute("TextCommands.Run good", Origin::External).is_ok());
        assert_eq!(
            p.execute("TextCommands.Run bad", Origin::External).text,
            "cannot read bad"
        );
    }

    #[test]
    fn listing() {
        let p = processor();
        let pad = |name: &str| " ".repeat(1 + LIST_NAME_COLUMN - name.len());
        let all = p.execute("TextCommands.List Scripts", Origin::Palette).text;
        assert_eq!(
            all,
            format!(
                "Scripts\r\n  Scripts.Stop{}- stop it\r\n  Scripts.StopAll{}- stop all\r\n",
                pad("Scripts.Stop"),
                pad("Scripts.StopAll")
            )
        );
        let split = p.execute("TextCommands.List scr.all", Origin::Palette).text;
        assert!(split.contains("Scripts.StopAll") && !split.contains("Scripts.Stop "));
        let by_area_only = p.execute("TextCommands.List scr.", Origin::Palette).text;
        assert_eq!(by_area_only, all);
        let regex = p
            .execute("TextCommands.List /regex stop.*all", Origin::Palette)
            .text;
        assert!(regex.contains("Scripts.StopAll") && !regex.contains("Scripts.Stop "));
        assert_eq!(
            p.execute("TextCommands.List /regex", Origin::Palette).text,
            "Expected regular expression missing"
        );
        // Hidden areas need both the flag and the option.
        assert!(
            !p.execute("TextCommands.List /Hidden", Origin::Palette)
                .text
                .contains("Secret")
        );
        p.set_show_all_commands(true);
        assert!(
            p.execute("TextCommands.List /Hidden", Origin::Palette)
                .text
                .contains("Secret\r\n")
        );
        assert_eq!(p.execute("TextCommands.List zzz", Origin::Palette).text, "");
    }

    #[test]
    fn compressed_split() {
        assert_eq!(split_compressed("a..b"), ["a", "b"]);
        assert_eq!(split_compressed(".b"), ["", "b"]);
        assert_eq!(split_compressed("a."), ["a", ""]);
        assert_eq!(split_compressed("ab"), ["ab"]);
        assert!(split_compressed("").is_empty());
    }
}
