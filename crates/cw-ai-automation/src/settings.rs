//! The MCP server settings, the preferences URL and the command line options (§2.2).
//!
//! Two persistent preferences live in the general option group: `MCPServerEnabled` (bool,
//! default off, stored as `ON`/`OFF` when the dialog writes it back) and `MCPServerPort`
//! (int, default 27182, range 0-65535). The preferences page shows the running server's
//! URL as a link while the server is on and the manager reports a running URL (an empty
//! string means the server is not running); see [`McpDialogState`].
//!
//! The command line offers `--enableMCPServerOption` (no parameter, sets the preference to
//! true) and `--setMCPServerPortOption <port>` (the parameter follows the C `%d` scan
//! rules: leading white space and a leading `+` are accepted, trailing characters after
//! the digits are ignored, the number is read as 64-bit and only its low 32 bits are kept,
//! so a negative number wraps to a value >= 65536 and is rejected, port 0 is accepted).
//! When the conversion fails or the value read as unsigned 32-bit is >= 65536, one line
//! stating the 0..65535 range is written to the console and the preference is unchanged.
//! Both handlers return true in every branch.
//!
//! Changes apply at runtime: disabling stops a running listener; enabling stops the
//! listener when the requested port changed and differs from the running port, starts it
//! when stopped and otherwise leaves it alone; a failed start is logged.

/// The fixed URL pattern the preferences dialog builds the link from.
pub const URL_PATTERN: &str = "http://127.0.0.1:%1/mcp";
/// The default port (§2.2).
pub const DEFAULT_MCP_PORT: u32 = 27182;
/// The inclusive upper bound of the port range.
pub const MCP_PORT_MAX: u32 = 65_535;

/// The two persistent MCP preferences (§2.2).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MCPServerSettings {
    /// `MCPServerEnabled`: the server is off by default.
    pub enabled: bool,
    /// `MCPServerPort`: 27182 by default, range 0-65535.
    pub port: u32,
}

impl Default for MCPServerSettings {
    fn default() -> Self {
        Self {
            enabled: false,
            port: DEFAULT_MCP_PORT,
        }
    }
}

impl MCPServerSettings {
    /// The URL the preferences show, built from the fixed pattern and the stored port
    /// rendered in base 10 (§2.2).
    #[must_use]
    pub fn server_url(&self) -> String {
        URL_PATTERN.replace("%1", &self.port.to_string())
    }
}

/// The result of the console-facing port conversion (§2.2).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PortConversion {
    /// The value, read as unsigned 32-bit, is below 65536: the preference is set.
    Accepted(u32),
    /// The conversion failed or the value is >= 65536: one console line stating the
    /// 0..65535 range is written and the preference is unchanged.
    Rejected,
}

/// Converts one command-line parameter by the C `%d` scan rules (§2.2): leading white
/// space and a leading `+` are accepted, an optional `-` makes the value negative, digits
/// are collected until the first non-digit, and everything after the digits is ignored
/// (`12x` sets 12). The number is accumulated as 64-bit and only its low 32 bits are kept
/// (an out-of-range number wraps modulo 2^32, it is not clamped); the result is read as
/// unsigned 32-bit, so a negative number lands >= 65536 and is rejected, 0 is accepted,
/// and a large number whose low 32 bits are a valid port (4294967376 → 80) is accepted.
#[must_use]
pub fn convert_port_parameter(parameter: &str) -> PortConversion {
    let bytes = parameter.as_bytes();
    let mut i = 0;
    // Leading white space (the C runtime skips it for %d).
    while i < bytes.len() && matches!(bytes[i], b' ' | b'\t' | b'\n' | b'\r' | b'\x0c') {
        i += 1;
    }
    let mut negative = false;
    if i < bytes.len() && matches!(bytes[i], b'+' | b'-') {
        negative = bytes[i] == b'-';
        i += 1;
    }
    let mut value: u64 = 0;
    let mut digits = 0;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        value = value
            .wrapping_mul(10)
            .wrapping_add(u64::from(bytes[i] - b'0'));
        digits += 1;
        i += 1;
    }
    if digits == 0 {
        // No integer converts: the conversion fails.
        return PortConversion::Rejected;
    }
    // The 64-bit value, negated when signed, keeps only its low 32 bits; read as
    // unsigned, a negative value lands >= 65536.
    let signed = if negative {
        value.wrapping_neg()
    } else {
        value
    };
    let as_u32 = (signed & u64::from(u32::MAX)) as u32;
    if as_u32 < MCP_PORT_MAX + 1 {
        PortConversion::Accepted(as_u32)
    } else {
        PortConversion::Rejected
    }
}

/// The one console line written when a port parameter is rejected (§2.2).
#[must_use]
pub fn port_rejected_line() -> String {
    format!("The MCP server port must be in the range 0..{MCP_PORT_MAX}.")
}

/// Applies `--enableMCPServerOption` and `--setMCPServerPortOption <port>` to the
/// settings (§2.2). Returns the console lines to write (empty in every branch where the
/// option is accepted); both handlers succeed in every branch, so the caller never fails
/// command-line processing on these options.
pub fn apply_command_line(settings: &mut MCPServerSettings, args: &[String]) -> Vec<String> {
    let mut lines = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--enableMCPServerOption" => {
                settings.enabled = true;
            }
            "--setMCPServerPortOption" => {
                // One parameter; a missing one converts nothing and is rejected.
                let parameter = args.get(i + 1).map(String::as_str).unwrap_or("");
                match convert_port_parameter(parameter) {
                    PortConversion::Accepted(port) => settings.port = port,
                    PortConversion::Rejected => lines.push(port_rejected_line()),
                }
            }
            _ => {}
        }
        i += 1;
    }
    lines
}

/// What the preferences dialog renders for the MCP options (§2.2).
///
/// The enable checkbox commits at once: toggling it writes the option (`ON`/`OFF`), fires
/// the option commit (the listener starts or stops) and saves the options, then refreshes
/// the status line. The port is an ordinary option committed by Apply and OK; changing the
/// spin box only refreshes the status line from the new value. The copy button copies the
/// running server's URL and shows it highlighted for [`COPIED_FEEDBACK_MS`] before the
/// status line returns.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct McpDialogState {
    /// The checkbox value (the live enable state reads the checkbox when the dialog has one,
    /// otherwise the stored option).
    pub checkbox: bool,
    /// The spin box value.
    pub spin_port: u32,
    /// The stored enable option.
    pub stored_enabled: bool,
    /// The stored port option.
    pub stored_port: u32,
    /// The URL the manager reports for the running server; empty when it is not running.
    pub running_url: String,
}

/// How long the copy button's highlighted URL shows before the status line returns.
pub const COPIED_FEEDBACK_MS: u64 = 1200;

impl McpDialogState {
    /// The status line when the dialog opens, after the checkbox is toggled and after the
    /// copy feedback ends: `Some(url)` shows a link whose target and text are the running
    /// server's URL, while the checkbox is checked and the server runs; `None` shows the
    /// "not running" message.
    #[must_use]
    pub fn status_line(&self) -> Option<String> {
        (self.checkbox && !self.running_url.is_empty()).then(|| self.running_url.clone())
    }

    /// The status line after the spin box changed to `port`: while the checkbox is checked
    /// and the server runs, a link built from [`URL_PATTERN`] and `port`; otherwise the
    /// "not running" message.
    #[must_use]
    pub fn status_line_for_port(&self, port: u32) -> Option<String> {
        (self.checkbox && !self.running_url.is_empty())
            .then(|| URL_PATTERN.replace("%1", &port.to_string()))
    }

    /// What the copy button copies: the running server's URL while the checkbox is
    /// checked; `None` (nothing is copied and the button stays unchecked) otherwise.
    #[must_use]
    pub fn copy_target(&self) -> Option<String> {
        self.status_line()
    }

    /// The port spin box is enabled only while the enable checkbox is checked (§2.2).
    #[must_use]
    pub const fn spin_enabled(&self) -> bool {
        self.checkbox
    }

    /// The URL label and copy button are enabled only when all three hold: the checkbox
    /// is checked, the stored option is on, and the spin box value equals the stored
    /// port (§2.2).
    #[must_use]
    pub const fn link_enabled(&self) -> bool {
        self.checkbox && self.stored_enabled && self.spin_port == self.stored_port
    }

    /// The cancel path: restores the spin box and checkbox to the
    /// captured values; writes the captured enable state back (as `ON`/`OFF`) and fires
    /// an option-commit event when it differs from the stored option; writes the captured
    /// port back when it differs. Returns the settings to store and whether the enable
    /// option was written back.
    #[must_use]
    pub fn revert_to_captured(
        &self,
        captured_checkbox: bool,
        captured_port: u32,
    ) -> (MCPServerSettings, bool) {
        let mut settings = MCPServerSettings {
            enabled: self.stored_enabled,
            port: self.stored_port,
        };
        let mut wrote_enable = false;
        if self.stored_enabled != captured_checkbox {
            settings.enabled = captured_checkbox;
            wrote_enable = true;
        }
        if self.stored_port != captured_port {
            settings.port = captured_port;
        }
        (settings, wrote_enable)
    }
}

/// The listener lifecycle applied on a settings change (§2.2).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ListenerState {
    /// The port a running listener is bound to, `None` when stopped.
    pub running_port: Option<u32>,
}

/// The events a settings change produces (§2.2).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ListenerEvent {
    /// The running listener was stopped.
    Stopped,
    /// The listener was started on this port.
    Started(u32),
    /// A start failed and was logged.
    StartFailed(u32),
}

/// The listener action the settings change asks the callback for (§2.2): one
/// callback serves both actions so the listener it drives is borrowed once.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ListenerAction {
    /// Stop the running listener.
    Stop,
    /// Start the listener on this port.
    Start(u32),
}

impl ListenerState {
    /// Applies the settings change: disabling stops a running listener (the callback
    /// gets [`ListenerAction::Stop`]); enabling stops the listener when the requested
    /// port changed and differs from the running port (again [`ListenerAction::Stop`]),
    /// starts it when stopped and otherwise leaves it alone.
    pub fn apply(
        &mut self,
        settings: &MCPServerSettings,
        mut act: impl FnMut(ListenerAction) -> Result<(), ()>,
    ) -> Vec<ListenerEvent> {
        let mut events = Vec::new();
        if !settings.enabled {
            if self.running_port.is_some() {
                self.running_port = None;
                let _ = act(ListenerAction::Stop);
                events.push(ListenerEvent::Stopped);
            }
            return events;
        }
        if let Some(running) = self.running_port {
            if running != settings.port {
                self.running_port = None;
                let _ = act(ListenerAction::Stop);
                events.push(ListenerEvent::Stopped);
            } else {
                // Running on the requested port: leave it alone.
                return events;
            }
        }
        match act(ListenerAction::Start(settings.port)) {
            Ok(()) => {
                self.running_port = Some(settings.port);
                events.push(ListenerEvent::Started(settings.port));
            }
            Err(()) => events.push(ListenerEvent::StartFailed(settings.port)),
        }
        events
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_match_the_option_group() {
        let s = MCPServerSettings::default();
        assert!(!s.enabled);
        assert_eq!(s.port, 27182);
        assert_eq!(s.server_url(), "http://127.0.0.1:27182/mcp");
    }

    #[test]
    fn url_renders_the_stored_port_in_base_10() {
        let s = MCPServerSettings {
            enabled: true,
            port: 8080,
        };
        assert_eq!(s.server_url(), "http://127.0.0.1:8080/mcp");
    }

    #[test]
    fn scanf_rules_for_the_port_parameter() {
        // Leading white space and a leading '+' are accepted.
        assert_eq!(
            convert_port_parameter("  +12"),
            PortConversion::Accepted(12)
        );
        // Trailing characters after the digits are ignored.
        assert_eq!(convert_port_parameter("12x"), PortConversion::Accepted(12));
        // A negative number wraps to a value >= 65536 and is rejected.
        assert_eq!(convert_port_parameter("-1"), PortConversion::Rejected);
        assert_eq!(convert_port_parameter("-65536"), PortConversion::Rejected);
        // Port 0 is accepted; 65535 is accepted; 65536 is rejected.
        assert_eq!(convert_port_parameter("0"), PortConversion::Accepted(0));
        assert_eq!(
            convert_port_parameter("65535"),
            PortConversion::Accepted(65535)
        );
        assert_eq!(convert_port_parameter("65536"), PortConversion::Rejected);
        // A parameter without any digit converts nothing.
        assert_eq!(convert_port_parameter("abc"), PortConversion::Rejected);
        assert_eq!(convert_port_parameter(""), PortConversion::Rejected);
        // Exactly one value converts; a second integer is ignored.
        assert_eq!(
            convert_port_parameter("12 34"),
            PortConversion::Accepted(12)
        );
        // Out-of-range numbers wrap modulo 2^32: 2^32 lands on 0, 2^32 + 80 on 80.
        assert_eq!(
            convert_port_parameter("4294967296"),
            PortConversion::Accepted(0)
        );
        assert_eq!(
            convert_port_parameter("4294967376"),
            PortConversion::Accepted(80)
        );
        // 99999999999 keeps the low bits 1215752191, -99999999999 lands on 3079215105:
        // both are above the range and rejected.
        assert_eq!(
            convert_port_parameter("99999999999"),
            PortConversion::Rejected
        );
        assert_eq!(
            convert_port_parameter("-99999999999"),
            PortConversion::Rejected
        );
        assert_eq!(99_999_999_999_u64 as u32, 1_215_752_191);
        assert_eq!((-99_999_999_999_i64) as u32, 3_079_215_105);
    }

    #[test]
    fn command_line_options_apply_and_always_succeed() {
        let mut s = MCPServerSettings::default();
        let args = vec![
            "--enableMCPServerOption".to_owned(),
            "--setMCPServerPortOption".to_owned(),
            "27183".to_owned(),
        ];
        let lines = apply_command_line(&mut s, &args);
        assert!(lines.is_empty());
        assert!(s.enabled);
        assert_eq!(s.port, 27183);
    }

    #[test]
    fn rejected_port_writes_the_console_line_and_keeps_the_preference() {
        let mut s = MCPServerSettings::default();
        let args = vec!["--setMCPServerPortOption".to_owned(), "99999".to_owned()];
        let lines = apply_command_line(&mut s, &args);
        assert_eq!(lines, vec![port_rejected_line()]);
        assert!(!s.enabled);
        assert_eq!(s.port, DEFAULT_MCP_PORT);
    }

    #[test]
    fn dialog_status_line_and_control_enabling() {
        let on = McpDialogState {
            checkbox: true,
            spin_port: 27182,
            stored_enabled: true,
            stored_port: 27182,
            running_url: "http://127.0.0.1:27182/mcp".to_owned(),
        };
        assert_eq!(
            on.status_line().as_deref(),
            Some("http://127.0.0.1:27182/mcp")
        );
        // A spin change shows the URL of the new value while the server runs.
        assert_eq!(
            on.status_line_for_port(9000).as_deref(),
            Some("http://127.0.0.1:9000/mcp")
        );
        assert_eq!(on.copy_target(), on.status_line());
        assert!(on.spin_enabled());
        assert!(on.link_enabled());

        let off = McpDialogState {
            running_url: String::new(),
            ..on.clone()
        };
        assert_eq!(off.status_line(), None);
        assert_eq!(off.status_line_for_port(9000), None);
        assert_eq!(off.copy_target(), None);
        // Spin box disabled when the checkbox is unchecked.
        let unchecked = McpDialogState {
            checkbox: false,
            ..on.clone()
        };
        assert_eq!(unchecked.status_line(), None);
        assert!(!unchecked.spin_enabled());
        assert!(!unchecked.link_enabled());
        // Link disabled when the spin box differs from the stored port.
        let mismatched = McpDialogState { spin_port: 1, ..on };
        assert!(!mismatched.link_enabled());
    }

    #[test]
    fn revert_restores_captured_values() {
        let state = McpDialogState {
            checkbox: true,
            spin_port: 100,
            stored_enabled: true,
            stored_port: 200,
            running_url: "http://127.0.0.1:200/mcp".to_owned(),
        };
        // Captured: checkbox off, port 200. The enable state differs from stored, so it
        // is written back; the port does not differ, so it is not.
        let (settings, wrote) = state.revert_to_captured(false, 200);
        assert!(!settings.enabled);
        assert_eq!(settings.port, 200);
        assert!(wrote);
    }

    #[test]
    fn listener_lifecycle_on_settings_change() {
        let mut listener = ListenerState::default();
        let act = |action: ListenerAction| match action {
            ListenerAction::Stop => Ok(()),
            ListenerAction::Start(port) => {
                assert_eq!(port, 27182);
                Ok(())
            }
        };
        let fail = |_action: ListenerAction| Err(());

        // Disabled with nothing running: nothing happens.
        let off = MCPServerSettings::default();
        assert!(listener.apply(&off, act).is_empty());

        // Enabled: the listener starts on the stored port.
        let on = MCPServerSettings {
            enabled: true,
            ..Default::default()
        };
        assert_eq!(
            listener.apply(&on, act),
            vec![ListenerEvent::Started(27182)]
        );

        // Enabled on the same port: left alone.
        assert!(listener.apply(&on, act).is_empty());

        // Port changed: stop, then start on the new port.
        let moved = MCPServerSettings {
            port: 1,
            ..on.clone()
        };
        let ok1 = |action: ListenerAction| match action {
            ListenerAction::Stop => Ok(()),
            ListenerAction::Start(port) => {
                assert_eq!(port, 1);
                Ok(())
            }
        };
        assert_eq!(
            listener.apply(&moved, ok1),
            vec![ListenerEvent::Stopped, ListenerEvent::Started(1)]
        );

        // Disabled: the listener stops.
        assert_eq!(
            listener.apply(&off, |_a| Ok(())),
            vec![ListenerEvent::Stopped]
        );

        // A failed start is logged.
        let failed = listener.apply(&on, fail);
        assert_eq!(failed, vec![ListenerEvent::StartFailed(27182)]);
        assert_eq!(listener.running_port, None);
    }

    #[test]
    fn stop_action_runs_when_a_running_listener_stops() {
        use std::cell::Cell;

        let stops = Cell::new(0);
        let act = |action: ListenerAction| {
            match action {
                ListenerAction::Stop => stops.set(stops.get() + 1),
                ListenerAction::Start(_) => {}
            }
            Ok(())
        };
        let mut listener = ListenerState::default();
        let on = MCPServerSettings {
            enabled: true,
            ..Default::default()
        };

        // Starting does not stop anything.
        listener.apply(&on, act);
        assert_eq!(stops.get(), 0);

        // Disabling a running listener runs the stop action once.
        let off = MCPServerSettings::default();
        listener.apply(&off, act);
        assert_eq!(stops.get(), 1);

        // A stopped listener stays stopped: no further stop.
        listener.apply(&off, act);
        assert_eq!(stops.get(), 1);
    }
}
