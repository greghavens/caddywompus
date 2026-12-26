//! The MCP server options on the API preferences page: the enable checkbox, the port and
//! the status line with the server's URL and a copy button.
//!
//! * **Enable** commits at once: the stored option changes, the listener starts or stops
//!   and the settings are saved; the status line refreshes.
//! * **Port** is committed by Apply and OK. Changing it only refreshes the status line from
//!   the new value. It can be changed only while the checkbox is checked.
//! * **Status line.** While the checkbox is checked and the server runs, a link whose target
//!   and text are the server's URL; clicking it copies the URL. Otherwise the "not running"
//!   message. The link and the copy button are enabled only while the checkbox is checked,
//!   the stored option is on and the port shown equals the stored port.
//! * **Copy** copies the running server's URL, checks the button and shows the URL
//!   highlighted for a moment before the status line returns; with the checkbox off it
//!   copies nothing.
//! * **Cancel** puts the checkbox and port back to the values the dialog opened with and
//!   writes back any stored value that differs from them.

use std::time::{Duration, Instant};

use cw_ai_automation::settings::{COPIED_FEEDBACK_MS, MCPServerSettings, McpDialogState};
use eframe::egui::{self, Color32, RichText, Ui};

use crate::services::Services;

/// The enable checkbox's label.
pub const ENABLED_LABEL: &str = "caddywompus MCP Server\n(runs locally on this device)";
/// The enable checkbox's tooltip.
pub const ENABLED_TOOLTIP: &str =
    "Enables external AI tools to access your caddywompus session via MCP";
/// The port's label.
pub const PORT_LABEL: &str = "caddywompus MCP Server Port";
/// The port's tooltip.
pub const PORT_TOOLTIP: &str = "The local port for MCP connections to caddywompus";
/// The status line while the server does not run.
pub const NOT_RUNNING: &str = "MCP server is not running";
/// The copy button's tooltip.
pub const COPY_TOOLTIP: &str = "Copy MCP URL to clipboard";
/// The colour the copied URL shows in.
pub const COPIED_COLOR: Color32 = Color32::from_rgb(0x4C, 0xAF, 0x50);

/// The MCP options' state while the preferences dialog is open.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct McpPrefs {
    /// The settings when the dialog opened.
    pub captured: MCPServerSettings,
    /// The checkbox.
    pub checkbox: bool,
    /// The port shown.
    pub port: u32,
    /// The status line: `Some(url)` for the link, `None` for the "not running" message.
    pub status: Option<String>,
    /// The URL the copy button copied, shown until the moment passes.
    pub copied: Option<(String, Instant)>,
}

/// The settings and running URL the options read.
pub trait McpHost {
    /// The stored settings.
    fn settings(&self) -> MCPServerSettings;
    /// The running server's URL; empty when it is not running.
    fn running_url(&self) -> String;
    /// Stores `settings` and applies them to the listener.
    fn store(&mut self, settings: MCPServerSettings);
}

impl McpHost for Services {
    fn settings(&self) -> MCPServerSettings {
        self.mcp.borrow().settings.clone()
    }

    fn running_url(&self) -> String {
        self.mcp.borrow().server_url()
    }

    fn store(&mut self, settings: MCPServerSettings) {
        self.set_mcp_settings(settings);
    }
}

impl McpPrefs {
    /// The options as the dialog opens.
    #[must_use]
    pub fn open(host: &dyn McpHost) -> Self {
        let captured = host.settings();
        let mut prefs = Self {
            checkbox: captured.enabled,
            port: captured.port,
            captured,
            status: None,
            copied: None,
        };
        prefs.status = prefs.state(host).status_line();
        prefs
    }

    /// The dialog state the rules read.
    #[must_use]
    pub fn state(&self, host: &dyn McpHost) -> McpDialogState {
        let stored = host.settings();
        McpDialogState {
            checkbox: self.checkbox,
            spin_port: self.port,
            stored_enabled: stored.enabled,
            stored_port: stored.port,
            running_url: host.running_url(),
        }
    }

    /// The checkbox changed to `on`: the option commits when it differs from the stored
    /// one, then the status line refreshes.
    pub fn toggle(&mut self, on: bool, host: &mut dyn McpHost) {
        self.checkbox = on;
        let stored = host.settings();
        if stored.enabled != on {
            host.store(MCPServerSettings {
                enabled: on,
                ..stored
            });
        }
        self.copied = None;
        self.status = self.state(host).status_line();
    }

    /// The port changed to `port`: the status line refreshes from it.
    pub fn set_port(&mut self, port: u32, host: &dyn McpHost) {
        self.port = port;
        self.copied = None;
        self.status = self.state(host).status_line_for_port(port);
    }

    /// Apply or OK: the port commits.
    pub fn commit(&mut self, host: &mut dyn McpHost) {
        let stored = host.settings();
        if stored.port != self.port {
            host.store(MCPServerSettings {
                port: self.port,
                ..stored
            });
        }
    }

    /// Cancel: the options go back to the values the dialog opened with.
    pub fn cancel(&mut self, host: &mut dyn McpHost) {
        let state = self.state(host);
        let (settings, wrote_enable) =
            state.revert_to_captured(self.captured.enabled, self.captured.port);
        self.checkbox = self.captured.enabled;
        self.port = self.captured.port;
        if wrote_enable || settings != host.settings() {
            host.store(settings);
        }
    }

    /// The copy button at `now`: returns the URL to put on the clipboard, if any.
    pub fn copy(&mut self, host: &dyn McpHost, now: Instant) -> Option<String> {
        let url = self.state(host).copy_target()?;
        self.copied = Some((url.clone(), now));
        Some(url)
    }

    /// Ends the copy feedback once its moment has passed at `now`; returns whether it is
    /// still showing.
    pub fn tick(&mut self, host: &dyn McpHost, now: Instant) -> bool {
        if let Some((_, at)) = &self.copied {
            if now.duration_since(*at) < Duration::from_millis(COPIED_FEEDBACK_MS) {
                return true;
            }
            self.copied = None;
            self.status = self.state(host).status_line();
        }
        false
    }

    /// Draws the options as rows of the page's two-column grid. Returns whether the port
    /// changed (the dialog then has something to apply).
    pub fn ui(&mut self, ui: &mut Ui, host: &mut dyn McpHost) -> bool {
        let now = Instant::now();
        if self.tick(host, now) {
            ui.ctx()
                .request_repaint_after(Duration::from_millis(COPIED_FEEDBACK_MS / 4));
        }
        let mut changed = false;

        ui.label(ENABLED_LABEL).on_hover_text(ENABLED_TOOLTIP);
        let mut on = self.checkbox;
        if ui
            .checkbox(&mut on, "")
            .on_hover_text(ENABLED_TOOLTIP)
            .changed()
        {
            self.toggle(on, host);
        }
        ui.end_row();

        ui.label(PORT_LABEL).on_hover_text(PORT_TOOLTIP);
        let mut port = self.port;
        let spin = ui.add_enabled(
            self.state(host).spin_enabled(),
            egui::DragValue::new(&mut port).range(0..=65_535),
        );
        if spin.on_hover_text(PORT_TOOLTIP).changed() && port != self.port {
            self.set_port(port, host);
            changed = true;
        }
        ui.end_row();

        ui.label("");
        let link_enabled = self.state(host).link_enabled();
        ui.horizontal(|ui| {
            match (&self.copied, &self.status) {
                (Some((url, _)), _) => {
                    ui.label(RichText::new(url).color(COPIED_COLOR));
                }
                (None, Some(url)) => {
                    let link = ui.add_enabled(link_enabled, egui::Link::new(url.as_str()));
                    if link.clicked() {
                        ui.ctx().copy_text(url.clone());
                    }
                }
                (None, None) => {
                    ui.label(NOT_RUNNING);
                }
            }
            let copy = ui
                .add_enabled(
                    link_enabled,
                    egui::Button::selectable(self.copied.is_some(), "⧉"),
                )
                .on_hover_text(COPY_TOOLTIP);
            if copy.clicked()
                && let Some(url) = self.copy(host, now)
            {
                ui.ctx().copy_text(url);
            }
        });
        ui.end_row();
        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A host whose listener "runs" whenever the stored option is on.
    #[derive(Default)]
    struct FakeHost {
        settings: MCPServerSettings,
        stores: usize,
    }

    impl McpHost for FakeHost {
        fn settings(&self) -> MCPServerSettings {
            self.settings.clone()
        }
        fn running_url(&self) -> String {
            if self.settings.enabled {
                self.settings.server_url()
            } else {
                String::new()
            }
        }
        fn store(&mut self, settings: MCPServerSettings) {
            self.settings = settings;
            self.stores += 1;
        }
    }

    #[test]
    fn the_checkbox_commits_at_once_and_refreshes_the_status() {
        let mut host = FakeHost::default();
        let mut prefs = McpPrefs::open(&host);
        assert_eq!(prefs.status, None);
        prefs.toggle(true, &mut host);
        assert!(host.settings.enabled);
        assert_eq!(prefs.status.as_deref(), Some("http://127.0.0.1:27182/mcp"));
        // The same value again stores nothing.
        prefs.toggle(true, &mut host);
        assert_eq!(host.stores, 1);
    }

    #[test]
    fn the_port_commits_on_apply_and_shows_its_url_before() {
        let mut host = FakeHost::default();
        host.settings.enabled = true;
        let mut prefs = McpPrefs::open(&host);
        prefs.set_port(9000, &host);
        assert_eq!(prefs.status.as_deref(), Some("http://127.0.0.1:9000/mcp"));
        assert_eq!(host.settings.port, 27182);
        assert!(!prefs.state(&host).link_enabled());
        prefs.commit(&mut host);
        assert_eq!(host.settings.port, 9000);
        assert!(prefs.state(&host).link_enabled());
    }

    #[test]
    fn cancel_restores_the_opening_values() {
        let mut host = FakeHost::default();
        let mut prefs = McpPrefs::open(&host);
        prefs.toggle(true, &mut host);
        prefs.set_port(9000, &host);
        prefs.commit(&mut host);
        prefs.cancel(&mut host);
        assert_eq!(host.settings, MCPServerSettings::default());
        assert!(!prefs.checkbox);
        assert_eq!(prefs.port, 27182);
    }

    #[test]
    fn copy_shows_the_url_for_a_moment() {
        let mut host = FakeHost::default();
        let mut prefs = McpPrefs::open(&host);
        let start = Instant::now();
        assert_eq!(prefs.copy(&host, start), None);
        prefs.toggle(true, &mut host);
        let url = prefs.copy(&host, start).unwrap();
        assert_eq!(url, "http://127.0.0.1:27182/mcp");
        assert!(prefs.tick(&host, start + Duration::from_millis(100)));
        assert!(!prefs.tick(&host, start + Duration::from_millis(COPIED_FEEDBACK_MS)));
        assert!(prefs.copied.is_none());
        assert_eq!(prefs.status.as_deref(), Some(url.as_str()));
    }
}
