//! The tool registry (§2.4, §2.5): the five design tools and the names they are
//! advertised under.
//!
//! The design tools are text commands in the namespace `MCP`: `MCP.Read`, `MCP.Create`,
//! `MCP.Update`, `MCP.Delete` and `MCP.Execute`. The electronics tool `MCP.ElectronicsRead`
//! and its resources come from the electronics side (§8).
//!
//! All five tools are always advertised, each with its full schema: no switch,
//! flag or entitlement narrows the set or the schema.
//!
//! The advertised name is derived from the text-command
//! name ([`mcp_tool_name`]): `MCP.Read` is advertised as `fusion_mcp_read`.

/// The text-command namespace of the tools (§2.4).
pub const MCP_NAMESPACE: &str = "MCP";

/// The Read tool's text command (§3).
pub const TOOL_READ: &str = "MCP.Read";
/// The Create tool's text command (§4).
pub const TOOL_CREATE: &str = "MCP.Create";
/// The Update tool's text command (§5).
pub const TOOL_UPDATE: &str = "MCP.Update";
/// The Delete tool's text command (§6).
pub const TOOL_DELETE: &str = "MCP.Delete";
/// The Execute tool's text command (§7).
pub const TOOL_EXECUTE: &str = "MCP.Execute";

/// The MIME type the resources carry (§2.4, §8.1).
pub const RESOURCE_MIME: &str = "application/json";

/// The five design tools (§2.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ToolKind {
    /// `MCP.Read`.
    Read,
    /// `MCP.Create`.
    Create,
    /// `MCP.Update`.
    Update,
    /// `MCP.Delete`.
    Delete,
    /// `MCP.Execute`.
    Execute,
}

impl ToolKind {
    /// The five kinds in registration order.
    pub const ALL: [Self; 5] = [
        Self::Read,
        Self::Create,
        Self::Update,
        Self::Delete,
        Self::Execute,
    ];

    /// The text-command name.
    #[must_use]
    pub const fn tool_id(self) -> &'static str {
        match self {
            Self::Read => TOOL_READ,
            Self::Create => TOOL_CREATE,
            Self::Update => TOOL_UPDATE,
            Self::Delete => TOOL_DELETE,
            Self::Execute => TOOL_EXECUTE,
        }
    }

    /// The kind behind a text-command name.
    #[must_use]
    pub fn from_tool_id(tool_id: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|kind| kind.tool_id() == tool_id)
    }

    /// The name the MCP server advertises the tool under (§2.5).
    #[must_use]
    pub fn mcp_name(self) -> String {
        mcp_tool_name(self.tool_id())
    }
}

/// The advertised tool name of a text command (§2.5): the text before the first `|`;
/// `.`, space, parentheses and brackets become `_`; camel case becomes snake case and
/// everything is lowercased; doubled underscores collapse, leading and trailing ones are
/// trimmed; the result always carries the prefix `fusion_`.
#[must_use]
pub fn mcp_tool_name(text_command: &str) -> String {
    let head = text_command.split('|').next().unwrap_or_default();
    let replaced: String = head
        .chars()
        .map(|c| match c {
            '.' | ' ' | '(' | ')' | '[' | ']' => '_',
            other => other,
        })
        .collect();
    let chars: Vec<char> = replaced.chars().collect();
    let mut snake = String::with_capacity(chars.len() + 8);
    for (index, &c) in chars.iter().enumerate() {
        if c.is_ascii_uppercase() && index > 0 {
            let previous = chars[index - 1];
            let next_is_lower = chars.get(index + 1).is_some_and(char::is_ascii_lowercase);
            if previous.is_ascii_lowercase()
                || previous.is_ascii_digit()
                || (previous.is_ascii_uppercase() && next_is_lower)
            {
                snake.push('_');
            }
        }
        snake.push(c.to_ascii_lowercase());
    }
    let mut collapsed = String::with_capacity(snake.len());
    for c in snake.chars() {
        if c == '_' && collapsed.ends_with('_') {
            continue;
        }
        collapsed.push(c);
    }
    format!("fusion_{}", collapsed.trim_matches('_'))
}

/// The resource naming (§8.1): an underscore goes only between a lowercase letter and
/// the uppercase letter after it, everything is lowercased and dots stay. Returns the
/// `uri` (`resource://` plus the converted full command name) and the `name` (the
/// converted command name without its namespace).
#[must_use]
pub fn mcp_resource_names(text_command: &str) -> (String, String) {
    let convert = |text: &str| {
        let mut out = String::with_capacity(text.len() + 8);
        let mut previous_lower = false;
        for c in text.chars() {
            if c.is_ascii_uppercase() && previous_lower {
                out.push('_');
            }
            previous_lower = c.is_ascii_lowercase();
            out.push(c.to_ascii_lowercase());
        }
        out
    };
    let command = text_command
        .split_once('.')
        .map_or(text_command, |(_, rest)| rest);
    (
        format!("resource://{}", convert(text_command)),
        convert(command),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_command_names() {
        let ids: Vec<&str> = ToolKind::ALL.iter().map(|k| k.tool_id()).collect();
        assert_eq!(
            ids,
            [
                "MCP.Read",
                "MCP.Create",
                "MCP.Update",
                "MCP.Delete",
                "MCP.Execute"
            ]
        );
        assert_eq!(ToolKind::from_tool_id("MCP.Update"), Some(ToolKind::Update));
        assert_eq!(ToolKind::from_tool_id("MCP.Nope"), None);
    }

    #[test]
    fn advertised_tool_names() {
        let names: Vec<String> = ToolKind::ALL.iter().map(|k| k.mcp_name()).collect();
        assert_eq!(
            names,
            [
                "fusion_mcp_read",
                "fusion_mcp_create",
                "fusion_mcp_update",
                "fusion_mcp_delete",
                "fusion_mcp_execute"
            ]
        );
        assert_eq!(
            mcp_tool_name("MCP.ElectronicsRead"),
            "fusion_mcp_electronics_read"
        );
        // Text after `|` is dropped; separators collapse and are trimmed.
        assert_eq!(mcp_tool_name("MCP.Read|extra"), "fusion_mcp_read");
        assert_eq!(mcp_tool_name("(A. B)"), "fusion_a_b");
    }

    #[test]
    fn advertised_resource_names() {
        assert_eq!(
            mcp_resource_names("MCP.ElectronicsEntityTypes"),
            (
                "resource://mcp.electronics_entity_types".to_owned(),
                "electronics_entity_types".to_owned()
            )
        );
        assert_eq!(
            mcp_resource_names("MCP.ElectronicsSchemaWire"),
            (
                "resource://mcp.electronics_schema_wire".to_owned(),
                "electronics_schema_wire".to_owned()
            )
        );
        // A run of capitals is not split.
        assert_eq!(
            mcp_resource_names("MCP.ElectronicsSchemaSMDPad").1,
            "electronics_schema_smdpad"
        );
    }
}
