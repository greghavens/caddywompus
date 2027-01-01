//! `cw-app`: the caddywompus application.
//!
//! The crate holds the application layer above the product crates: the application object
//! model (documents, local open and save, recent files, preferences, events), the command
//! system (definitions, controls, toolbars, workspaces, shortcuts, marking menus), the
//! browser and timeline views of a design, the viewport and selection model, and the Linux
//! desktop shell that renders all of it.

pub mod animation;
pub mod app;
pub mod bodies;
mod body_cmds;
pub mod browser;
pub mod camera;
pub mod canvas;
pub mod chrome;
pub mod commands;
mod construction_cmds;
mod custom_graphics;
pub mod data_panel;
mod delete;
mod design_cmds;
pub mod documents;
mod drafting;
mod edit_feature;
mod electronics;
pub mod error;
pub mod events;
pub mod exchange;
pub mod grid_dialogs;
pub mod ground_dialog;
pub mod icons;
pub mod ids;
mod in_canvas;
pub mod inputs;
mod inspect;
pub mod labels;
mod manufacturing;
pub mod material_dialogs;
pub mod materials;
pub mod mcp_prefs;
mod mcp_view;
pub mod menu_commands;
pub mod modeling;
mod mru;
mod paper;
mod params_dialog;
mod plastics;
pub mod pref_pages;
pub mod preferences;
pub mod prefs_dialog;
pub mod recent;
pub mod recovery;
pub mod recovery_ui;
pub mod render;
pub mod save_prompt;
mod saving;
pub mod scene;
mod select_tools;
pub mod selection;
pub mod services;
mod sheet_metal;
pub mod shell;
pub mod shortcuts;
mod simulation;
pub mod sketch_constraints;
mod sketch_dims;
pub mod sketch_tools;
pub mod snap;
pub mod text_palette;
pub mod theme;
pub mod timeline;
pub mod toolbars;
pub mod uitree;
pub mod units_dialog;
pub mod values;
mod versions;
pub mod viewport;

pub use error::{AppError, AppResult, ErrorCode, last_error};
