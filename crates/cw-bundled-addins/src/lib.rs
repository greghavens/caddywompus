//! `cw-bundled-addins`: the add-ins that ship with caddywompus.
//!
//! Each bundled add-in is an ordinary program to the add-in host (it has a manifest, runs on
//! start-up when its manifest says so, and can be stopped), but its body is native Rust code
//! registered with the host's registry loader instead of a script file.
