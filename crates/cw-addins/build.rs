//! Lets binaries that embed the interpreter find its shared library at run time, and tells
//! the crate where the bundled interpreter's home folder is (the prefix of the interpreter
//! `PYO3_PYTHON` names: `<home>/bin/python3.x`).

use std::path::Path;

fn main() {
    println!("cargo:rerun-if-env-changed=PYO3_PYTHON");
    let home = std::env::var("PYO3_PYTHON").ok().and_then(|python| {
        Path::new(&python)
            .parent()
            .and_then(Path::parent)
            .map(Path::to_path_buf)
    });
    let lib_dir = match &home {
        Some(home) => Some(home.join("lib").to_string_lossy().into_owned()),
        None => pyo3_build_config::get().lib_dir().map(str::to_owned),
    };
    if let Some(lib_dir) = &lib_dir {
        println!("cargo:rustc-link-arg=-Wl,-rpath,{lib_dir}");
        println!("cargo:lib_dir={lib_dir}");
    }
    let home = home.map_or_else(
        || {
            lib_dir
                .as_deref()
                .and_then(|lib| Path::new(lib).parent())
                .map_or_else(String::new, |home| home.to_string_lossy().into_owned())
        },
        |home| home.to_string_lossy().into_owned(),
    );
    println!("cargo:rustc-env=CW_PYTHON_HOME={home}");
}
