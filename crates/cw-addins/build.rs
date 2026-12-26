//! Lets binaries that embed the interpreter find its shared library at run time, and tells
//! the crate where the bundled interpreter's home folder is (the prefix of the interpreter
//! `PYO3_PYTHON` names: `<home>/bin/python3.x`).

use std::path::Path;

fn main() {
    typescript();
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

// Embed the upstream compiler and its standard declarations. Only the build
// needs the npm archive. No Node executable is loaded by the application.
fn typescript() {
    use std::{fs, path::PathBuf, process::Command};
    const HASH: &str = "ef938a45323df5775664ea5d55e8bc0ab2027a40db1ff857bb957fe7bbaa4434";
    println!("cargo:rerun-if-env-changed=CW_TYPESCRIPT_ARCHIVE");
    println!("cargo:rerun-if-changed=build.rs");
    let out = PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    let archive = if let Some(path) = std::env::var_os("CW_TYPESCRIPT_ARCHIVE") {
        let path = PathBuf::from(path);
        println!("cargo:rerun-if-changed={}", path.display());
        path
    } else {
        let archive = out.join("typescript-5.8.2.tgz");
        if !archive.exists() {
            let tmp = out.join("typescript.partial");
            assert!(
                Command::new("curl")
                    .args(["-fsSL", "--retry", "3", "-o"])
                    .arg(&tmp)
                    .arg("https://registry.npmjs.org/typescript/-/typescript-5.8.2.tgz")
                    .status()
                    .unwrap()
                    .success(),
                "could not download TypeScript 5.8.2; set CW_TYPESCRIPT_ARCHIVE for an offline build"
            );
            fs::rename(tmp, &archive).unwrap();
        }
        archive
    };
    let result = Command::new("sha256sum")
        .arg("--")
        .arg(&archive)
        .output()
        .unwrap();
    assert!(
        result.status.success() && result.stdout.starts_with(HASH.as_bytes()),
        "unexpected TypeScript archive digest"
    );
    assert!(
        Command::new("tar")
            .arg("-xzf")
            .arg(&archive)
            .arg("-C")
            .arg(&out)
            .args([
                "package/lib/typescript.js",
                "package/LICENSE.txt",
                "package/ThirdPartyNoticeText.txt",
                "--wildcards",
                "package/lib/lib.*.d.ts"
            ])
            .status()
            .unwrap()
            .success()
    );
    let mut libs = Vec::new();
    for entry in fs::read_dir(out.join("package/lib")).unwrap() {
        let name = entry.unwrap().file_name().into_string().unwrap();
        if name.ends_with(".d.ts") {
            libs.push(format!(r#"("{name}",include_str!("package/lib/{name}"))"#));
        }
    }
    libs.sort();
    fs::write(out.join("libraries.rs"), format!("&[{}]", libs.join(","))).unwrap();
}
