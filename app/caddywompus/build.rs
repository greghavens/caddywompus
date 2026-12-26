//! Puts the embedded Python interpreter's library folder on the binary's run-time search
//! path.

fn main() {
    println!("cargo:rerun-if-env-changed=DEP_CW_APP_PYTHON_LIB_DIR");
    if let Ok(lib_dir) = std::env::var("DEP_CW_APP_PYTHON_LIB_DIR") {
        println!("cargo:rustc-link-arg-bins=-Wl,-rpath,{lib_dir}");
    }
}
