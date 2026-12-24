//! The application embeds the Python interpreter through cw-addins: its tests and its
//! dependents' binaries need the interpreter's library folder on their run-time search path.

fn main() {
    println!("cargo:rerun-if-env-changed=DEP_CW_PYTHON_LIB_DIR");
    if let Ok(lib_dir) = std::env::var("DEP_CW_PYTHON_LIB_DIR") {
        println!("cargo:rustc-link-arg=-Wl,-rpath,{lib_dir}");
        println!("cargo:lib_dir={lib_dir}");
    }
}
