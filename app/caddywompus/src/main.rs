//! caddywompus: opens the application window.

fn main() -> std::process::ExitCode {
    if std::env::args().nth(1).as_deref() == Some("--version") {
        println!("caddywompus {}", env!("CARGO_PKG_VERSION"));
        return std::process::ExitCode::SUCCESS;
    }
    match cw_app::shell::run() {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("caddywompus: the window could not be opened: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}
