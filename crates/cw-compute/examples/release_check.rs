//! Runs the compute release check on this machine and prints the report; the exit status is
//! non-zero when a case fails.

fn main() -> std::process::ExitCode {
    let report = match cw_compute::release::run() {
        Ok(report) => report,
        Err(error) => {
            eprintln!("release check: {error}");
            return std::process::ExitCode::FAILURE;
        }
    };
    for device in &report.devices {
        println!(
            "device {} ({}), f64 {}",
            device.name, device.backend, device.f64
        );
    }
    match report.accelerator {
        Some(backend) => println!("accelerator: {backend}"),
        None => println!("accelerator: none"),
    }
    for batch in &report.batches {
        println!("batch {} ran on {}", batch.kernel, batch.backend);
    }
    for case in &report.cases {
        let verdict = if case.passed { "pass" } else { "FAIL" };
        println!("{verdict} {}: {}", case.case, case.detail);
    }
    if report.passed() {
        std::process::ExitCode::SUCCESS
    } else {
        std::process::ExitCode::FAILURE
    }
}
