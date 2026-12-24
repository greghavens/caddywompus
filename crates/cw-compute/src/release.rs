//! The compute release check.
//!
//! Each release target runs the same eligible batches (a large matrix product and a batch of
//! vector transforms) twice: once on the CPU reference and once on the backend automatic
//! selection picks. The check records the backend that actually executed every batch and
//! compares the results.
//!
//! * **Accelerated case.** On a machine with an eligible accelerator (an f64-capable device of
//!   a compiled GPU backend), every eligible batch must have run on that accelerator. A run
//!   that fell back to the CPU reference fails, and so does a machine without an eligible
//!   accelerator: a CPU-only run cannot pass the accelerated case.
//! * **CPU selection with acceleration unavailable.** On a machine without an eligible
//!   accelerator (or with the CPU forced through [`Backend::ENV`]), every batch must have run
//!   on the CPU reference.
//! * **Equality.** The accelerated results must equal the CPU reference results bit for bit.
//!
//! Every kernel of this crate has a GPU implementation, so there is no operation that the
//! GPU backends leave to the CPU; [`UNSUPPORTED_ON_GPU`] lists them (it is empty), and the
//! check verifies that each one listed runs on the CPU even when an accelerator is selected.

use crate::Compute;
use crate::backend::{Backend, DeviceInfo, Target};
use crate::error::ComputeError;
use crate::record::{self, BatchRecord};

/// Kernels without a GPU implementation (each must run on the CPU even when an accelerator is
/// selected). Every kernel of this crate currently has one.
pub const UNSUPPORTED_ON_GPU: &[&str] = &[];

/// The size of the square matrix product the check runs.
pub const GEMM_SIZE: usize = 256;
/// The number of vectors the transform batch holds.
pub const TRANSFORM_COUNT: usize = 100_000;

/// The outcome of one case.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CaseResult {
    /// The case name.
    pub case: &'static str,
    /// Whether it passed.
    pub passed: bool,
    /// What was found.
    pub detail: String,
}

/// The whole report.
#[derive(Clone, Debug, PartialEq)]
pub struct ReleaseReport {
    /// The devices probing found.
    pub devices: Vec<DeviceInfo>,
    /// The accelerator automatic selection should use, if the machine has one.
    pub accelerator: Option<Backend>,
    /// The batches of the automatically selected run, with the backend each ran on.
    pub batches: Vec<BatchRecord>,
    /// The case results.
    pub cases: Vec<CaseResult>,
}

impl ReleaseReport {
    /// Whether every case passed.
    #[must_use]
    pub fn passed(&self) -> bool {
        self.cases.iter().all(|case| case.passed)
    }
}

/// The accelerator a device list offers: the first backend, in selection preference order,
/// with an f64-capable device.
#[must_use]
pub fn eligible_accelerator(devices: &[DeviceInfo]) -> Option<Backend> {
    Backend::ALL.into_iter().find(|backend| {
        *backend != Backend::Cpu
            && devices
                .iter()
                .any(|device| device.backend == *backend && device.f64)
    })
}

/// The deterministic inputs of the eligible batches.
fn inputs() -> (Vec<f64>, Vec<f64>, [f64; 16], Vec<f64>) {
    // Small integers and binary fractions keep the inputs exact and reproducible.
    let cell = |i: usize| ((i * 7919) % 1031) as f64 / 64.0 - 8.0;
    let a: Vec<f64> = (0..GEMM_SIZE * GEMM_SIZE).map(cell).collect();
    let b: Vec<f64> = (0..GEMM_SIZE * GEMM_SIZE).map(|i| cell(i + 17)).collect();
    let m = [
        0.5, -0.25, 0.125, 3.0, 0.75, 1.5, -2.0, -1.0, 0.0, 0.25, 1.0, 2.5, 0.0, 0.0, 0.0, 1.0,
    ];
    let vectors: Vec<f64> = (0..TRANSFORM_COUNT * 3).map(|i| cell(i + 5)).collect();
    (a, b, m, vectors)
}

/// The outputs of one run of the eligible batches.
struct Outputs {
    product: Vec<f64>,
    transformed: Vec<f64>,
}

fn run_batches(target: Target) -> Result<Outputs, ComputeError> {
    let (a, b, m, vectors) = inputs();
    let mut product = vec![0.0; GEMM_SIZE * GEMM_SIZE];
    Compute::gemm(
        target,
        &a,
        &b,
        &mut product,
        GEMM_SIZE,
        GEMM_SIZE,
        GEMM_SIZE,
    )?;
    let mut transformed = vec![0.0; vectors.len()];
    Compute::transform_vectors(target, &m, &vectors, &mut transformed)?;
    Ok(Outputs {
        product,
        transformed,
    })
}

fn bits_equal(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits())
}

fn describe(batches: &[BatchRecord]) -> String {
    batches
        .iter()
        .map(|batch| format!("{} on {}", batch.kernel, batch.backend))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Judges the recorded batches of an automatically selected run (pure; [`run`] supplies the
/// probe and the records).
#[must_use]
pub fn judge(
    devices: &[DeviceInfo],
    forced: Option<Backend>,
    batches: &[BatchRecord],
    equal: Option<bool>,
) -> Vec<CaseResult> {
    let accelerator = match forced {
        Some(Backend::Cpu) => None,
        Some(backend) => Some(backend),
        None => eligible_accelerator(devices),
    };
    let mut cases = Vec::new();
    let expected_batches = 2;
    let complete = batches.len() == expected_batches;
    match accelerator {
        Some(backend) => {
            let on_accelerator = complete
                && batches.iter().all(|batch| {
                    if UNSUPPORTED_ON_GPU.contains(&batch.kernel) {
                        batch.backend == Backend::Cpu
                    } else {
                        batch.backend == backend
                    }
                });
            cases.push(CaseResult {
                case: "accelerated",
                passed: on_accelerator,
                detail: format!("expected {backend}; ran {}", describe(batches)),
            });
            cases.push(CaseResult {
                case: "equality",
                passed: equal == Some(true),
                detail: match equal {
                    Some(true) => "accelerated results equal the CPU reference bit for bit".into(),
                    Some(false) => "accelerated results differ from the CPU reference".into(),
                    None => "the runs did not complete".into(),
                },
            });
        }
        None => {
            cases.push(CaseResult {
                case: "accelerated",
                passed: false,
                detail: format!(
                    "no eligible accelerator (an f64-capable CUDA or Vulkan device); a CPU-only \
                     run fails the accelerated case; ran {}",
                    describe(batches)
                ),
            });
            cases.push(CaseResult {
                case: "cpu-fallback",
                passed: complete && batches.iter().all(|batch| batch.backend == Backend::Cpu),
                detail: format!("expected cpu; ran {}", describe(batches)),
            });
        }
    }
    cases
}

/// Runs the release check on this machine.
///
/// # Errors
/// A [`ComputeError`] from the CPU reference run (which cannot fail for these inputs) or from
/// selection with an invalid [`Backend::ENV`] value. A failing accelerated run is reported as a
/// failed case, not as an error.
pub fn run() -> Result<ReleaseReport, ComputeError> {
    let devices = crate::probe();
    let forced =
        match std::env::var(Backend::ENV) {
            Ok(value) => Some(Backend::from_env_value(&value).ok_or(
                ComputeError::InvalidInput("CW_COMPUTE_BACKEND must be cpu, cuda or wgpu"),
            )?),
            Err(_) => None,
        };
    let reference = run_batches(Target::Cpu)?;
    record::start();
    let automatic = run_batches(Target::Auto);
    let batches = record::take();
    let equal = automatic.ok().map(|outputs| {
        bits_equal(&outputs.product, &reference.product)
            && bits_equal(&outputs.transformed, &reference.transformed)
    });
    let accelerator = match forced {
        Some(Backend::Cpu) => None,
        Some(backend) => Some(backend),
        None => eligible_accelerator(&devices),
    };
    let cases = judge(&devices, forced, &batches, equal);
    Ok(ReleaseReport {
        devices,
        accelerator,
        batches,
        cases,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn device(backend: Backend, f64: bool) -> DeviceInfo {
        DeviceInfo {
            name: backend.to_string(),
            backend,
            f64,
            rate: 0.0,
        }
    }

    fn ran(backend: Backend) -> Vec<BatchRecord> {
        ["gemm", "transform_vectors"]
            .into_iter()
            .map(|kernel| BatchRecord { kernel, backend })
            .collect()
    }

    #[test]
    fn a_cpu_only_run_fails_the_accelerated_case() {
        let devices = [device(Backend::Cpu, true)];
        let cases = judge(&devices, None, &ran(Backend::Cpu), Some(true));
        assert!(!cases[0].passed);
        assert_eq!(cases[1].case, "cpu-fallback");
        assert!(cases[1].passed);
    }

    #[test]
    fn falling_back_on_a_machine_with_an_accelerator_fails() {
        let devices = [device(Backend::Cpu, true), device(Backend::Cuda, true)];
        let cases = judge(&devices, None, &ran(Backend::Cpu), Some(true));
        assert!(!cases[0].passed);
        let cases = judge(&devices, None, &ran(Backend::Cuda), Some(true));
        assert!(cases.iter().all(|case| case.passed));
        let cases = judge(&devices, None, &ran(Backend::Cuda), Some(false));
        assert!(!cases[1].passed);
    }

    #[test]
    fn devices_without_f64_are_not_accelerators() {
        let devices = [device(Backend::Cpu, true), device(Backend::Wgpu, false)];
        assert_eq!(eligible_accelerator(&devices), None);
        let devices = [
            device(Backend::Cpu, true),
            device(Backend::Wgpu, true),
            device(Backend::Cuda, true),
        ];
        assert_eq!(eligible_accelerator(&devices), Some(Backend::Cuda));
    }

    #[test]
    fn an_incomplete_run_fails() {
        let devices = [device(Backend::Cpu, true)];
        let cases = judge(&devices, None, &ran(Backend::Cpu)[..1], None);
        assert!(!cases[1].passed);
    }

    #[test]
    fn the_check_records_the_cpu_when_the_cpu_is_forced_or_alone() {
        // Without a GPU feature the only device is the CPU, so the automatic run records it.
        if cfg!(any(feature = "cuda", feature = "wgpu")) {
            return;
        }
        let report = run().expect("the check runs");
        assert_eq!(report.batches, ran(Backend::Cpu));
        assert_eq!(report.cases[1].case, "cpu-fallback");
        assert!(report.cases[1].passed);
        assert!(!report.passed());
    }
}
