//! Backend selection, environment overrides and probing (runs with every feature set).

use cw_compute::{Backend, Compute, ComputeError, Selected, Target};

/// Serializes the environment-variable tests (process-global state).
static ENV_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn set_env(key: &str, value: &str) {
    // SAFETY-free: the lock above serializes all env access between these tests.
    unsafe { std::env::set_var(key, value) };
}

fn clear_env(key: &str) {
    unsafe { std::env::remove_var(key) };
}

/// Probing always reports the CPU reference, with f64 and the baseline rate.
#[test]
fn probe_includes_cpu() {
    let devices = cw_compute::probe();
    let cpu = devices
        .iter()
        .find(|d| d.backend == Backend::Cpu)
        .expect("cpu device always probed");
    assert_eq!(cpu.name, "cpu");
    assert!(cpu.f64);
    assert_eq!(cpu.rate, 1.0);
}

/// `Target::Cpu` always resolves, no device needed.
#[test]
fn select_cpu_target() {
    let selected: Selected = cw_compute::select(Target::Cpu).expect("cpu select");
    assert_eq!(selected.backend, Backend::Cpu);
    assert!(selected.info.f64);
}

/// An unknown `CW_COMPUTE_BACKEND` value is an error, not a silent fallback.
#[test]
fn unknown_backend_env_is_invalid_input() {
    let _lock = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    set_env(Backend::ENV, "opengl");
    let err = cw_compute::select(Target::Auto).unwrap_err();
    assert!(matches!(err, ComputeError::InvalidInput(_)), "got {err:?}");
    clear_env(Backend::ENV);
}

/// `CW_COMPUTE_BACKEND=cpu` forces the CPU reference for `Target::Auto`.
#[test]
fn backend_env_cpu_forces_cpu() {
    let _lock = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    set_env(Backend::ENV, "cpu");
    let selected = cw_compute::select(Target::Auto).expect("auto select with env");
    assert_eq!(selected.backend, Backend::Cpu);
    clear_env(Backend::ENV);
}

/// `CW_COMPUTE_BACKEND` values are case-insensitive and trimmed.
#[test]
fn backend_env_is_trimmed_and_case_insensitive() {
    let _lock = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    set_env(Backend::ENV, "  CPU ");
    let selected = cw_compute::select(Target::Auto).expect("auto select with env");
    assert_eq!(selected.backend, Backend::Cpu);
    clear_env(Backend::ENV);
}

/// Without the env override, `Target::Auto` still resolves to some backend.
#[test]
fn auto_target_resolves_without_env() {
    let _lock = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    clear_env(Backend::ENV);
    let selected = cw_compute::select(Target::Auto).expect("auto select");
    assert!(selected.info.f64, "selected device must support f64");
}

/// Forcing a GPU backend that is not compiled in reports `BackendNotCompiled`.
#[test]
fn uncompiled_gpu_backend_is_reported() {
    #[cfg(not(feature = "cuda"))]
    {
        let err = cw_compute::select(Target::Cuda).unwrap_err();
        assert!(
            matches!(err, ComputeError::BackendNotCompiled(Backend::Cuda)),
            "got {err:?}"
        );
    }
    #[cfg(not(feature = "wgpu"))]
    {
        let err = cw_compute::select(Target::Wgpu).unwrap_err();
        assert!(
            matches!(err, ComputeError::BackendNotCompiled(Backend::Wgpu)),
            "got {err:?}"
        );
    }
}

/// `CW_COMPUTE_DEVICE_INDEX` beyond the device count reports `NoDevice` (GPU features only).
#[test]
fn device_index_env_beyond_devices() {
    let _lock = ENV_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    set_env(Compute::DEVICE_INDEX_ENV, "9999");
    #[cfg(feature = "cuda")]
    {
        let err = cw_compute::select(Target::Cuda).unwrap_err();
        assert!(
            matches!(
                err,
                ComputeError::NoDevice(Backend::Cuda) | ComputeError::Device(_)
            ),
            "got {err:?}"
        );
    }
    #[cfg(feature = "wgpu")]
    {
        let err = cw_compute::select(Target::Wgpu).unwrap_err();
        assert!(
            matches!(
                err,
                ComputeError::NoDevice(Backend::Wgpu) | ComputeError::Device(_)
            ),
            "got {err:?}"
        );
    }
    #[cfg(not(any(feature = "cuda", feature = "wgpu")))]
    {
        // No GPU backend compiled: the index is irrelevant, selection fails on the feature.
        let err = cw_compute::select(Target::Cuda).unwrap_err();
        assert!(
            matches!(err, ComputeError::BackendNotCompiled(_)),
            "got {err:?}"
        );
    }
    clear_env(Compute::DEVICE_INDEX_ENV);
}

/// The facade routes `Target::Cpu` and returns the CPU results (shape validation included).
#[test]
fn facade_cpu_roundtrip() {
    let m = [
        2.0, 0.0, 0.0, 1.0, 0.0, 2.0, 0.0, 1.0, 0.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0,
    ];
    let src = vec![1.0, 2.0, 3.0];
    let mut got = vec![0.0f64; 3];
    Compute::transform_points(Target::Cpu, &m, &src, &mut got).expect("facade");
    // Row-major: x' = 2*1 + 1 = 3, y' = 2*2 + 1 = 5, z' = 2*3 + 1 = 7.
    assert_eq!(got, vec![3.0, 5.0, 7.0]);
}
