//! Backend enumeration, device probing and selection.

use std::fmt;

use crate::error::ComputeError;

/// A compute backend this crate can run on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Backend {
    /// The CPU reference implementation: always compiled in, deterministic, never fails to
    /// produce a device.
    Cpu,
    /// NVIDIA GPUs through CubeCL's CUDA runtime (driver loaded at run time).
    Cuda,
    /// Vulkan GPUs through CubeCL's wgpu runtime with the SPIR-V compiler (the wgpu path with
    /// f64 support; MSL/Metal has no f64 and falls back to CPU).
    Wgpu,
}

impl Backend {
    /// Name of the environment variable that overrides backend selection.
    pub const ENV: &str = "CW_COMPUTE_BACKEND";

    /// The backend named by the value of [`Backend::ENV`] (`cpu`, `cuda` or `wgpu`).
    pub fn from_env_value(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "cpu" => Some(Self::Cpu),
            "cuda" => Some(Self::Cuda),
            "wgpu" => Some(Self::Wgpu),
            _ => None,
        }
    }

    /// All backends, in selection preference order: CUDA first, then wgpu, then CPU.
    pub const ALL: [Self; 3] = [Self::Cuda, Self::Wgpu, Self::Cpu];
}

impl fmt::Display for Backend {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Cpu => "cpu",
            Self::Cuda => "cuda",
            Self::Wgpu => "wgpu",
        })
    }
}

/// Which backend a compute call should use.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Target {
    /// Resolve from [`Backend::ENV`]; when unset, probe the machine and pick the best device
    /// (first f64-capable CUDA device, then the first f64-capable wgpu device, then CPU).
    Auto,
    /// The CPU reference, always (the deterministic mode).
    Cpu,
    /// Force a CUDA device (per-call override).
    Cuda,
    /// Force a wgpu/Vulkan device (per-call override).
    Wgpu,
}

/// What probing found about one device.
#[derive(Clone, Debug, PartialEq)]
pub struct DeviceInfo {
    /// Runtime-reported device name, or `cpu` for the reference backend.
    pub name: String,
    /// Backend the device belongs to.
    pub backend: Backend,
    /// True when the device computes f64 natively. All cw-compute kernels are f64, so a device
    /// without f64 is skipped by selection.
    pub f64: bool,
    /// Relative throughput against the CPU baseline (CPU baseline = 1.0), in "CPU-times".
    /// Probing does not measure throughput and leaves GPU devices at 0.0 ("not measured");
    /// the criterion benches are the place to fill it in. Used only to break ties between
    /// devices of the same backend, never to reject a device.
    pub rate: f64,
}
/// Every Vulkan GPU, in this crate's wgpu device order: discrete GPUs by index, then
/// integrated GPUs by index, each kind until its first missing index (the runtime reports an
/// index past the end of what the machine has as a miss, so there is no fixed device limit).
/// Software rasterizers (`llvmpipe` and friends, the CPU kind) are not GPU compute devices and
/// are left out.
#[cfg(feature = "wgpu")]
fn vulkan_devices() -> Vec<(String, cubecl::Device)> {
    use cubecl::device::WgpuDeviceKind as K;
    let mut out = Vec::new();
    for (label, kind) in [
        ("vulkan-discrete", K::DiscreteGpu as fn(usize) -> K),
        ("vulkan-integrated", K::IntegratedGpu as fn(usize) -> K),
    ] {
        for i in 0.. {
            let Ok(device) = cubecl::Device::vulkan(kind(i)) else {
                break;
            };
            out.push((format!("{label}{i}"), device));
        }
    }
    out
}

/// Probe every device this build can reach: always the CPU reference, plus each CUDA device
/// (with the `cuda` feature) and each Vulkan device (with the `wgpu` feature).
///
/// Vulkan software rasterizers (`llvmpipe` and friends, reported by wgpu as a CPU-kind device)
/// are excluded: they are not GPU compute devices. Device creation can panic on driver
/// problems, so each `client()` call is wrapped in `catch_unwind`; a device that panics is
/// reported with `f64: false` and a name marking the failed probe.
///
/// The `catch_unwind` guard only protects builds whose panic strategy unwinds. Under a
/// `panic = "abort"` profile — the workspace release profile — a driver panic during probing
/// terminates the process instead of being caught and skipped.
pub fn probe() -> Vec<DeviceInfo> {
    #[allow(unused_mut)] // `mut` is only used when a GPU feature is on
    let mut out = vec![DeviceInfo {
        name: "cpu".to_owned(),
        backend: Backend::Cpu,
        f64: true,
        rate: 1.0,
    }];
    #[cfg(feature = "cuda")]
    out.extend(probe_cuda());
    #[cfg(feature = "wgpu")]
    out.extend(probe_wgpu());
    out
}

/// Query one device's client for name and f64 support, catching runtime panics.
#[cfg(any(feature = "cuda", feature = "wgpu"))]
fn query_device(backend: Backend, fallback_name: String, device: cubecl::Device) -> DeviceInfo {
    use cubecl::prelude::*;
    let probed = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let client = device.client();
        DeviceInfo {
            name: client.name().to_owned(),
            backend,
            f64: client
                .properties()
                .supports_type(ElemType::Float(cubecl::ir::FloatKind::F64)),
            rate: 0.0,
        }
    }));
    probed.unwrap_or(DeviceInfo {
        name: format!("{fallback_name} (probe failed)"),
        backend,
        f64: false,
        rate: 0.0,
    })
}

#[cfg(feature = "cuda")]
fn probe_cuda() -> Vec<DeviceInfo> {
    // Preload before enumerating: `Device::cuda` dlopens the driver itself, and a driver
    // outside the default loader search path would be rejected before `CW_CUDA_LIB_DIR`
    // takes effect.
    crate::gpu::preload_cuda_libs();
    let mut out = Vec::new();
    // Every index until the runtime reports the first missing one: no fixed device limit.
    for i in 0.. {
        let Ok(device) = cubecl::Device::cuda(i) else {
            break;
        };
        out.push(query_device(Backend::Cuda, format!("cuda{i}"), device));
    }
    out
}

#[cfg(feature = "wgpu")]
fn probe_wgpu() -> Vec<DeviceInfo> {
    vulkan_devices()
        .into_iter()
        .map(|(name, device)| query_device(Backend::Wgpu, name, device))
        .collect()
}

/// A chosen device plus what probing knows about it.
pub struct Selected {
    /// The backend the kernels will run on.
    pub backend: Backend,
    /// Probing information for the chosen device.
    pub info: DeviceInfo,
    /// The runtime client to launch kernels on, `None` for the CPU reference.
    #[cfg(any(feature = "cuda", feature = "wgpu"))]
    pub client: Option<cubecl::client::Client>,
}

impl fmt::Debug for Selected {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // The runtime client is opaque; report the backend and probing info only.
        f.debug_struct("Selected")
            .field("backend", &self.backend)
            .field("info", &self.info)
            .finish_non_exhaustive()
    }
}

/// Pick the device to run on for a target, applying [`Backend::ENV`] for [`Target::Auto`] and
/// `CW_COMPUTE_DEVICE_INDEX` for the device index within the chosen backend.
///
/// # Errors
/// [`ComputeError::BackendNotCompiled`] when the target's backend feature is off,
/// [`ComputeError::NoDevice`] when no device of the backend exists (or none answered probing),
/// [`ComputeError::Device`] when the chosen device fails to initialize, and
/// [`ComputeError::InvalidInput`] when [`Backend::ENV`] holds an unknown value.
pub fn select(target: Target) -> Result<Selected, ComputeError> {
    match target {
        Target::Auto => match std::env::var(Backend::ENV) {
            Ok(value) => match Backend::from_env_value(&value) {
                Some(b) => select_backend(Target::from(b)),
                None => Err(ComputeError::InvalidInput(
                    "CW_COMPUTE_BACKEND must be cpu, cuda or wgpu",
                )),
            },
            Err(_) => select_auto(),
        },
        t => select_backend(t),
    }
}

impl Target {
    fn from(backend: Backend) -> Self {
        match backend {
            Backend::Cpu => Self::Cpu,
            Backend::Cuda => Self::Cuda,
            Backend::Wgpu => Self::Wgpu,
        }
    }
}

/// The device index from `CW_COMPUTE_DEVICE_INDEX` (0 when unset or unparsable).
fn env_device_index() -> usize {
    std::env::var(crate::Compute::DEVICE_INDEX_ENV)
        .ok()
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(0)
}

fn select_backend(target: Target) -> Result<Selected, ComputeError> {
    match target {
        Target::Cpu => Ok(Selected {
            backend: Backend::Cpu,
            info: DeviceInfo {
                name: "cpu".to_owned(),
                backend: Backend::Cpu,
                f64: true,
                rate: 1.0,
            },
            #[cfg(any(feature = "cuda", feature = "wgpu"))]
            client: None,
        }),
        Target::Auto => Err(ComputeError::InvalidInput(
            "internal: Auto target reached select_backend unresolved",
        )),
        Target::Cuda => select_gpu(Backend::Cuda, env_device_index()),
        Target::Wgpu => select_gpu(Backend::Wgpu, env_device_index()),
    }
}

#[cfg(not(any(feature = "cuda", feature = "wgpu")))]
fn select_gpu(backend: Backend, index: usize) -> Result<Selected, ComputeError> {
    let _ = (backend, index);
    Err(ComputeError::BackendNotCompiled(backend))
}

#[cfg(any(feature = "cuda", feature = "wgpu"))]
fn select_gpu(backend: Backend, index: usize) -> Result<Selected, ComputeError> {
    let compiled = match backend {
        Backend::Cuda => cfg!(feature = "cuda"),
        Backend::Wgpu => cfg!(feature = "wgpu"),
        Backend::Cpu => true,
    };
    if !compiled {
        return Err(ComputeError::BackendNotCompiled(backend));
    }
    #[cfg(feature = "cuda")]
    if backend == Backend::Cuda {
        // Preload before opening: `Device::cuda` dlopens the driver itself, and a driver
        // outside the default loader search path would be rejected before `CW_CUDA_LIB_DIR`
        // takes effect.
        crate::gpu::preload_cuda_libs();
    }
    let device = open_device(backend, index)?;
    // `catch_unwind` only catches in builds that unwind; under the workspace release
    // profile (`panic = "abort"`) a driver panic here terminates the process.
    let client = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| device.client()))
        .map_err(|_| ComputeError::Device(format!("{backend} client creation panicked")))?;
    use cubecl::prelude::*;
    let info = DeviceInfo {
        name: client.name().to_owned(),
        backend,
        f64: client
            .properties()
            .supports_type(ElemType::Float(cubecl::ir::FloatKind::F64)),
        rate: 0.0,
    };
    if !info.f64 {
        return Err(ComputeError::NoDevice(backend));
    }
    Ok(Selected {
        backend,
        info,
        client: Some(client),
    })
}

/// Open device number `index` of a backend, in the backend's own indexing order: CUDA indexes
/// GPUs; wgpu walks discrete GPUs first, then integrated GPUs (software rasterizers excluded).
#[cfg(any(feature = "cuda", feature = "wgpu"))]
fn open_device(backend: Backend, index: usize) -> Result<cubecl::Device, ComputeError> {
    match backend {
        Backend::Cuda => {
            cubecl::Device::cuda(index).map_err(|_| ComputeError::NoDevice(Backend::Cuda))
        }
        Backend::Wgpu => {
            #[cfg(feature = "wgpu")]
            {
                vulkan_devices()
                    .into_iter()
                    .nth(index)
                    .map(|(_, device)| device)
                    .ok_or(ComputeError::NoDevice(Backend::Wgpu))
            }
            #[cfg(not(feature = "wgpu"))]
            {
                let _ = index;
                Err(ComputeError::BackendNotCompiled(Backend::Wgpu))
            }
        }
        Backend::Cpu => Err(ComputeError::NoDevice(Backend::Cpu)),
    }
}

/// Selection candidates for [`select_auto`], in preference order: for each GPU backend in
/// [`Backend::ALL`] order (CUDA, then wgpu), every f64-capable device of that backend in probe
/// order. The index is the device's position within its backend's enumeration — the same order
/// [`open_device`] walks — so each candidate can be opened directly. Devices without f64 are
/// skipped as candidates but still advance the index, keeping the positions aligned with
/// [`open_device`]. The CPU reference is not a candidate: it is the final fallback.
fn auto_candidates(devices: &[DeviceInfo]) -> Vec<(Backend, usize)> {
    let mut out = Vec::new();
    for backend in [Backend::Cuda, Backend::Wgpu] {
        for (index, device) in devices.iter().filter(|d| d.backend == backend).enumerate() {
            if device.f64 {
                out.push((backend, index));
            }
        }
    }
    out
}

/// Probe and pick: walk [`auto_candidates`] in order and return the first device that selects;
/// a candidate that fails to open or initialize is skipped in favour of the next one, so an
/// unsuitable device zero no longer hides usable later devices. When `CW_COMPUTE_DEVICE_INDEX`
/// is set, that device is tried first for every backend that has a candidate at that index.
/// The CPU reference always answers, so selection only fails if it cannot be built (it cannot).
fn select_auto() -> Result<Selected, ComputeError> {
    let devices = probe();
    let candidates = auto_candidates(&devices);
    let preferred = std::env::var(crate::Compute::DEVICE_INDEX_ENV)
        .ok()
        .and_then(|v| v.parse::<usize>().ok());
    if let Some(index) = preferred {
        for &(backend, cand) in &candidates {
            if cand != index {
                continue;
            }
            if let Ok(selected) = select_gpu(backend, cand) {
                return Ok(selected);
            }
        }
    }
    for &(backend, index) in &candidates {
        if let Ok(selected) = select_gpu(backend, index) {
            return Ok(selected);
        }
    }
    select_backend(Target::Cpu)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn info(name: &str, backend: Backend, f64: bool) -> DeviceInfo {
        DeviceInfo {
            name: name.to_owned(),
            backend,
            f64,
            rate: 0.0,
        }
    }

    /// Candidates walk backends in preference order and keep each device's backend-enumeration
    /// index, so an unsuitable device zero does not hide usable later devices.
    #[test]
    fn auto_candidates_orders_and_keeps_enumeration_indices() {
        let devices = vec![
            info("cpu", Backend::Cpu, true),
            info("cuda0", Backend::Cuda, false),
            info("cuda1", Backend::Cuda, true),
            info("vulkan0", Backend::Wgpu, true),
            info("vulkan1", Backend::Wgpu, false),
            info("vulkan2", Backend::Wgpu, true),
        ];
        assert_eq!(
            auto_candidates(&devices),
            vec![(Backend::Cuda, 1), (Backend::Wgpu, 0), (Backend::Wgpu, 2),]
        );
    }

    /// Without GPU devices there are no candidates; selection falls through to the CPU
    /// reference.
    #[test]
    fn auto_candidates_empty_without_gpu_devices() {
        let devices = vec![info("cpu", Backend::Cpu, true)];
        assert!(auto_candidates(&devices).is_empty());
    }
}
