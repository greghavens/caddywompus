//! Batch linear algebra and vector kernels on the best available backend.
//!
//! Work in progress. So far this crate holds only a CubeCL prototype kernel (a 4x4 affine
//! transform of f64 points) behind the `cuda` and `wgpu` features, used to check that CubeCL
//! runs f64 kernels on CUDA and on Vulkan (SPIR-V). The CPU reference, routing and the batch
//! API are still to come.
#[cfg(any(feature = "cuda", feature = "wgpu"))]
#[allow(missing_docs, clippy::missing_panics_doc)]
pub mod proto {
    use cubecl::prelude::*;

    #[cube(launch_unchecked)]
    pub fn xform(m: &[f64], p: &[f64], out: &mut [f64], n: usize) {
        let i = ABSOLUTE_POS;
        if i < n {
            let x = p[3 * i];
            let y = p[3 * i + 1];
            let z = p[3 * i + 2];
            out[3 * i] = m[0] * x + m[1] * y + m[2] * z + m[3];
            out[3 * i + 1] = m[4] * x + m[5] * y + m[6] * z + m[7];
            out[3 * i + 2] = (m[8] * x + m[9] * y + m[10] * z + m[11]).sqrt();
        }
    }

    pub fn run(device: &cubecl::Device) -> Vec<f64> {
        let client = device.client();
        println!(
            "{} f64={:?}",
            client.name(),
            client
                .properties()
                .supports_type(cubecl::ir::ElemType::Float(cubecl::ir::FloatKind::F64))
        );
        let m: Vec<f64> = (0..16).map(|v| v as f64).collect();
        let n = 1000usize;
        let p: Vec<f64> = (0..3 * n).map(|v| v as f64 * 0.5).collect();
        let mh = client.create_from_slice(f64::as_bytes(&m));
        let ph = client.create_from_slice(f64::as_bytes(&p));
        let oh = client.empty(3 * n * 8);
        unsafe {
            xform::launch_unchecked(
                &client,
                CubeCount::Static(n.div_ceil(256) as u32, 1, 1),
                CubeDim::new_1d(256),
                BufferArg::from_raw_parts(mh, 16),
                BufferArg::from_raw_parts(ph, 3 * n),
                BufferArg::from_raw_parts(oh.clone(), 3 * n),
                n,
            )
        };
        let b = client.read_one(oh).unwrap();
        f64::from_bytes(&b).to_vec()
    }
}
