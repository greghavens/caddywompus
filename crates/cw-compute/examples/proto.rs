fn main() {
    for d in cubecl::Device::enumerate_all() {
        println!("device {d:?}");
    }
    #[cfg(feature = "cuda")]
    for i in 0..2 {
        let d = cubecl::Device::cuda(i).unwrap();
        let t = std::time::Instant::now();
        let v = cw_compute::proto::run(&d);
        println!("cuda{i} {:?} {:?}", &v[..6], t.elapsed());
    }
    #[cfg(feature = "wgpu")]
    {
        use cubecl::device::WgpuDeviceKind as K;
        for k in [K::DiscreteGpu(0), K::DiscreteGpu(1), K::IntegratedGpu(0)] {
            let d = cubecl::Device::vulkan(k.clone()).unwrap();
            let t = std::time::Instant::now();
            let v = cw_compute::proto::run(&d);
            println!("vulkan {k:?} {:?} {:?}", &v[..6], t.elapsed());
        }
    }
}
