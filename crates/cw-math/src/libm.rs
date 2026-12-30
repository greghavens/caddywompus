//! Elementary functions with a fixed, platform-independent rounding.
//!
//! The standard library's transcendental functions call the platform's C library, whose
//! results can differ in the last bit between systems. The functions here are the fdlibm
//! algorithms (as kept in FreeBSD's msun and musl) written out in Rust, so they give the
//! same bits everywhere; geometry that must reproduce recorded results uses them.
//!
//! The algorithms carry this notice:
//!
//! > Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
//! >
//! > Developed at SunSoft, a Sun Microsystems, Inc. business.
//! > Permission to use, copy, modify, and distribute this
//! > software is freely granted, provided that this notice
//! > is preserved.

/// `(2^-120)`, added to results at the ends of a range so they round as fdlibm does.
const TINY: f64 = f64::from_bits(0x3870_0000_0000_0000);

const PIO2_HI: f64 = f64::from_bits(0x3FF921FB54442D18);
const PIO2_LO: f64 = f64::from_bits(0x3C91A62633145C07);

/// The rational approximation of `(asin(√z)/√z − 1)/z` that `acos` uses.
fn acos_rational(z: f64) -> f64 {
    const P0: f64 = f64::from_bits(0x3FC5555555555555);
    const P1: f64 = f64::from_bits(0xBFD4D61203EB6F7D);
    const P2: f64 = f64::from_bits(0x3FC9C1550E884455);
    const P3: f64 = f64::from_bits(0xBFA48228B5688F3B);
    const P4: f64 = f64::from_bits(0x3F49EFE07501B288);
    const P5: f64 = f64::from_bits(0x3F023DE10DFDF709);
    const Q1: f64 = f64::from_bits(0xC0033A271C8A2D4B);
    const Q2: f64 = f64::from_bits(0x40002AE59C598AC8);
    const Q3: f64 = f64::from_bits(0xBFE6066C1B8D0159);
    const Q4: f64 = f64::from_bits(0x3FB3B8C5B12E9282);
    let p = z * (P0 + z * (P1 + z * (P2 + z * (P3 + z * (P4 + z * P5)))));
    let q = 1.0 + z * (Q1 + z * (Q2 + z * (Q3 + z * Q4)));
    p / q
}

/// Arc cosine in `[0, π]`; NaN outside `[−1, 1]`.
#[must_use]
pub fn acos(x: f64) -> f64 {
    let hx = (x.to_bits() >> 32) as u32;
    let ix = hx & 0x7fff_ffff;
    let negative = hx >> 31 != 0;
    if ix >= 0x3ff0_0000 {
        let lx = x.to_bits() as u32;
        if ((ix - 0x3ff0_0000) | lx) == 0 {
            return if negative { 2.0 * PIO2_HI + TINY } else { 0.0 };
        }
        // Outside [−1, 1] (and NaN): no angle.
        return f64::NAN;
    }
    if ix < 0x3fe0_0000 {
        if ix <= 0x3c60_0000 {
            return PIO2_HI + TINY;
        }
        return PIO2_HI - (x - (PIO2_LO - x * acos_rational(x * x)));
    }
    if negative {
        let z = (1.0 + x) * 0.5;
        let s = z.sqrt();
        let w = acos_rational(z) * s - PIO2_LO;
        return 2.0 * (PIO2_HI - (s + w));
    }
    let z = (1.0 - x) * 0.5;
    let s = z.sqrt();
    let df = f64::from_bits(s.to_bits() & 0xffff_ffff_0000_0000);
    let c = (z - df * df) / (s + df);
    let w = acos_rational(z) * s + c;
    2.0 * (df + w)
}

/// Cosine with fdlibm's rounding (the musl port in the `libm` crate), which reproduces the
/// reference platform's C runtime bit for bit.
#[inline]
#[must_use]
pub fn cos(x: f64) -> f64 {
    ::libm::cos(x)
}

/// Sine with fdlibm's rounding (the musl port in the `libm` crate), which reproduces the
/// reference platform's C runtime bit for bit.
#[inline]
#[must_use]
pub fn sin(x: f64) -> f64 {
    ::libm::sin(x)
}

/// Tangent with fdlibm's rounding (the musl port in the `libm` crate), which reproduces the
/// reference platform's C runtime bit for bit.
#[inline]
#[must_use]
pub fn tan(x: f64) -> f64 {
    ::libm::tan(x)
}

/// Arc tangent in `[−π/2, π/2]` with fdlibm's rounding (the musl port in the `libm` crate),
/// which reproduces the reference platform's C runtime bit for bit.
#[inline]
#[must_use]
pub fn atan(x: f64) -> f64 {
    ::libm::atan(x)
}

/// The angle of `(x, y)` in `[−π, π]` with fdlibm's rounding (the musl port in the `libm`
/// crate), which reproduces the reference platform's C runtime bit for bit.
#[inline]
#[must_use]
pub fn atan2(y: f64, x: f64) -> f64 {
    ::libm::atan2(y, x)
}

/// `x` raised to `y` with the reference platform's C runtime rounding (Arm's
/// optimized-routines `pow` without fused multiply-add).
#[inline]
#[must_use]
pub fn pow(x: f64, y: f64) -> f64 {
    crate::libm_pow::pow(x, y)
}

#[cfg(test)]
mod tests {
    use super::{acos, atan, tan};

    #[test]
    fn acos_ends_and_middle() {
        assert_eq!(acos(1.0), 0.0);
        assert_eq!(acos(-1.0), std::f64::consts::PI);
        assert_eq!(acos(0.0), std::f64::consts::FRAC_PI_2);
        assert!(acos(1.5).is_nan());
        for i in -100..=100 {
            let x = f64::from(i) / 100.0;
            assert!(
                (acos(x) - x.acos()).abs() <= 2.0 * f64::EPSILON * 4.0,
                "{x}"
            );
        }
    }

    /// `cos` and `sin` against the reference platform's C runtime, recorded on angles in
    /// `[0, π]` (input, cos, sin as bit patterns).
    #[test]
    fn cos_and_sin_match_the_recorded_runtime() {
        let cases: [(u64, u64, u64); 12] = [
            (0x3ff04711759da7d2, 0x3fe0d1e4825c5a1b, 0x3feb3915e3bf3e63),
            (0x3fe99bd4de9a5fad, 0x3fe649d202d2e5a8, 0x3fe6f622b655ae97),
            (0x3ff81d1cf2e4a454, 0x3fb04b13deedbb6b, 0x3fefef6428908fd6),
            (0x400305727477fe2e, 0xbfe71b9d56f87e85, 0x3fe622f43a505ffa),
            (0x3ff72769d628b4d3, 0x3fbf94729168b438, 0x3fefc16e37004f33),
            (0x400210142007dc58, 0xbfe44be16cdb9960, 0x3fe8bd6103ef1472),
            (0x3fd7a755ca9d2156, 0x3fedd6d830bedae7, 0x3fd71e6b15d83881),
            (0x3fed790d855b50b2, 0x3fe35c2ecfbbaaff, 0x3fe97aa96454cca8),
            (0x4002127d9df864b2, 0xbfe4535613e35b64, 0x3fe8b74148584f37),
            (0x400540e549cfd42f, 0xbfec4f9e663a4465, 0x3fddd4fc430d1f63),
            (0x400711cf54d13e03, 0xbfeef1144f0a0ab3, 0x3fd052b117f81bb6),
            (0x3fe796e7a85b3dbc, 0x3fe7b1230af1dab0, 0x3fe582a1630dd23e),
        ];
        for (x, c, s) in cases {
            let x = f64::from_bits(x);
            assert_eq!(super::cos(x).to_bits(), c, "cos {x}");
            assert_eq!(super::sin(x).to_bits(), s, "sin {x}");
        }
    }

    /// `pow` against the reference platform's C runtime, recorded on random and special
    /// inputs (base, exponent, result as bit patterns).
    /// `atan` gives the reference runtime's results to the bit, on inputs drawn from the
    /// 2,000,012 recorded.
    #[test]
    fn atan_matches_the_recorded_runtime() {
        let cases: [(u64, u64); 48] = [
            (0xc01f3174775bdbee, 0xbff71796f6dea0f6),
            (0xc01c604c429bc282, 0xbff6e46008b625f4),
            (0x401db4c71a073670, 0x3ff6fdbe70bfb254),
            (0x401daf32c8c7e9b4, 0x3ff6fd589f8fc34f),
            (0xc014094f6f2cd674, 0xbff5fae11ff0a297),
            (0x3fd8e75774070580, 0x3fd7bff8a800dee5),
            (0xbff9d68e703d6580, 0xbff042f7b9fe74cc),
            (0x401ef5100699b360, 0x3ff713a701a6c131),
            (0x40165c9e13125f38, 0x3ff64cf897cad364),
            (0x40231ceabb93d500, 0x3ff776ed19dfb1ae),
            (0xc004e82db5b72322, 0xbff3491005bc7f43),
            (0xc01e7ead025cdc5a, 0xbff70bc29e5c0346),
            (0xbfdd6a089269ba80, 0xbfdb9252d5ad326c),
            (0xc011278d92721226, 0xbff577a9c498968d),
            (0xc02161bc810cfbe1, 0xbff74cbf4cde1875),
            (0xc0139dfdb571548c, 0xbff5ea16acedb45f),
            (0xc014e7c40c94628c, 0xbff61b9e27da2ee2),
            (0x4013a8ace0306c8c, 0x3ff5ebca80bc986a),
            (0xc02389d41181e324, 0xbff78028f22df12e),
            (0x401e29c2580f70a4, 0x3ff705f3ed8d6309),
            (0x40bddc649363e760, 0x3ff9217228ed263e),
            (0xbfa68d566b1cf860, 0xbfa6899bb39d0af7),
            (0x9270cecc90e655c2, 0x9270cecc90e655c2),
            (0x0f35918194738689, 0x0f35918194738689),
            (0x03048603820c36fd, 0x03048603820c36fd),
            (0xf8ea91fecd049e1f, 0xbff921fb54442d18),
            (0xcf41595cbcd01a66, 0xbff921fb54442d18),
            (0x17b5ea41571ec56f, 0x17b5ea41571ec56f),
            (0x0fe8b3989737303b, 0x0fe8b3989737303b),
            (0x1ba047746bd3daa3, 0x1ba047746bd3daa3),
            (0x2db1c72462eef49b, 0x2db1c72462eef49b),
            (0x96d2c8dd6ad984cc, 0x96d2c8dd6ad984cc),
            (0xf45435eff03ff573, 0xbff921fb54442d18),
            (0xbf11323abbbfa659, 0xbf11323abb55b5e6),
            (0x3ff001bf104dfb6b, 0x3fe923ba4c2d3c35),
            (0x3ff0020d6a3e10e2, 0x3fe924089cd0c764),
            (0xbfeff8018e839068, 0xbfe91dfb9bad1c74),
            (0x3ff00254b877b677, 0x3fe9244fe146a458),
            (0x3feff91c972cb3f8, 0x3fe91e8940edddf8),
            (0x3feff96036f687cf, 0x3fe91eab17f71337),
            (0xbff00387d5b96dfa, 0xbfe92582c64c452c),
            (0x6cb6d6e79c1251fc, 0x3ff921fb54442d18),
            (0xcd14302bcb78f2e5, 0xbff921fb54442d18),
            (0x3ff051b835ea317c, 0x3fe972e43cb96921),
            (0xbfe0cd1bb61bbaf5, 0xbfdef14769949b74),
            (0x3fec13ac2a5e732d, 0x3fe70bc8b87b4799),
            (0x3feecfab7cd0dd96, 0x3fe886f48c363c9e),
            (0x3fe2c8bc3a16d8d4, 0x3fe0fc6277ec6175),
        ];
        for (x, want) in cases {
            assert_eq!(atan(f64::from_bits(x)).to_bits(), want, "{x:016x}");
        }
    }

    /// `tan` gives the reference runtime's results to the bit, on inputs drawn from the
    /// 2,000,006 recorded (among them huge arguments and non-finite ones).
    #[test]
    fn tan_matches_the_recorded_runtime() {
        let cases: [(u64, u64); 47] = [
            (0x43c2931aa83b840e, 0x3fea1c2dc5a0a327),
            (0x43d7ec6dfefad59e, 0xbf92e5585c221b77),
            (0x43413d4d3d08f56a, 0xbfe262eff918c527),
            (0xc3d0bef79b6c1d07, 0xbff787ea3c0d22a7),
            (0x3fe7dfe89e2e13a0, 0x3fed93e9d13aec9d),
            (0x3f43e5b2b104ac17, 0x3f43e5b2da0bcbca),
            (0xc0040e52dd184c95, 0x3fe78ecd327ba03d),
            (0x3ff8999784658fd4, 0x403e053c48096db0),
            (0xbffba2661cfe2035, 0x40195fe04b21d136),
            (0xbfe1ad79065aa654, 0xbfe3b9f10ac4aead),
            (0x3f95ab012c6d2ccc, 0x3f95abd526f974b8),
            (0x3f2d4442d4f51b50, 0x3f2d4442dd1e1a3e),
            (0x40069c1d84905c36, 0xbfd4e152dfddf55f),
            (0xbf3541ffff2c0977, 0xbf3542000bae2249),
            (0xbfe10a38c6148035, 0xbfe2db5bd92da817),
            (0x3fe73a2858bcdabc, 0x3fec66281194a3b3),
            (0x3fe35a0b3d4326a0, 0x3fe61da8c681bad6),
            (0x3fe6c254028b662a, 0x3feb92ade1323a1c),
            (0x429c981b0c54824e, 0x3fe612ee8d201f18),
            (0xbfb3de8a2dcf2c00, 0xbfb3e8c7388392bb),
            (0x400475434fb957c0, 0xbfe52a0b7e75b56b),
            (0x3fb551fe5f4310a0, 0x3fb55ea5c5963077),
            (0x3fe3e05b6e5e0640, 0x3fe6e66b788e4ffb),
            (0x3f4e8ada84d9eaf3, 0x3f4e8adb193e135e),
            (0xbfc79bbfbcd999a0, 0xbfc7e13a2f928fd8),
            (0x3ff4c21d2ab445b6, 0x400c8721947b9365),
            (0xbff55a2ed83993ac, 0xc0109ce86f7cc657),
            (0xc005856d08c4825e, 0x3fdf078f1e40f113),
            (0xbf30de614796e839, 0xbf30de614dd6e996),
            (0xbf428595eee97782, 0xbf42859610018a44),
            (0x3fe340864d7265a6, 0x3fe5f8081acca86d),
            (0xc0032fb0f8ae1894, 0x3fed69d741c59bd9),
            (0x42a0d47db42ce3d1, 0xc0135f4ac6fddda7),
            (0xc0015d25d484139a, 0x3ff76724889eae98),
            (0xbf68b0ea9c838400, 0xbf68b0ef82ed45e3),
            (0xbfe1f94e163f08aa, 0xbfe42331c02eed96),
            (0xbfe227cac9b43332, 0xbfe464530331c349),
            (0x4000c8b2c0727ec0, 0xbffb7bd442b986a8),
            (0x3f4cd4cb791af4d1, 0x3f4cd4cbf5ed2ffb),
            (0xbbde500f69bbb6ce, 0xbbde500f69bbb6ce),
            (0x3ff568e2a0456848, 0x4010e0fffd8841a5),
            (0x3feca00666fbfebc, 0x3ff3f010a49f7df4),
            (0x3fcba4d1c82df510, 0x3fcc14efe8e84212),
            (0x40077f70d7837b70, 0xbfca877817a4979d),
            (0x0000000000000000, 0x0000000000000000),
            (0x8000000000000000, 0x8000000000000000),
            (0x0000000000000001, 0x0000000000000001),
        ];
        for (x, want) in cases {
            assert_eq!(tan(f64::from_bits(x)).to_bits(), want, "{x:016x}");
        }
    }

    #[test]
    fn pow_matches_the_recorded_runtime() {
        let cases: [(u64, u64, u64); 88] = [
            (0x40369fdc35a04548, 0xbfca6178949fc4e0, 0x3fe0d35e2de21a6d),
            (0x404164c6d3521b2e, 0xbfd064530fcd7d44, 0x3fd9c93fa716430f),
            (0x402aab2fd83aaf1b, 0x3fc277e576114930, 0x3ff7402b817306c6),
            (0x40240c66ee3c0c6b, 0xbfdd041adc713724, 0x3fd681ee4006a7a0),
            (0x4045205d9e1bdd31, 0x3f8a4ce8ed0b6f00, 0x3ff0c9bb116d9e4c),
            (0x40372b915f62ed64, 0x3fbcd619a4eb5366, 0x3ff6cbe7b1572b6f),
            (0x404122b9e1776246, 0xbfefbb5e16b1238a, 0x3f9ec6f63fafcbed),
            (0x4021b6679fdaaebb, 0x3ffaaa6922d14210, 0x4042f3c84aed3113),
            (0x4021e5a1da87850f, 0x3fb644b262090644, 0x3ff35c32a9d20417),
            (0x40345257c386a0a2, 0x3fce386dcbc0d3dd, 0x400049fe020d038b),
            (0x4048e074ffb5f820, 0x3fe95f5c7c193201, 0x403626b1db7e92cb),
            (0x4037b8616a835550, 0x3fe1c341ec96bd8a, 0x4017318fa7703292),
            (0x3fca813331870635, 0xbfeaf5e1e277cce6, 0x400e262f72a7df63),
            (0x403dedc23f292de3, 0x40018dc957728220, 0x409b154d84705fc3),
            (0x402abd0e943181a4, 0xbfef64db126235b6, 0x3fb41cb9593f7d68),
            (0x40299f02f196b0df, 0xbfedce0f06828064, 0x3fb7cdc740ac3103),
            (0x40253c35037e7451, 0xbf7be86d70ede900, 0x3fef7d30a625c9fc),
            (0x402e6f90164be21e, 0x3fd116b46728fa32, 0x40008cbc5feac3b3),
            (0x403ee1b966ecb8c2, 0x3fbfe1e84b424e2c, 0x3ff886f91e337a21),
            (0x404301272a8e3509, 0xbfe1b9a97334db88, 0x3fc11077524e3b58),
            (0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
            (0x7ff0000000000000, 0xc090ca0000000000, 0x0000000000000000),
            (0x3fefffffffffffff, 0x7ff8000000000000, 0x7ff8000000000000),
            (0x0f707ca804959801, 0xbfde27f1383d67e0, 0x56c89d3a184b8ef7),
            (0x2c689aa31285aa10, 0x4016000000000000, 0x0000000000000000),
            (0xb9a228891d679f5c, 0xc06ca00000000000, 0xfff0000000000000),
            (0x2485ba0c51e8533c, 0x4062a00000000000, 0x0000000000000000),
            (0x2215cdbd31bf0cf9, 0x3fea31b19b4a0228, 0x27810a4f50e5b6d2),
            (0xbff92cc15d828408, 0x3fff78bb494e47b4, 0xfff8000000000000),
            (0x52105b4f87fab9c0, 0xc075900000000000, 0x0000000000000000),
            (0xb6acf85c58342f30, 0x4004000000000000, 0xfff8000000000000),
            (0x01e54cbd8fdcb4da, 0xc0830a82ed6324ce, 0x7ff0000000000000),
            (0x16baffc5a7ef7dc8, 0xbff8000000000000, 0x7dbd3263ce58ce07),
            (0xc00ec8e79720e552, 0xc060e00000000000, 0xaf8744ee1ce82e00),
            (0x4856b7bab22dc94b, 0x3ffa6d824473a36c, 0x4dd1f99aa6ed94d4),
            (0x943fd62790e95cda, 0xc0642a7bb25fdb04, 0xfff8000000000000),
            (0xf2829551e0a4c08b, 0xc080830ef748aada, 0xfff8000000000000),
            (0xf2ebb1355d9d16f2, 0x3f963bc2a588a900, 0xfff8000000000000),
            (0xc020ce9e52cc854c, 0xc062400000000000, 0x23e8d4f18b464103),
            (0x816e460f640214c3, 0x3feb76cb90e51544, 0xfff8000000000000),
            (0x0f9f90c44eee3ea0, 0x408b5b927cae8940, 0x0000000000000000),
            (0x4015b3f900369bec, 0x4065695d88cdf710, 0x5a0e5b37bae1867c),
            (0x905e3560d6a27212, 0xc06c200000000000, 0xfff0000000000000),
            (0xc00fe9a15841b154, 0xc0911ede8299724a, 0xfff8000000000000),
            (0x5e378a7ceee9a236, 0x3ff8000000000000, 0x6d5c8dfc1a36e8d1),
            (0x685e538a5154345c, 0xc04c800000000000, 0x0000000000000000),
            (0xae7d06215f5dffc8, 0xc00c000000000000, 0xfff8000000000000),
            (0x8000000000000001, 0x3ff8000000000000, 0xfff8000000000000),
            (0x34c8de1c7f3a4840, 0xc04d000000000000, 0x7ff0000000000000),
            (0x4020f0d16a3d03b8, 0xc0901a5f30279b35, 0x0000000000000000),
            (0x74dea6d30e41e633, 0x4085ee9b91b78baa, 0x7ff0000000000000),
            (0xc017f0cc9674dd54, 0xc00c000000000000, 0xfff8000000000000),
            (0x4420afe85fd83f54, 0xc0781e3a85487724, 0x0000000000000000),
            (0x6da6967c3f991f9e, 0xc075600000000000, 0x0000000000000000),
            (0xc019d11505be7b36, 0x3fe0000000000000, 0xfff8000000000000),
            (0x400222055f4403fc, 0xc00c000000000000, 0x3fad345add702fa2),
            (0xd3273a5654fa52a4, 0xbfe26fd2d1d57d38, 0xfff8000000000000),
            (0x528a5d08f4b81d24, 0x4012000000000000, 0x7ff0000000000000),
            (0x79cebd2322340b58, 0x4063e00000000000, 0x7ff0000000000000),
            (0x401f4ef986132d78, 0x3fcadeb5d4197f60, 0x3ff8a4cb355891a2),
            (0x4f4c751d1e0d26b8, 0x406a600000000000, 0x7ff0000000000000),
            (0xbfe5341101800de0, 0x40771a8351823c10, 0xfff8000000000000),
            (0xe66617aa457a2ea0, 0xc00c000000000000, 0xfff8000000000000),
            (0x60f64b97aa6f8486, 0x3ff3c937e0043812, 0x68c71b3f7c6cdec4),
            (0xa9fc9cc4d8901f6b, 0xc073700000000000, 0xfff0000000000000),
            (0x131cde76cbe0e1da, 0xbfea730029dc4d38, 0x64faebb5e6ffa087),
            (0xbdd73565f2ce1780, 0x406cc00000000000, 0x0000000000000000),
            (0x03bda7021136c604, 0x3ff8000000000000, 0x0000000000000000),
            (0xf9e0c4f412c2aef0, 0x40880858ee0d9b80, 0xfff8000000000000),
            (0xc01c78eb7f1e1644, 0xbfedab6602935358, 0xfff8000000000000),
            (0xd4f8b9e0318d23d4, 0xbfc61b9ca68d8030, 0xfff8000000000000),
            (0x2638fc337bd94279, 0x3fe1de42bf0c0a00, 0x3193c76337c6dcea),
            (0xc0119cc9223958f7, 0xc075100000000000, 0x92e3f0eddddbd0c5),
            (0x5b71815607321b1a, 0xbfe3bf99f2a1a7f8, 0x2ef4ce1657c525a4),
            (0xc00fe3d6502a84ea, 0x40809b556bca8862, 0xfff8000000000000),
            (0xbfbfdf3a5305d980, 0x3fdd27be7d6b4ae0, 0xfff8000000000000),
            (0x4002f51d85474a00, 0xc070800000000000, 0x2b651e3b76bad5ae),
            (0x6564179ea4eb4a8a, 0xc08d174aaee27ea0, 0x0000000000000000),
            (0xf1c939b7c66006f6, 0x405da260da62c680, 0xfff8000000000000),
            (0x4020180b68b03e64, 0x407e3550589c7f48, 0x7ff0000000000000),
            (0x1b55b1e7a1d6bbc8, 0xc074b00000000000, 0x7ff0000000000000),
            (0x4019a313f8877060, 0x408a97d9f4d36ddc, 0x7ff0000000000000),
            (0xbff9ebca161846c0, 0xbfebbad8297ae700, 0xfff8000000000000),
            (0x35e79147b2699014, 0xc012000000000000, 0x6d0faf5dc3d2b2d1),
            (0xc4b035970b27895a, 0x400c000000000000, 0xfff8000000000000),
            (0xc010a15a7a6fd794, 0xbff376da51b68ed6, 0xfff8000000000000),
            (0x2c88df7809d09fb8, 0x408e7c06b41d0244, 0x0000000000000000),
            (0xa977b3c728e81c68, 0xc00c000000000000, 0xfff8000000000000),
        ];
        for (x, y, r) in cases {
            let (x, y) = (f64::from_bits(x), f64::from_bits(y));
            assert_eq!(super::pow(x, y).to_bits(), r, "pow({x:e}, {y:e})");
        }
    }
}
