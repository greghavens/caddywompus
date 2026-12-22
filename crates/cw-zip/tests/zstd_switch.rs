//! The process-wide switch that gives design files zstd. It lives in its own test binary:
//! turning it off would change the method other tests expect.

use cw_zip::{
    Method, archive_method_for_extension, archive_method_for_path, set_zstd_for_design_files,
    zstd_for_design_files,
};

#[test]
fn turning_the_switch_off_makes_every_package_deflate() {
    assert!(zstd_for_design_files());
    assert_eq!(archive_method_for_path("part.f3d"), Method::Zstd);
    set_zstd_for_design_files(false);
    for ext in ["f3d", "f2d", "f2t", "zip"] {
        assert_eq!(archive_method_for_extension(ext), Method::Deflated, "{ext}");
    }
    assert_eq!(archive_method_for_path("part.f3d"), Method::Deflated);
    set_zstd_for_design_files(true);
    assert_eq!(archive_method_for_path("drawing.f2d"), Method::Zstd);
}
