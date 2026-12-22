//! Gate wiring: every dependency the dispatch mandates for this crate is referenced at
//! least once, so the `unused_crate_dependencies` lint stays quiet and the dependency
//! list cannot silently rot. Real behaviour tests land with each module.

#[test]
fn dependencies_are_wired() {
    // cw-brep: the body type the sheet-metal features consume and produce.
    let _: fn(&cw_brep::BRepBody) = |_| {};
    // cw-features: the feature-class enum the sheet-metal features model.
    let _ = cw_features::FeatureClass::Extrude;
    // cw-topology: an empty topology constructible at zero cost.
    let _topology = cw_topology::Topology::new();
    // cw-geom: the surface-type enum used for face classification.
    let _: fn(cw_geom::SurfaceType) = |_| {};
    // cw-math: the per-thread kernel resabs is the sheet-metal tolerance window's source.
    assert!(cw_math::tolerance::kernel::resabs() > 0.0);
    // cw-units: the simple-unit enum the rule units (mm/in) map onto.
    let _: fn(cw_units::SimpleUnit) = |_| {};
    // cw-expr: the expression value type rule-value expressions evaluate to.
    let _: fn(cw_expr::Value) = |_| {};
}
