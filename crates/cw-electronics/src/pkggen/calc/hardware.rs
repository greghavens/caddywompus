//! Mechanical mounts with optional plated pads and stitching vias.
use super::super::footprint::{Hole, Smd};
use super::*;
pub(super) struct Hardware(pub Base);
impl Hardware {
    fn snap(&self) -> bool {
        self.0.pkg_type == "snap_lock"
    }
    fn post(&self) -> bool {
        self.0.pkg_type == "male_female_standoff"
    }
}
impl Calculator for Hardware {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let mut out = Vec::new();
        let u = &self.0.ui;
        let hole = u.f("holeDiameter")?;
        let body = u.f("bodyWidthMax")?;
        let stroke = ipc::SILK_STROKE_WIDTH;
        let pad = !self.snap() && u.b("withPad")?;
        if !pad || !u.b("plated")? {
            out.push(
                Hole {
                    x: 0.,
                    y: 0.,
                    drill: hole,
                }
                .into(),
            )
        }
        if pad {
            let diameter = u.f("padDiameter")?;
            if u.b("plated")? {
                let mut p = Pad::new(0., 0., diameter, hole);
                p.name = "1".into();
                p.shape = u.s("padShape")?.into();
                out.push(p.into())
            } else {
                for layer in [1, 16] {
                    let mut p = Smd::new(0., 0., diameter, diameter);
                    p.name = "1".into();
                    p.layer = layer;
                    p.cream = Some("no".into());
                    p.roundness = Some(Num::Int(if u.is("padShape", "Round")? { 100 } else { 0 }));
                    out.push(p.into())
                }
            }
            if u.b("withVia")? {
                let count = u.i("viaCount")?;
                if !(1..=65536).contains(&count) {
                    return Err(GenError::BadValue("viaCount".into()));
                }
                let relief = Value::Str(if u.b("viaThermalRelief")? {
                    "yes".into()
                } else {
                    "no".into()
                });
                build_footprint_mounting_hole_vias(
                    &mut out,
                    count,
                    u.f("viaDiameter")?,
                    u.f("viaCenterOffset")?,
                    &relief,
                    u.i("densityLevel")?,
                )?
            }
            build_silkscreen_mounting_hole(&mut out, u, diameter, u.req("padShape")?, body)?
        } else if self.snap() {
            out.push(
                Circle::new(
                    0.,
                    0.,
                    stroke,
                    silkscreen_body_width(u, u.req("silkscreenMappingTypeToBody")?)? / 2.,
                )
                .into(),
            )
        }
        let mut circle = Circle::new(0., 0., stroke, body / 2.);
        circle.layer = 51;
        out.push(circle.into());
        build_footprint_text_default(&mut out, Some(0.))?;
        Ok(out)
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let u = &self.0.ui;
        let mut m = Record::new();
        m.set("A", u.req("bodyHeightMax")?.clone());
        if self.snap() {
            m.set("A1", u.req("boardThickness")?.clone())
        }
        m.set("E", u.req("bodyWidthMax")?.clone());
        if self.snap() {
            m.set("L1", u.req("lockHeightMax")?.clone());
            m.set("H", u.req("holeDiameter")?.clone());
            m.set("E1", u.req("lockWidth")?.clone());
        } else if self.post() {
            m.set("L", u.req("innerThreadDepth")?.clone());
            m.set("L1", u.req("postThreadDepth")?.clone());
            m.set("body", u.s("bodyShape")?.to_lowercase());
            for prefix in ["inner", "post"] {
                for key in ["Type", "Designation", "Class"] {
                    let k = format!("{prefix}Thread{key}");
                    m.set(&k, u.req(&k)?.clone())
                }
            }
        } else {
            m.set("body", u.s("bodyShape")?.to_lowercase());
            m.set("thread", i64::from(u.b("hasThread")?));
            if u.b("hasThread")? {
                for k in [
                    "threadType",
                    "threadDesignation",
                    "threadClass",
                    "threadSize",
                ] {
                    m.set(k, u.req(k)?.clone())
                }
                m.set("partial", i64::from(u.b("hasPartialThread")?));
                if u.b("hasPartialThread")? {
                    m.set("L", u.req("threadDepth")?.clone())
                }
            } else {
                m.set("H", u.req("holeDiameter")?.clone())
            }
        }
        Ok(m)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let dim = |k| Ok::<_, GenError>((u.f(k)? * 1000.).round() as i64);
        let body = dim("bodyWidthMax")?;
        let h = dim("bodyHeightMax")?;
        if self.snap() {
            return Ok(format!(
                "SNAPLOCK_LOCK-IN_{body}X{h}_{}_MTGNPH{}",
                dim("boardThickness")?,
                dim("holeDiameter")?
            ));
        }
        let kind = if self.post() { "MALE-FEMALE" } else { "FEMALE" };
        let thread = if self.post() {
            u.s("innerThreadDesignation")?.into()
        } else if u.b("hasThread")? {
            u.s("threadDesignation")?.into()
        } else {
            format!("MTGNPH{}", dim("holeDiameter")?)
        };
        Ok(format!(
            "STANDOFF_{}_{kind}_{body}X{h}_{thread}",
            u.s("bodyShape")?.to_uppercase()
        ))
    }
    fn package_description(&mut self) -> GenResult<String> {
        Ok(format!(
            "{} for {} mm hole",
            self.0.pkg_type.replace('_', " "),
            f2(self.0.ui.f("holeDiameter")? * 10.)
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let mut m = base_metadata(self, false)?;
        m.set(
            "ipcFamily",
            if self.snap() { "SNAPLOCK" } else { "STANDOFF" },
        );
        m.set("pins", "1");
        Ok(m)
    }
}
