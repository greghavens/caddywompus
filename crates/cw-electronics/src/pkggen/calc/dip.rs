//! Dual in-line packages and sockets.
use super::super::record::int_of;
use super::*;

pub(super) struct Dip(pub Base);
impl Dip {
    fn socket(&self) -> bool {
        self.0.pkg_type == "dip_socket"
    }
}
impl Calculator for Dip {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let u = &self.0.ui;
        let mut m = Record::new();
        m.set("type", self.0.pkg_type.as_str());
        for (k, v) in [
            ("A", "bodyHeightMax"),
            ("A1", "bodyOffset"),
            ("E1", "bodyWidthMax"),
            ("D", "bodyLengthMax"),
            ("e", "verticalPinPitch"),
            ("b", "terminalWidth"),
            ("L", "terminalLength"),
            ("DPins", "horizontalPadCount"),
            ("c", "terminalThickness"),
        ] {
            m.set(k, u.req(v)?.clone())
        }
        if self.socket() {
            m.set("leadShape", u.req("leadShape")?.clone());
            m.set("d", u.req("horizontalPinPitch")?.clone());
            m.set("E", u.req("bodyWidthMax")?.clone())
        } else {
            m.set("E", u.req("leadSpan")?.clone())
        }
        Ok(m)
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let u = &self.0.ui;
        let count = u.i("horizontalPadCount")?;
        if !(2..=65536).contains(&count) || count % 2 != 0 {
            return Err(GenError::BadValue("horizontalPadCount".into()));
        }
        let pitch = u.f("verticalPinPitch")?;
        let x = u.f(if self.socket() {
            "horizontalPinPitch"
        } else {
            "leadSpan"
        })? / 2.;
        let y = (count / 2 - 1) as f64 * pitch / 2.;
        let width = u.f("terminalWidth")?;
        let diagonal = width.hypot(if self.socket() {
            width
        } else {
            u.f("terminalThickness")?
        });
        let density = u.i("densityLevel")?;
        let (d, h) = if u.b("hasCustomFootprint")? {
            (u.f("customPadDiameter")?, u.f("customHoleDiameter")?)
        } else {
            (
                pad_diameter(density, diagonal, u.f("padToHoleRatio")?)?,
                pad_drill_size(density, diagonal)?,
            )
        };
        let mut out = Vec::new();
        for i in 0..count {
            let side = if i < count / 2 { 1. } else { -1. };
            let mut pad = Pad::new(
                -side * x,
                side * (y - pitch * (i % (count / 2)) as f64),
                d,
                h,
            );
            pad.name = (i + 1).to_string();
            pad.shape = u.s("padShape")?.into();
            out.push(pad.into())
        }
        let map = u.req("silkscreenMappingTypeToBody")?;
        let w = silkscreen_body_width(u, map)?;
        let l = silkscreen_body_length(u, map)?;
        let stroke = ipc::SILK_STROKE_WIDTH;
        let clearance = d / 2. + ipc::SILK_CLEARANCE + stroke / 2.;
        build_silkscreen_pin_one_marker(&mut out, -x, y, d, d, w, true);
        let top = (l / 2.).max(y + clearance);
        for v in [top, -top] {
            let edge = (y + clearance - stroke / 2.).copysign(v);
            let leg = top > y + clearance && (w / 2. - x).abs() < clearance;
            if leg {
                out.push(Wire::new(-w / 2., edge, -w / 2., v, stroke).into())
            }
            out.push(Wire::new(-w / 2., v, w / 2., v, stroke).into());
            if leg {
                out.push(Wire::new(w / 2., v, w / 2., edge, stroke).into())
            }
        }
        if (w / 2. - x).abs() >= clearance {
            for u in [-w / 2., w / 2.] {
                out.push(Wire::new(u, -top, u, top, stroke).into())
            }
        }
        build_assembly_body_outline(
            &mut out,
            u.f("bodyWidthMax")?,
            u.f("bodyLengthMax")?,
            stroke,
        );
        build_footprint_text_default(&mut out, Some(0.0))?;
        Ok(out)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let size = |key| int_of(u.f(key)? * 1000.);
        let kind = if self.socket() { "DIPS" } else { "DIP" };
        let span = size(if self.socket() {
            "bodyWidthMax"
        } else {
            "leadSpan"
        })?;
        let level = if u.b("hasCustomFootprint")? {
            ""
        } else {
            producibility_level_for_pth(u.i("densityLevel")?)
        };
        Ok(format!(
            "{kind}{span}W{}P{}L{}H{}Q{}{level}",
            size("terminalWidth")?,
            size("verticalPinPitch")?,
            size("bodyLengthMax")?,
            size("bodyHeightMax")?,
            u.i("horizontalPadCount")?
        ))
    }
    fn package_description(&mut self) -> GenResult<String> {
        Ok(format!(
            "{}-pin dual in-line {}, {} mm pitch",
            self.0.ui.i("horizontalPadCount")?,
            if self.socket() { "socket" } else { "package" },
            f2(self.0.ui.f("verticalPinPitch")? * 10.)
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let mut m = base_metadata(self, false)?;
        let u = &self.0.ui;
        m.set("ipcFamily", "DIP");
        m.set("pins", u.i("horizontalPadCount")?.to_string());
        m.set("pitch", r4(Num::Float(u.f("verticalPinPitch")? * 10.)));
        let (k, v) = if self.socket() {
            ("pitch2", "horizontalPinPitch")
        } else {
            ("leadSpan", "leadSpan")
        };
        m.set(k, r4(Num::Float(u.f(v)? * 10.)));
        Ok(m)
    }
}
