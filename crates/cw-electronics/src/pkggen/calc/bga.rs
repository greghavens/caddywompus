//! Ball grid arrays with diameter-dependent landing goals.
use super::super::footprint::Smd;
use super::*;
pub(super) struct Bga(pub Base);
fn row(mut n: usize) -> String {
    let letters = b"ABCDEFGHJKLMNPRTUVWY";
    let mut r = String::new();
    loop {
        r.insert(0, letters[n % letters.len()] as char);
        if n < letters.len() {
            return r;
        }
        n = n / letters.len() - 1;
    }
}
impl Bga {
    fn diameter(&self) -> GenResult<f64> {
        let u = &self.0.ui;
        if u.b("hasCustomFootprint")? {
            return u.f("customPadDiameter");
        }
        let nominal = ((u.f("padWidthMax")? + u.f("padWidthMin")?) * 5000.) as i64;
        let table = if u.is("terminalType", "Collapsing Ball")? {
            ipc::BGA_COLLAPSIBLE_BALLDIA
        } else {
            ipc::BGA_NONCOLLAPSIBLE_BALLDIA
        };
        let idx = table
            .partition_point(|(d, _)| *d <= nominal)
            .saturating_sub(1);
        let (d, [ratio, add, step]) = table[idx];
        Ok(((d as f64 * (1. + ratio) / step).round_ties_even() * step + add) / 10000.)
    }
    fn grid(&self) -> GenResult<(i64, i64)> {
        let u = &self.0.ui;
        let (x, y) = (u.i("horizontalPadCount")?, u.i("verticalPadCount")?);
        if x <= 0 || y <= 0 || x.saturating_mul(y) > 100000 {
            return Err(GenError::BadValue("grid size".into()));
        }
        Ok((x, y))
    }
}
impl Calculator for Bga {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let mut out = Vec::new();
        let u = &self.0.ui;
        let (nx, ny) = self.grid()?;
        let d = self.diameter()?;
        let (dx, dy) = (u.f("horizontalPinPitch")?, u.f("verticalPinPitch")?);
        let (x0, y0) = (-(nx - 1) as f64 * dx / 2., (ny - 1) as f64 * dy / 2.);
        for j in 0..ny {
            let prefix = row(j as usize);
            for i in 0..nx {
                let mut p = Smd::new(x0 + i as f64 * dx, y0 - j as f64 * dy, d, d);
                p.roundness = Some(Num::Int(100));
                p.thermals = Some("no".into());
                p.name = format!("{prefix}{}", i + 1);
                out.push(p.into())
            }
        }
        let map = u.req("silkscreenMappingTypeToBody")?;
        let w = silkscreen_body_width(u, map)?;
        let h = silkscreen_body_length(u, map)?;
        build_silkscreen_pin_one_marker(&mut out, x0, y0, d, d, w, true);
        let s = ipc::SILK_STROKE_WIDTH;
        for (x, y) in [(-1., 1.), (1., 1.), (-1., -1.), (1., -1.)] {
            let (a, b) = (w * x / 2., h * y / 2.);
            out.push(Wire::new(a, b, a / 2., b, s).into());
            out.push(Wire::new(a, b, a, b / 2., s).into())
        }
        build_assembly_body_outline(&mut out, u.f("bodyWidthMax")?, u.f("bodyLengthMax")?, s);
        build_footprint_text_default(&mut out, Some(0.))?;
        Ok(out)
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let u = &self.0.ui;
        let mut m = Record::new();
        m.set("type", "bga");
        for (k, v) in [
            ("A", "bodyHeightMax"),
            ("b", "padWidthMax"),
            ("E", "bodyWidthMax"),
            ("D", "bodyLengthMax"),
            ("d", "horizontalPinPitch"),
            ("e", "verticalPinPitch"),
            ("DPins", "horizontalPadCount"),
            ("EPins", "verticalPadCount"),
        ] {
            m.set(k, u.req(v)?.clone())
        }
        Ok(m)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let (x, y) = self.grid()?;
        let kind = if u.is("terminalType", "Collapsing Ball")? {
            "C"
        } else {
            "N"
        };
        let pitch = (u.f("verticalPinPitch")? * 1000.) as i64;
        let l = ((u.f("bodyLengthMax")? + u.f("bodyLengthMin")?) * 500.) as i64;
        let w = ((u.f("bodyWidthMax")? + u.f("bodyWidthMin")?) * 500.) as i64;
        let h = (u.f("bodyHeightMax")? * 1000.) as i64;
        Ok(format!("BGA{}{kind}{pitch}P{x}X{y}_{l}X{w}X{h}", x * y))
    }
    fn package_description(&mut self) -> GenResult<String> {
        let (x, y) = self.grid()?;
        Ok(format!(
            "{x} by {y} ball grid, {} mm lands",
            f2(self.diameter()? * 10.)
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let mut m = base_metadata(self, false)?;
        let (x, y) = self.grid()?;
        let u = &self.0.ui;
        m.set("ipcFamily", "BGA");
        m.set("pins", (x * y).to_string());
        m.set("pitch", r4(Num::Float(u.f("verticalPinPitch")? * 10.)));
        m.set("pitch2", r4(Num::Float(u.f("horizontalPinPitch")? * 10.)));
        Ok(m)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn grid_letters_skip_ambiguous_labels() {
        assert_eq!([row(7), row(8), row(20)], ["H", "J", "AA"])
    }
}
