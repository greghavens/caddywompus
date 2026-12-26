//! Opposing surface mount contacts, including asymmetric terminations.
use super::super::footprint::Smd;
use super::*;
pub(super) struct Discrete(pub Base);
impl Discrete {
    fn kind(&self) -> &str {
        &self.0.pkg_type
    }
    fn family(&self) -> &str {
        self.0
            .ui
            .get("componentFamily")
            .and_then(Value::as_str)
            .unwrap_or("Diode")
    }
    fn land(&self, odd: bool) -> GenResult<(f64, f64, f64)> {
        let u = &self.0.ui;
        if u.b("hasCustomFootprint")? {
            let l = u.f(if odd && u.has("customOddPadLength") {
                "customOddPadLength"
            } else {
                "customPadLength"
            })?;
            let w = u.f(if odd && u.has("customOddPadWidth") {
                "customOddPadWidth"
            } else {
                "customPadWidth"
            })?;
            return Ok((l, w, l + u.f("customPadToPadGap")?));
        }
        let g = match self.kind() {
            "melf" => ipc::MELF,
            "moldedbody" => ipc::MOLDEDBODY,
            "sodfl" => ipc::SMALLOUTLINEFLATLEAD,
            _ if u.f("bodyWidthMax")? >= ipc::CHIP_BODY_LENGTH_TH => ipc::CHIP_GTE,
            _ => ipc::CHIP_LT,
        };
        let density = u.i("densityLevel")?;
        let bounds =
            |k: &str| Ok::<_, GenError>((u.f(&format!("{k}Min"))?, u.f(&format!("{k}Max"))?));
        let (a, b) = bounds(if self.kind() == "sodfl" {
            "horizontalLeadToLeadSpan"
        } else {
            "bodyWidth"
        })?;
        let (c, d) = bounds(if odd && u.has("oddPadWidthMin") {
            "oddPadWidth"
        } else {
            "padWidth"
        })?;
        let (e, f) = bounds(if odd && u.has("oddPadHeightMin") {
            "oddPadHeight"
        } else if u.has("padHeightMin") {
            "padHeight"
        } else {
            "bodyLength"
        })?;
        smd_data(
            u,
            a,
            b,
            c,
            d,
            e,
            f,
            pick(&g.toe, density)?,
            pick(&g.heel, density)?,
            pick(&g.side, density)?,
        )
    }
    fn span(&self) -> GenResult<f64> {
        let key = if self.kind() == "sodfl" {
            "horizontalLeadToLeadSpan"
        } else {
            "bodyWidth"
        };
        Ok((self.0.ui.f(&format!("{key}Min"))? + self.0.ui.f(&format!("{key}Max"))?) / 2.)
    }
}
impl Calculator for Discrete {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let u = &self.0.ui;
        let mut m = Record::new();
        m.set("type", self.kind());
        let mut fields = if self.kind() == "melf" {
            vec![("L", "padWidthMax")]
        } else {
            vec![("A", "bodyHeightMax")]
        };
        match self.kind() {
            "sodfl" => fields.extend([
                ("b", "padHeightMax"),
                ("D", "horizontalLeadToLeadSpanMax"),
                ("E", "bodyLengthMax"),
                ("D1", "bodyWidthMax"),
                ("L", "padWidthMax"),
                ("b1", "oddPadHeightMax"),
                ("L1", "oddPadWidthMax"),
            ]),
            "moldedbody" => fields.extend([
                ("b", "padHeightMax"),
                ("b1", "oddPadHeightMax"),
                ("L", "padWidthMax"),
                ("L1", "oddPadWidthMax"),
                ("D", "bodyWidthMax"),
                ("E", "bodyLengthMax"),
            ]),
            "chip_led" => fields.extend([
                ("A1", "baseHeightMax"),
                ("D", "bodyWidthMax"),
                ("E", "bodyLengthMax"),
                ("L", "padWidthMax"),
                ("d", "domeDiameter"),
            ]),
            "chip" => fields.extend([
                ("D", "bodyWidthMax"),
                ("E", "bodyLengthMax"),
                ("L", "padWidthMax"),
                ("L1", "oddPadWidthMax"),
            ]),
            _ => fields.extend([("D", "bodyWidthMax"), ("E", "bodyLengthMax")]),
        }
        for (k, v) in fields {
            m.set(k, u.req(v)?.clone())
        }
        if matches!(self.kind(), "chip" | "chip_led" | "melf") {
            let color = if self.kind() == "chip_led" {
                i64::from_str_radix(u.s("bodyColor")?.trim_start_matches('#'), 16)
                    .map_err(|_| GenError::BadValue("bodyColor".into()))?
            } else {
                0x0a0a0a
            };
            for (k, n) in [("color_r", 16), ("color_g", 8), ("color_b", 0)] {
                m.set(k, (color >> n) & 255i64)
            }
        }
        if self.kind() == "chip_led" {
            m.set("isRoundLens", i64::from(u.s("lensType")?.contains("Round")))
        }
        if matches!(self.kind(), "moldedbody" | "melf") {
            m.set(
                "isPolarized",
                i64::from(matches!(self.family(), "Diode" | "Polarized Capacitor")),
            )
        }
        Ok(m)
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let u = &self.0.ui;
        let mut out = Vec::new();
        let polarized = matches!(self.kind(), "chip_led" | "sodfl") || self.family() == "Diode";
        let mut y = 0_f64;
        let mut left = 0.;
        let gap = ipc::SILK_CLEARANCE + ipc::SILK_STROKE_WIDTH / 2.;
        let mut inner = f64::INFINITY;
        for odd in [false, true] {
            let (l, w, p) = self.land(odd)?;
            let mut smd = Smd::new(if odd { p / 2. } else { -p / 2. }, 0., l, w);
            smd.name = match (odd, polarized) {
                (false, true) => "C",
                (true, true) => "A",
                (false, false) => "1",
                _ => "2",
            }
            .into();
            smd.roundness = Some(smd_pad_roundness(u)?);
            if !odd {
                left = -(p + l) / 2.
                    - if self.kind() == "chip_led" {
                        ipc::SILK_CLEARANCE
                    } else {
                        gap
                    }
            }
            y = y.max(w / 2. + gap);
            inner = inner.min((p - l) / 2.);
            out.push(smd.into());
        }
        let map = u.req("silkscreenMappingTypeToBody")?;
        let mut x = silkscreen_body_width(u, map)? / 2.;
        y = y.max(silkscreen_body_length(u, map)? / 2.);
        let stroke = ipc::SILK_STROKE_WIDTH;
        if self.kind() == "melf" {
            x = inner
        }
        if !polarized {
            left = -x
        }
        let mut wire = |a, b, c, d| out.push(Wire::new(a, b, c, d, stroke).into());
        if self.kind() == "sodfl" {
            wire(x, y, left, y)
        } else {
            wire(left, y, x, y)
        }
        if polarized {
            wire(left, y, left, -y)
        }
        wire(left, -y, x, -y);
        build_assembly_body_outline(
            &mut out,
            u.f("bodyWidthMax")?,
            u.f("bodyLengthMax")?,
            stroke,
        );
        build_footprint_text_default(&mut out, Some(0.))?;
        Ok(out)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let comp = match self.family() {
            "Resistor" => "RES",
            "Inductor" => "IND",
            "Diode" => "DIO",
            "Fuse" => "FUS",
            "Thermistor" => "TH",
            "Polarized Capacitor" => "CAPP",
            _ => "CAP",
        };
        let prefix = match self.kind() {
            "melf" => format!("{comp}MELF"),
            "sodfl" => "SODFL".into(),
            "moldedbody" => format!("{comp}M"),
            "chip_led" => "LEDC".into(),
            _ => format!("{comp}C"),
        };
        let w = (self.span()? * 100.) as i64;
        let l = ((u.f("bodyLengthMax")? + u.f("bodyLengthMin")?) * 50.) as i64;
        let mut name = format!("{prefix}{}{}", two_digits(w), two_digits(l));
        if self.kind() != "melf" {
            name.push_str(&format!("X{}", (u.f("bodyHeightMax")? * 1000.) as i64))
        }
        if !u.b("hasCustomFootprint")? {
            name.push_str(density_level_for_smd(u.i("densityLevel")?))
        }
        Ok(name)
    }
    fn package_description(&mut self) -> GenResult<String> {
        Ok(format!(
            "{} surface mount, {} mm span",
            self.kind().replace('_', " "),
            f2(self.span()? * 10.)
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let rotated = self.kind() != "melf";
        let mut m = base_metadata(self, rotated)?;
        m.set(
            "ipcFamily",
            match self.kind() {
                "chip_led" => "CHIPLED".into(),
                "moldedbody" => "MOLDED".into(),
                name => name.to_uppercase(),
            },
        );
        m.set("pins", "2");
        if self.kind() == "sodfl" {
            m.set("leadSpan", r4(Num::Float(self.span()? * 10.)))
        }
        Ok(m)
    }
}
