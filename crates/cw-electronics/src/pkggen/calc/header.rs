//! Vertical and right-angle male and female pin headers.
use super::super::footprint::Smd;
use super::*;
pub(super) struct Header(pub Base);
impl Header {
    fn smd(&self) -> bool {
        self.0.pkg_type.starts_with("surface_mount")
    }
    fn angled(&self) -> bool {
        self.0.pkg_type.contains("right_angle")
    }
    fn socket(&self) -> bool {
        self.0.pkg_type.ends_with("socket") || self.0.pkg_type.ends_with("female")
    }
    fn grid(&self) -> GenResult<(i64, i64)> {
        let u = &self.0.ui;
        let x = u.i("horizontalPadCount")?;
        let y = if self.smd() {
            if u.is("verticalPadCount", "Double Row")? {
                2
            } else {
                1
            }
        } else {
            u.i("verticalPadCount")?
        };
        if x <= 0 || y <= 0 || x.saturating_mul(y) > 100000 {
            return Err(GenError::BadValue("pad count".into()));
        }
        Ok((x, y))
    }
    fn centered(&self) -> GenResult<bool> {
        Ok(!self.0.ui.is("footprintOriginLocation", "Pin 1")?)
    }
}
impl Calculator for Header {
    fn base(&self) -> &Base {
        &self.0
    }
    fn base_mut(&mut self) -> &mut Base {
        &mut self.0
    }
    fn model_data(&mut self) -> GenResult<Record> {
        let u = &self.0.ui;
        let (x, y) = self.grid()?;
        let mut m = Record::new();
        m.set("type", self.0.pkg_type.as_str());
        let origin = i64::from(self.centered()?);
        let mut field = |k: &str, v: &str| -> GenResult<()> {
            m.set(k, u.req(v)?.clone());
            Ok(())
        };
        if self.smd() {
            m.set("cols", x);
            for (k, v) in [
                ("e", "verticalPinPitch"),
                ("d", "horizontalPinPitch"),
                ("b", "padHeightMax"),
                ("D", "bodyLengthMax"),
                ("E", "verticalLeadToLeadSpanMax"),
            ] {
                m.set(k, u.req(v)?.clone())
            }
            if self.angled() {
                for (k, v) in [
                    ("L", "bodyHeightMax"),
                    ("L1", "terminalTailLength1"),
                    ("L2", "terminalPostLength"),
                    ("L3", "terminalTailLength2"),
                    ("footprintOriginLocation", "footprintOriginLocation"),
                ] {
                    m.set(k, u.req(v)?.clone())
                }
                m.set("originLocationId", 1 - origin)
            } else {
                m.set("E1", u.req("bodyWidthMax")?.clone());
                m.set("L", u.req("bodyHeightMax")?.clone());
                m.set(
                    "L1",
                    if u.b("tailLengthOverride")? {
                        u.f("terminalTailLength")?
                    } else {
                        2. * u.f("padHeightMax")?
                    },
                );
                if !self.socket() {
                    m.set("L2", u.req("terminalPostLength")?.clone())
                }
                m.set("originLocationId", origin)
            }
            m.set("rows", y)
        } else {
            for (k, v) in [
                ("DPins", "horizontalPadCount"),
                ("D", "bodyLengthMax"),
                ("EPins", "verticalPadCount"),
                ("b", "terminalWidth"),
                ("d", "horizontalPinPitch"),
                ("e", "verticalPinPitch"),
            ] {
                field(k, v)?
            }
            m.set("originLocationId", origin);
            if self.angled() {
                m.set("E", u.req("bodyHeightMax")?.clone());
                m.set("L", u.req("bodyWidthMax")?.clone());
                m.set("L1", u.req("horizontalTerminalTailLength")?.clone());
                if !self.socket() {
                    m.set("L2", u.req("terminalPostLength")?.clone())
                }
                m.set(
                    if self.socket() { "L2" } else { "L3" },
                    u.req("verticalTerminalTailLength")?.clone(),
                )
            } else {
                for (k, v) in [
                    ("E", "bodyWidthMax"),
                    ("L", "bodyHeightMax"),
                    ("L1", "terminalTailLength"),
                    ("L2", "terminalPostLength"),
                ] {
                    m.set(k, u.req(v)?.clone())
                }
            }
        }
        Ok(m)
    }
    fn footprint(&mut self) -> GenResult<Vec<Elem>> {
        let u = &self.0.ui;
        let (nx, ny) = self.grid()?;
        let mut out = Vec::new();
        let centered = self.centered()?;
        let (dx, dy) = (u.f("horizontalPinPitch")?, u.f("verticalPinPitch")?);
        let width = (nx - 1) as f64 * dx;
        let height = (ny - 1) as f64 * dy;
        let seq = u.s("pinNumberSequencePattern")?;
        let up = matches!(seq, "LRCCW" | "ZZBT");
        let cx = if centered { 0. } else { width / 2. };
        let cy = if centered {
            0.
        } else if up {
            height / 2.
        } else {
            -height / 2.
        };
        let (x0, y0) = (cx - width / 2., cy + height / 2.);
        let (w, h, spacing) = if self.smd() {
            let l = u.f("customPadLength")?;
            (u.f("customPadWidth")?, l, u.f("customPadSpan1")? - l)
        } else if u.b("hasCustomFootprint")? {
            (u.f("customPadDiameter")?, u.f("customHoleDiameter")?, dy)
        } else {
            let density = u.i("densityLevel")?;
            let d = u.f("terminalWidth")? * std::f64::consts::SQRT_2;
            (
                pad_diameter(density, d, u.f("padToHoleRatio")?)?,
                pad_drill_size(density, d)?,
                dy,
            )
        };
        let first_y = if !self.smd() {
            y0
        } else if !centered && !up {
            h / 2. - u.f("padHeightMax")?
        } else {
            cy + spacing / 2.
        };
        for i in 0..ny {
            for j in 0..nx {
                let k = if up { ny - 1 - i } else { i };
                let number = if seq == "ZZBT" {
                    j * ny + k + 1
                } else {
                    k * nx + if k % 2 == 0 { j + 1 } else { nx - j }
                };
                let x = x0 + j as f64 * dx;
                let y = first_y
                    - spacing
                        * if ny == 1 && self.smd() {
                            (j % 2) as f64
                        } else {
                            i as f64
                        };
                if self.smd() {
                    let mut pad = Smd::new(x, y, w, h);
                    pad.name = number.to_string();
                    pad.roundness = Some(smd_pad_roundness(u)?);
                    out.push(pad.into())
                } else {
                    let mut pad = Pad::new(x, y, w, h);
                    pad.name = number.to_string();
                    pad.shape = u.s("padShape")?.into();
                    out.push(pad.into())
                }
            }
        }
        let map = u.req("silkscreenMappingTypeToBody")?;
        let l = silkscreen_body_length(u, map)?;
        let b = if self.angled() && self.smd() {
            u.f("bodyHeightMax")?
        } else {
            silkscreen_body_width(u, map)?
        };
        let top = if !self.angled() {
            cy + b / 2.
        } else if self.smd() {
            let tail = u.f("terminalTailLength2")?;
            if centered {
                -(tail + u.f("terminalTailLength1")? - dy) / 2.
            } else {
                -0.75 * tail
            }
        } else {
            cy - height / 2. - u.f("horizontalTerminalTailLength")?
        };
        let bottom = top - b;
        let (left, right) = (cx - l / 2., cx + l / 2.);
        let r = ipc::SILK_DOT_PIN_MARKER_SIZE / 2.;
        let gap = r + ipc::SILK_PIN_MARKER_DOT_CLEARANCE;
        if self.angled() && !self.smd() {
            out.push(
                Circle::new(x0 - w / 2. - gap, if up { y0 - height } else { y0 }, 0., r).into(),
            )
        }
        let stroke = ipc::SILK_STROKE_WIDTH;
        let mut line = |a, b, c, d| {
            let wire = Wire::new(a, b, c, d, stroke);
            out.push(wire.clone().into());
            let mut assembly = wire.on(51);
            // The straight SMD outline retains a point on its left assembly edge.
            if self.smd() && !self.angled() && a == left && a == c {
                assembly.y2 = b
            }
            out.push(assembly.into())
        };
        line(left, bottom, left, top);
        if self.smd() && !self.angled() {
            let inner = x0 - w - ipc::SILK_CLEARANCE;
            if inner > left {
                line(left, bottom, inner, bottom);
                line(left, top, inner, top)
            }
            line(right, top, right, bottom);
            if inner > left {
                line(right, top, 2. * cx - inner, top);
                line(right, bottom, 2. * cx - inner, bottom)
            }
        } else {
            line(left, top, right, top);
            line(right, top, right, bottom);
            line(right, bottom, left, bottom)
        }
        if self.angled() && !self.socket() {
            for i in 0..nx {
                let x = x0 + i as f64 * dx;
                out.push(
                    Wire::new(x, bottom, x, bottom - u.f("terminalPostLength")?, stroke).into(),
                )
            }
        }
        let marker = if self.smd() {
            first_y + h / 2. + gap
        } else {
            top + gap
        };
        if !self.angled() {
            out.push(Circle::new(x0, if up { 2. * cy - marker } else { marker }, 0., r).into())
        }
        build_footprint_text_default(&mut out, Some(0.))?;
        if self.angled() && self.smd() {
            out.push(Circle::new(x0, first_y + (b / 2.).max(h / 2.) + gap, 0., r).into())
        }
        Ok(out)
    }
    fn package_name(&mut self) -> GenResult<String> {
        let u = &self.0.ui;
        let (x, y) = self.grid()?;
        let size = |v: f64| (1000. * v).round() as i64;
        let l = size((u.f("bodyLengthMax")? + u.f("bodyLengthMin")?) / 2.);
        let b = size((u.f("bodyWidthMax")? + u.f("bodyWidthMin")?) / 2.);
        let h = size(
            u.f("bodyHeightMax")?
                + if !self.angled() && !self.socket() {
                    u.f("terminalPostLength")?
                } else {
                    0.
                },
        );
        let prefix = if self.angled() { "HDRRA" } else { "HDRV" };
        let pitch = size(u.f("horizontalPinPitch")?);
        let n = x * y;
        if self.smd() {
            let span = size(u.f("verticalLeadToLeadSpanMax")?);
            let (a, b, c) = if self.angled() {
                (size(u.f("padHeightMax")?), h, span)
            } else {
                (span, b, h)
            };
            Ok(format!("{prefix}_SMD_{n}S{a}P{pitch}_{y}X{x}_{l}X{b}X{c}"))
        } else {
            let suffix = if u.b("hasCustomFootprint")? {
                ""
            } else {
                producibility_level_for_pth(u.i("densityLevel")?)
            };
            let socket = if self.socket() { "R" } else { "" };
            let wire = size(u.f("terminalWidth")?);
            Ok(format!(
                "{prefix}{socket}{n}W{wire}P{pitch}_{y}X{x}_{l}X{b}X{h}{suffix}"
            ))
        }
    }
    fn package_description(&mut self) -> GenResult<String> {
        let (x, y) = self.grid()?;
        Ok(format!(
            "{y} by {x} header, {} mm pitch",
            f2(self.0.ui.f("horizontalPinPitch")? * 10.)
        ))
    }
    fn metadata(&mut self) -> GenResult<Record> {
        let mut m = base_metadata(self, false)?;
        let (x, y) = self.grid()?;
        let u = &self.0.ui;
        m.set("ipcFamily", "HEADER");
        m.set("pins", (x * y).to_string());
        m.set("pitch", r4(Num::Float(u.f("verticalPinPitch")? * 10.)));
        m.set("pitch2", r4(Num::Float(u.f("horizontalPinPitch")? * 10.)));
        if self.smd() && !self.angled() {
            m.set(
                "leadSpan",
                r4(Num::Float(u.f("verticalLeadToLeadSpanMax")? * 10.)),
            )
        }
        Ok(m)
    }
}
