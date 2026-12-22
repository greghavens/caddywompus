//! Tool XML (format version 1.5): the tool element of templates and XML tool libraries.
//!
//! A tool element carries its type, unit and guid as attributes, then the descriptive texts,
//! the post-processing numbers (`nc`), coolant and material, the geometry (`body`), the shaft
//! and holder sections, the feeds and speeds (`motion`) and the presets. Lengths are in the
//! tool's unit, angles in degrees, feeds in tool units per minute. Geometry values below 1e-9
//! are left out, except the thread pitch, which is always written.
//!
//! Shaft and holder sections are profile steps: each has the diameter at its upper end and its
//! own length; a zero-length section is a pure diameter step. A segment whose lower diameter
//! differs from the previous upper diameter becomes a step to the lower diameter followed by a
//! section of the upper diameter.

use crate::error::{CamError, CamResult};
use crate::tool::{Segment, Tool, ToolType, ToolUnit};
use crate::xml::Element;

/// Tool XML format version.
pub const TOOL_XML_VERSION: &str = "1.5";
/// Tool library format number written next to template tools.
pub const TOOL_LIBRARY_VERSION: u32 = 37;

const MIN: f64 = 1e-9;

fn num(v: f64) -> String {
    format!("{v}")
}

fn yes(b: bool) -> &'static str {
    if b { "yes" } else { "no" }
}

/// Segments to sections (diameter, length), starting from diameter 0.
#[must_use]
pub fn segments_to_sections(segments: &[Segment]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let mut previous = 0.0;
    for s in segments {
        if s.lower_diameter != previous {
            out.push((s.lower_diameter, 0.0));
        }
        out.push((s.upper_diameter, s.height));
        previous = s.upper_diameter;
    }
    out
}

/// Sections (diameter, length) back to segments, merging diameter steps.
#[must_use]
pub fn sections_to_segments(sections: &[(f64, f64)]) -> Vec<Segment> {
    let mut out = Vec::new();
    let mut previous = 0.0;
    for &(d, l) in sections {
        if l == 0.0 {
            previous = d;
            continue;
        }
        out.push(Segment {
            height: l,
            lower_diameter: previous,
            upper_diameter: d,
        });
        previous = d;
    }
    out
}

fn feed_to_file(unit: ToolUnit, mm_per_min: f64) -> f64 {
    match unit {
        ToolUnit::Millimeters => mm_per_min,
        ToolUnit::Inches => mm_per_min / 25.4,
    }
}

fn feed_from_file(unit: ToolUnit, v: f64) -> f64 {
    match unit {
        ToolUnit::Millimeters => v,
        ToolUnit::Inches => v * 25.4,
    }
}

fn sections_element(name: &str, unit: ToolUnit, segments: &[Segment]) -> Element {
    let mut e = Element::new(name);
    for (d, l) in segments_to_sections(segments) {
        e = e.child(
            Element::new("section")
                .attr("diameter", num(unit.to_file(d)))
                .attr("length", num(unit.to_file(l))),
        );
    }
    e
}

/// Writes a tool as an element named `name` (`tool` or `referenceTool`).
#[must_use]
pub fn tool_to_element(tool: &Tool, name: &str) -> Element {
    let u = tool.unit;
    let g = &tool.geometry;
    let mut e = Element::new(name)
        .attr("version", TOOL_XML_VERSION)
        .attr("type", tool.tool_type.type_name())
        .attr("unit", u.name());
    if !tool.guid.is_empty() {
        e.set_attr("guid", &tool.guid);
    }
    for (n, v) in [
        ("description", &tool.description),
        ("comment", &tool.comment),
        ("manufacturer", &tool.vendor),
        ("product-id", &tool.product_id),
    ] {
        if !v.is_empty() {
            e = e.child(Element::new(n).with_text(v.as_str()));
        }
    }
    let turning = tool.tool_type.is_turning();
    let mut nc = Element::new("nc").attr("number", tool.number.to_string());
    if turning {
        nc.set_attr("compensation-offset", tool.diameter_offset.to_string());
    } else {
        nc.set_attr("diameter-offset", tool.diameter_offset.to_string());
        nc.set_attr("length-offset", tool.length_offset.to_string());
    }
    let first = tool.default_preset();
    e = e.child(nc);
    e = e.child(
        Element::new("coolant").attr("mode", first.map_or("disabled", |p| p.coolant.as_str())),
    );

    let mut body = Element::new("body");
    let mut len = |k: &str, v: f64| {
        if v >= MIN {
            body.set_attr(k, num(u.to_file(v)));
        }
    };
    len("diameter", g.cutter_diameter);
    len("tip-diameter", g.tip_diameter);
    if tool.tool_type == ToolType::FaceMill {
        len("maximum-cutting-diameter", g.maximum_diameter);
    }
    len("tip-length", g.second_length);
    len("corner-radius", g.corner_radius);
    len("flute-length", g.flute_length);
    len("shoulder-length", g.shoulder_length);
    len("shaft-diameter", g.shaft_diameter);
    len("body-length", g.body_length);
    len("overall-length", g.overall_length);
    len("upper-radius", g.upper_radius);
    let mut angle = |k: &str, v: f64| {
        if v >= MIN {
            body.set_attr(k, num(v));
        }
    };
    angle("taper-angle", g.taper_angle);
    if tool.tool_type == ToolType::CenterDrill {
        angle("taper-angle2", g.second_taper_angle);
    }
    angle("thread-profile-angle", g.thread_profile_angle);
    if g.number_of_flutes != 0 {
        body.set_attr("number-of-flutes", g.number_of_flutes.to_string());
    }
    if g.shoulder_diameter != 0.0 && tool.tool_type != ToolType::FormMill {
        body.set_attr("shoulder-diameter", num(u.to_file(g.shoulder_diameter)));
    }
    body.set_attr("thread-pitch", num(u.to_file(g.thread_pitch)));
    e = e.child(body);
    if !g.shaft_sections.is_empty() {
        e = e.child(sections_element("shaft", u, &g.shaft_sections));
    }
    if !g.holder_sections.is_empty() {
        let mut h = sections_element("holder", u, &g.holder_sections);
        let gauge: f64 = g.holder_sections.iter().map(|s| s.height).sum();
        if gauge > 0.0 {
            h.set_attr("gauge-length", num(u.to_file(gauge)));
        }
        e = e.child(h);
    }
    if let Some(p) = first {
        e = e.child(
            Element::new("motion")
                .attr("spindle-rpm", num(p.spindle_speed))
                .attr("clockwise", yes(true))
                .attr("feed-mode", "per-minute")
                .attr("cutting-feedrate", num(feed_to_file(u, p.cutting_feed)))
                .attr("entry-feedrate", num(feed_to_file(u, p.entry_feed)))
                .attr("exit-feedrate", num(feed_to_file(u, p.exit_feed)))
                .attr("plunge-feedrate", num(feed_to_file(u, p.plunge_feed)))
                .attr("ramp-feedrate", num(feed_to_file(u, p.ramp_feed))),
        );
    }
    let mut presets = Element::new("presets");
    for p in tool.presets() {
        let mut pe = Element::new("preset")
            .attr("id", &p.id)
            .attr("name", &p.name);
        if !p.stock_materials.is_empty() {
            let mut sm = Element::new("stock-materials");
            for m in &p.stock_materials {
                sm = sm.child(Element::new("stock-material").attr("name", m));
            }
            pe = pe.child(sm);
        }
        let param = |k: &str, v: String| Element::new("parameter").attr("key", k).attr("value", v);
        pe = pe
            .child(param("tool_coolant", p.coolant.clone()))
            .child(param("tool_spindleSpeed", num(p.spindle_speed)))
            .child(param(
                "tool_feedCutting",
                num(feed_to_file(u, p.cutting_feed)),
            ))
            .child(param("tool_feedEntry", num(feed_to_file(u, p.entry_feed))))
            .child(param("tool_feedExit", num(feed_to_file(u, p.exit_feed))))
            .child(param(
                "tool_feedPlunge",
                num(feed_to_file(u, p.plunge_feed)),
            ))
            .child(param("tool_feedRamp", num(feed_to_file(u, p.ramp_feed))));
        presets = presets.child(pe);
    }
    e.child(presets)
}

/// Reads a tool element.
///
/// # Errors
/// Code 3 for an unknown type or unit, or a number that does not parse.
pub fn tool_from_element(e: &Element) -> CamResult<Tool> {
    let type_name = e.get("type").unwrap_or_default();
    let tool_type = ToolType::from_type_name(type_name)
        .ok_or_else(|| CamError::bad_call(format!("unknown tool type '{type_name}'")))?;
    let unit = match e.get("unit") {
        Some("millimeters") => ToolUnit::Millimeters,
        Some("inches") => ToolUnit::Inches,
        _ => {
            return Err(CamError::bad_call(
                "the tool unit must be millimeters or inches",
            ));
        }
    };
    let f = |el: &Element, k: &str| -> CamResult<f64> {
        match el.get(k) {
            None => Ok(0.0),
            Some(v) => v
                .parse::<f64>()
                .map_err(|_| CamError::bad_call(format!("the tool value '{k}' is not a number"))),
        }
    };
    let i = |el: &Element, k: &str| -> CamResult<i32> { Ok(f(el, k)? as i32) };
    let mut t = Tool::new(e.get("guid").unwrap_or_default(), tool_type);
    t.unit = unit;
    let text = |n: &str| e.find(n).map(|x| x.text.clone()).unwrap_or_default();
    t.description = text("description");
    t.comment = text("comment");
    t.vendor = text("manufacturer");
    t.product_id = text("product-id");
    if let Some(nc) = e.find("nc") {
        t.number = i(nc, "number")?;
        if tool_type.is_turning() {
            t.diameter_offset = i(nc, "compensation-offset")?;
            t.length_offset = t.diameter_offset;
        } else {
            t.diameter_offset = i(nc, "diameter-offset")?;
            t.length_offset = i(nc, "length-offset")?;
        }
    } else {
        t.number = 0;
        t.diameter_offset = 0;
        t.length_offset = 0;
    }
    let empty = Element::new("body");
    let b = e.find("body").unwrap_or(&empty);
    let cm = |k: &str| -> CamResult<f64> { Ok(unit.to_cm(f(b, k)?)) };
    let g = &mut t.geometry;
    g.cutter_diameter = cm("diameter")?;
    g.tip_diameter = cm("tip-diameter")?;
    g.maximum_diameter = cm("maximum-cutting-diameter")?;
    g.second_length = cm("tip-length")?;
    g.corner_radius = cm("corner-radius")?;
    g.flute_length = cm("flute-length")?;
    g.shoulder_length = cm("shoulder-length")?;
    g.shaft_diameter = cm("shaft-diameter")?;
    g.body_length = cm("body-length")?;
    g.overall_length = cm("overall-length")?;
    g.upper_radius = cm("upper-radius")?;
    g.shoulder_diameter = cm("shoulder-diameter")?;
    g.thread_pitch = cm("thread-pitch")?;
    g.taper_angle = f(b, "taper-angle")?;
    g.second_taper_angle = f(b, "taper-angle2")?;
    g.thread_profile_angle = f(b, "thread-profile-angle")?;
    g.number_of_flutes = f(b, "number-of-flutes")? as u32;
    let sections = |name: &str| -> CamResult<Vec<Segment>> {
        let Some(s) = e.find(name) else {
            return Ok(Vec::new());
        };
        let list = s
            .find_all("section")
            .map(|x| Ok((unit.to_cm(f(x, "diameter")?), unit.to_cm(f(x, "length")?))))
            .collect::<CamResult<Vec<_>>>()?;
        Ok(sections_to_segments(&list))
    };
    t.geometry.shaft_sections = sections("shaft")?;
    t.geometry.holder_sections = sections("holder")?;
    let coolant = e
        .find("coolant")
        .and_then(|c| c.get("mode"))
        .map(str::to_string);
    if let Some(presets) = e.find("presets") {
        for (n, pe) in presets.find_all("preset").enumerate() {
            if n > 0 {
                t.add_preset();
            }
            let p = t.preset_mut(n)?;
            p.id = pe.get("id").unwrap_or_default().to_string();
            p.name = pe.get("name").unwrap_or_default().to_string();
            p.stock_materials = pe
                .find("stock-materials")
                .map(|sm| {
                    sm.find_all("stock-material")
                        .filter_map(|m| m.get("name").map(str::to_string))
                        .collect()
                })
                .unwrap_or_default();
            for par in pe.find_all("parameter") {
                let v = par.get("value").unwrap_or_default();
                let number = || {
                    v.parse::<f64>().map_err(|_| {
                        CamError::bad_call(format!("the preset value '{v}' is not a number"))
                    })
                };
                match par.get("key").unwrap_or_default() {
                    "tool_coolant" => p.coolant = v.to_string(),
                    "tool_spindleSpeed" => p.spindle_speed = number()?,
                    "tool_feedCutting" => p.cutting_feed = feed_from_file(unit, number()?),
                    "tool_feedEntry" => p.entry_feed = feed_from_file(unit, number()?),
                    "tool_feedExit" => p.exit_feed = feed_from_file(unit, number()?),
                    "tool_feedPlunge" => p.plunge_feed = feed_from_file(unit, number()?),
                    "tool_feedRamp" => p.ramp_feed = feed_from_file(unit, number()?),
                    _ => {}
                }
            }
        }
    } else if let Some(c) = coolant {
        t.preset_mut(0)?.coolant = c;
    }
    Ok(t)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sections_and_segments() {
        let segs = vec![
            Segment {
                height: 2.0,
                lower_diameter: 3.0,
                upper_diameter: 3.0,
            },
            Segment {
                height: 1.0,
                lower_diameter: 3.0,
                upper_diameter: 4.0,
            },
            Segment {
                height: 5.0,
                lower_diameter: 5.0,
                upper_diameter: 5.0,
            },
        ];
        let s = segments_to_sections(&segs);
        assert_eq!(
            s,
            [(3.0, 0.0), (3.0, 2.0), (4.0, 1.0), (5.0, 0.0), (5.0, 5.0)]
        );
        assert_eq!(sections_to_segments(&s), segs);
    }

    #[test]
    fn round_trip() {
        let mut t = Tool::new("{g}", ToolType::CenterDrill);
        t.unit = ToolUnit::Inches;
        t.number = 12;
        t.diameter_offset = 12;
        t.length_offset = 12;
        t.description = "center".into();
        t.geometry.cutter_diameter = 1.27;
        t.geometry.taper_angle = 118.0;
        t.geometry.second_taper_angle = 60.0;
        t.geometry.number_of_flutes = 2;
        t.geometry.holder_sections = vec![Segment {
            height: 2.54,
            lower_diameter: 2.54,
            upper_diameter: 5.08,
        }];
        t.add_preset().name = "Steel".into();
        t.preset_mut(1).unwrap().cutting_feed = 254.0;
        let e = tool_to_element(&t, "tool");
        assert_eq!(e.get("version"), Some("1.5"));
        let body = e.find("body").unwrap();
        assert_eq!(body.get("diameter"), Some("0.5"));
        assert_eq!(body.get("taper-angle"), Some("118"));
        assert_eq!(body.get("taper-angle2"), Some("60"));
        assert_eq!(
            body.get("thread-pitch"),
            Some("0"),
            "the pitch is always written"
        );
        assert_eq!(
            body.get("corner-radius"),
            None,
            "values below 1e-9 are left out"
        );
        assert_eq!(e.find("holder").unwrap().get("gauge-length"), Some("1"));
        let p1 = e
            .find("presets")
            .unwrap()
            .find_all("preset")
            .nth(1)
            .unwrap();
        let cut = p1
            .find_all("parameter")
            .find(|p| p.get("key") == Some("tool_feedCutting"))
            .unwrap();
        assert_eq!(
            cut.get("value"),
            Some("10"),
            "feeds in tool units per minute"
        );
        let back = tool_from_element(&crate::xml::parse(&e.to_document()).unwrap()).unwrap();
        assert_eq!(back.number, 12);
        assert_eq!(back.description, "center");
        assert_eq!(back.geometry.taper_angle, 118.0);
        assert_eq!(back.geometry.second_taper_angle, 60.0);
        assert!((back.geometry.cutter_diameter - 1.27).abs() < 1e-12);
        assert_eq!(back.geometry.holder_sections.len(), 1);
        assert!((back.geometry.holder_sections[0].lower_diameter - 2.54).abs() < 1e-12);
        assert_eq!(back.presets().len(), 2);
        assert!((back.presets()[1].cutting_feed - 254.0).abs() < 1e-9);
        assert_eq!(back.presets()[1].name, "Steel");
    }

    #[test]
    fn refusals() {
        let bad = Element::new("tool")
            .attr("type", "spork")
            .attr("unit", "millimeters");
        assert!(tool_from_element(&bad).is_err());
        let bad = Element::new("tool")
            .attr("type", "drill")
            .attr("unit", "feet");
        assert!(tool_from_element(&bad).is_err());
        let bad = Element::new("tool")
            .attr("type", "drill")
            .attr("unit", "millimeters")
            .child(Element::new("body").attr("diameter", "x"));
        assert!(tool_from_element(&bad).is_err());
    }
}
