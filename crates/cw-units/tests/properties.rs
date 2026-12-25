//! Property tests for invariants of both unit engines.

use cw_units::material::{self, UnitsConverter, UnitsFormatter, math};
use cw_units::{ComplexUnit, Conversion, SIMPLE_UNITS, SimpleUnit, convert_units, parse_unit};
use proptest::prelude::*;

fn simple_unit() -> impl Strategy<Value = SimpleUnit> {
    (0..SimpleUnit::COUNT).prop_map(|i| SimpleUnit::ALL[i])
}

fn material_unit_id() -> impl Strategy<Value = u32> {
    (0..material::UNIT_COUNT).prop_map(|i| material::units().nth(i).unwrap().id())
}

proptest! {
    #[test]
    fn simple_round_trip(u in simple_unit(), v in -1e6f64..1e6) {
        let cu = ComplexUnit::simple(u);
        let back = cu.from_internal(cu.to_internal(v));
        prop_assert!((back - v).abs() <= 1e-9 * v.abs().max(1.0));
    }

    #[test]
    fn conversion_is_invertible(a in simple_unit(), b in simple_unit(), v in -1e6f64..1e6) {
        let ua = ComplexUnit::simple(a);
        let ub = ComplexUnit::simple(b);
        if ua.is_dimensionally_equivalent(&ub) {
            let x = convert_units(v, &ua, &ub).unwrap();
            let y = convert_units(x, &ub, &ua).unwrap();
            prop_assert!((y - v).abs() <= 1e-8 * v.abs().max(1.0), "{a:?} {b:?} {v} -> {x} -> {y}");
        } else {
            prop_assert!(convert_units(v, &ua, &ub).is_err());
        }
    }

    #[test]
    fn conversion_follows_the_table(a in simple_unit(), b in simple_unit(), v in -1e6f64..1e6) {
        // Compatibility is decided by the quantity (no two quantities share a dimension), and
        // the value by the table entries, independently of the complex-unit code.
        let (da, db) = (&SIMPLE_UNITS[a as usize], &SIMPLE_UNITS[b as usize]);
        let r = convert_units(v, &ComplexUnit::simple(a), &ComplexUnit::simple(b));
        if da.quantity == db.quantity {
            let expected = ((v * da.conversion + da.offset) - db.offset) / db.conversion;
            prop_assert_eq!(r.unwrap().to_bits(), expected.to_bits());
        } else {
            prop_assert!(r.is_err(), "{a:?} -> {b:?}");
        }
    }

    #[test]
    fn structured_unit_strings_never_panic(
        parts in proptest::collection::vec(
            (simple_unit(), any::<i64>(), any::<bool>(), any::<bool>()),
            1..6,
        )
    ) {
        let mut text = String::new();
        for (i, (u, p, paren, div)) in parts.iter().enumerate() {
            if i > 0 {
                text.push_str(if *div { "/" } else { "*" });
            }
            let name = u.abbreviation();
            if *paren {
                text.push_str(&format!("({name}^{p})^{}", p.wrapping_mul(3)));
            } else {
                text.push_str(&format!("{name}^{p}"));
            }
        }
        if let Ok(u) = parse_unit(&text) {
            let mut inv = u.clone();
            inv.invert();
            let _ = inv.dimensions();
            let _ = u.to_string();
        }
        let f = UnitsFormatter::default();
        let _ = f.parse(&format!("1 {text}"), 0x2001);
    }

    #[test]
    fn equivalence_is_symmetric(a in simple_unit(), b in simple_unit()) {
        let ua = ComplexUnit::simple(a);
        let ub = ComplexUnit::simple(b);
        prop_assert_eq!(ua.is_dimensionally_equivalent(&ub), ub.is_dimensionally_equivalent(&ua));
    }

    #[test]
    fn canonical_text_reparses_to_an_equivalent_unit(a in simple_unit(), b in simple_unit(), pa in 1i32..4, pb in -3i32..4) {
        // `%` reads as the modulo operator, so no unit text containing it parses.
        prop_assume!(a != SimpleUnit::Percentage && b != SimpleUnit::Percentage);
        let mut u = ComplexUnit::simple(a);
        u.powi(pa).unwrap();
        let mut w = ComplexUnit::simple(b);
        w.powi(pb).unwrap();
        u.multiply_by(&w).unwrap();
        let text = u.to_string();
        let back = parse_unit(&text).unwrap();
        prop_assert!(back.is_dimensionally_equivalent(&u), "{text}");
        let r = back.conversion_factor() / u.conversion_factor();
        prop_assert!((r - 1.0).abs() < 1e-12, "{text}: {r}");
    }

    #[test]
    fn prepared_and_direct_conversion_agree(a in simple_unit(), v in -1e9f64..1e9) {
        let u = ComplexUnit::simple(a);
        let c = Conversion::to_internal(&u);
        prop_assert_eq!(c.apply(v).to_bits(), u.to_internal(v).to_bits());
    }

    #[test]
    fn material_conversion_round_trip(a in material_unit_id(), b in material_unit_id(), v in -1e3f64..1e3) {
        match UnitsConverter::convert(v, a, b, false) {
            Ok(x) => {
                let y = UnitsConverter::convert(x, b, a, false).unwrap();
                prop_assert!((y - v).abs() <= 1e-6 * v.abs().max(1.0), "{a:#x} {b:#x}");
                prop_assert_eq!(material::unit(a).unwrap().tag(), material::unit(b).unwrap().tag());
            }
            Err(_) => prop_assert_ne!(material::unit(a).unwrap().tag(), material::unit(b).unwrap().tag()),
        }
    }

    #[test]
    fn material_number_format_parse_round_trip(v in -1e9f64..1e9) {
        let f = UnitsFormatter::default();
        let mut s = String::new();
        f.format_number(v, 0, &mut s).unwrap();
        s.push_str(" m");
        let back = f.parse(&s, 0x2001).unwrap();
        prop_assert!((back - v).abs() <= 0.005 + 1e-9 * v.abs(), "{s} -> {back}");
    }

    #[test]
    fn round_to_step_gives_multiples(v in -1e6f64..1e6, k in 1u32..1000, t in 0i32..3) {
        let step = f64::from(k) * 0.25;
        let r = math::round_to_step(v, step, t);
        let q = r / step;
        prop_assert!((q - q.round()).abs() < 1e-6);
        prop_assert!((r - v).abs() <= step * (1.0 + 1e-9));
        match t {
            1 => prop_assert!(r >= v - 1e-9 * v.abs()),
            2 => prop_assert!(r <= v + 1e-9 * v.abs()),
            _ => prop_assert!((r - v).abs() <= step / 2.0 * (1.0 + 1e-9)),
        }
    }

    #[test]
    fn round_to_int_is_nearest(v in -1e6f64..1e6) {
        let r = f64::from(math::round_to_int(v));
        prop_assert!((r - v).abs() <= 0.5);
    }

    #[test]
    fn id_predicates_are_disjoint_on_symbol_bits(id in any::<u32>()) {
        // A group id is never a unit id.
        prop_assert!(!(material::is_group(id) && material::is_unit(id)));
        if material::is_unit_symbol(id) {
            prop_assert!(!material::is_unit(id));
        }
    }

    #[test]
    fn parse_unit_never_panics(s in ".{0,24}") {
        let _ = parse_unit(&s);
        let _ = UnitsFormatter::default().parse(&s, 0x2001);
    }
}
