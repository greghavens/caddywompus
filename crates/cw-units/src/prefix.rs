//! Magnitude prefixes of the parameter unit system.

/// A magnitude prefix.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Prefix {
    /// Exa.
    Exa,
    /// Peta.
    Peta,
    /// Tera.
    Tera,
    /// Giga.
    Giga,
    /// Mega.
    Mega,
    /// Kilo.
    Kilo,
    /// Hecto.
    Hecto,
    /// Deca.
    Deca,
    /// Deci.
    Deci,
    /// Centi.
    Centi,
    /// Milli.
    Milli,
    /// Micro.
    Micro,
    /// Nano.
    Nano,
    /// Pico.
    Pico,
    /// Femto.
    Femto,
    /// Atto.
    Atto,
}

impl Prefix {
    /// All prefixes, largest first.
    pub const ALL: [Prefix; 16] = [
        Prefix::Exa,
        Prefix::Peta,
        Prefix::Tera,
        Prefix::Giga,
        Prefix::Mega,
        Prefix::Kilo,
        Prefix::Hecto,
        Prefix::Deca,
        Prefix::Deci,
        Prefix::Centi,
        Prefix::Milli,
        Prefix::Micro,
        Prefix::Nano,
        Prefix::Pico,
        Prefix::Femto,
        Prefix::Atto,
    ];

    /// The long (spelled-out) form, for example `kilo`.
    #[must_use]
    pub const fn long(self) -> &'static str {
        match self {
            Prefix::Exa => "exa",
            Prefix::Peta => "peta",
            Prefix::Tera => "tera",
            Prefix::Giga => "giga",
            Prefix::Mega => "mega",
            Prefix::Kilo => "kilo",
            Prefix::Hecto => "hecto",
            Prefix::Deca => "deca",
            Prefix::Deci => "deci",
            Prefix::Centi => "centi",
            Prefix::Milli => "milli",
            Prefix::Micro => "micro",
            Prefix::Nano => "nano",
            Prefix::Pico => "pico",
            Prefix::Femto => "femto",
            Prefix::Atto => "atto",
        }
    }

    /// The short form, for example `k`. `micro` has no short form: its short slot holds
    /// `micro` again, so `um` and `µm` are not prefixed units.
    #[must_use]
    pub const fn short(self) -> &'static str {
        match self {
            Prefix::Exa => "E",
            Prefix::Peta => "P",
            Prefix::Tera => "T",
            Prefix::Giga => "G",
            Prefix::Mega => "M",
            Prefix::Kilo => "k",
            Prefix::Hecto => "h",
            Prefix::Deca => "da",
            Prefix::Deci => "d",
            Prefix::Centi => "c",
            Prefix::Milli => "m",
            Prefix::Micro => "micro",
            Prefix::Nano => "n",
            Prefix::Pico => "p",
            Prefix::Femto => "f",
            Prefix::Atto => "a",
        }
    }

    /// The prefix written as `s`, in its long or short form (case-sensitive): `k`, `kilo`,
    /// `da`, `micro`.
    #[must_use]
    pub fn from_text(s: &str) -> Option<Prefix> {
        Prefix::ALL
            .into_iter()
            .find(|p| p.long() == s || p.short() == s)
    }

    /// The multiplier.
    #[must_use]
    pub const fn value(self) -> f64 {
        match self {
            Prefix::Exa => 1e18,
            Prefix::Peta => 1e15,
            Prefix::Tera => 1e12,
            Prefix::Giga => 1e9,
            Prefix::Mega => 1e6,
            Prefix::Kilo => 1e3,
            Prefix::Hecto => 1e2,
            Prefix::Deca => 1e1,
            Prefix::Deci => 1e-1,
            Prefix::Centi => 1e-2,
            Prefix::Milli => 1e-3,
            Prefix::Micro => 1e-6,
            Prefix::Nano => 1e-9,
            Prefix::Pico => 1e-12,
            Prefix::Femto => 1e-15,
            Prefix::Atto => 1e-18,
        }
    }
}
