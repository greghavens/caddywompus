//! Tolerances.
//!
//! Two independent families of tolerances exist, and they are used for different things:
//!
//! 1. The **global geometric tolerance** ([`Tolerance::GLOBAL`]): an equal-point tolerance of
//!    `1e-10` cm and an equal-vector tolerance of `1e-12`. Every transient-geometry predicate
//!    (point and vector `is_equal_to`, `is_parallel_to`, `is_perpendicular_to`, zero-length
//!    tests, vector normalisation, matrix comparison) uses this pair; the shared dependency
//!    is cw-math's own. Parity with Fusion is confirmed at the outcome level (UNCERTAIN.md
//!    item 1): the values are `1e-10`/`1e-12` and never change at run time.
//! 2. The **modelling-kernel tolerances** ([`kernel`], cw-math's own settings): `resabs`
//!    (absolute positional tolerance, `1e-6` cm by default, per thread), `resnor`
//!    (normal/angular tolerance and relative zero, `1e-10`, process-wide), `resfit` (fitting
//!    tolerance, `1e-3`) and `resmch` (machine-level zero, `1e-11`). These are used by B-Rep
//!    modelling operations, not by the transient value types.
//!
//! Fusion's documented application "point tolerance" is `1e-6` cm
//! ([`APPLICATION_POINT_TOLERANCE`]); the accessors and storage lifetimes behind
//! [`application_point_tolerance`] are cw-math's own. It is *not* what the transient
//! predicates use.

/// A pair of tolerances used by geometric predicates.
///
/// - `equal_point` is a distance (cm): two points are equal when the squared distance between
///   them is at most `equal_point²`.
/// - `equal_vector` is dimensionless for unit vectors and a length for general vectors: two
///   vectors are equal when the length of their difference is at most `equal_vector`; a vector
///   is zero-length when its length is at most `equal_vector`.
///
/// All comparisons are inclusive (`<=`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tolerance {
    /// Equal-point tolerance (cm).
    pub equal_point: f64,
    /// Equal-vector tolerance.
    pub equal_vector: f64,
}

impl Tolerance {
    /// Default equal-point tolerance of the global geometric tolerance: `1e-10` cm.
    pub const DEFAULT_EQUAL_POINT: f64 = 1e-10;
    /// Default equal-vector tolerance of the global geometric tolerance: `1e-12`.
    pub const DEFAULT_EQUAL_VECTOR: f64 = 1e-12;

    /// The global geometric tolerance used by every transient-geometry predicate.
    ///
    /// Confirmed against the reference evidence (UNCERTAIN.md item 1): the reference equal-point
    /// tolerance is 1e-10 and the equal-vector tolerance is 1e-12, and neither changes at run
    /// time (details in the review registry). This constant
    /// is the single place to change if that ever diverges.
    pub const GLOBAL: Tolerance = Tolerance {
        equal_point: Self::DEFAULT_EQUAL_POINT,
        equal_vector: Self::DEFAULT_EQUAL_VECTOR,
    };

    /// Creates a tolerance pair.
    #[inline]
    #[must_use]
    pub const fn new(equal_point: f64, equal_vector: f64) -> Self {
        Self {
            equal_point,
            equal_vector,
        }
    }

    /// Tolerance with the given equal-point value and the default equal-vector value.
    ///
    /// This is the tolerance `is_equal_to_by_tolerance` builds from its argument.
    #[inline]
    #[must_use]
    pub const fn with_equal_point(equal_point: f64) -> Self {
        Self {
            equal_point,
            equal_vector: Self::DEFAULT_EQUAL_VECTOR,
        }
    }
}

impl Default for Tolerance {
    #[inline]
    fn default() -> Self {
        Self::GLOBAL
    }
}

/// Fusion's documented application point tolerance: `1e-6` cm. The live value is
/// [`application_point_tolerance`], served by cw-math's thread-local `resabs` storage
/// (default [`kernel::RESABS_DEFAULT`]).
pub const APPLICATION_POINT_TOLERANCE: f64 = 1e-6;

/// Fusion's application-point tolerance (cm), implemented by cw-math's thread-local kernel
/// `resabs` accessor.
///
/// `1e-6` unless the thread changed it with [`kernel::set_resabs`].
#[inline]
#[must_use]
pub fn application_point_tolerance() -> f64 {
    kernel::resabs()
}

/// Fusion's vector-angle tolerance (radians), implemented by cw-math's process-wide kernel
/// `resnor` accessor.
///
/// `1e-10` unless changed with [`kernel::set_resnor`].
#[inline]
#[must_use]
pub fn application_vector_angle_tolerance() -> f64 {
    kernel::resnor()
}

/// Modelling-kernel tolerances.
///
/// - `resabs` is per thread and settable; it defaults to `1e-6` cm (10 nm).
/// - `resnor` is process-wide and settable; it defaults to `1e-10`.
/// - `resfit` (`1e-3`) and `resmch` (`1e-11`) are constants.
///
/// The squares are computed from the current value (`value * value`).
pub mod kernel {
    use std::cell::Cell;
    use std::marker::PhantomData;
    use std::sync::atomic::{AtomicU64, Ordering};

    /// Default absolute positional tolerance (cm).
    pub const RESABS_DEFAULT: f64 = 1e-6;
    /// Default normal/angular tolerance; also used as a relative zero.
    pub const RESNOR_DEFAULT: f64 = 1e-10;
    /// Fitting tolerance (constant).
    pub const RESFIT: f64 = 1e-3;
    /// Machine-level zero (constant).
    pub const RESMCH: f64 = 1e-11;

    thread_local! {
        static RESABS: Cell<f64> = const { Cell::new(RESABS_DEFAULT) };
    }

    static RESNOR_BITS: AtomicU64 = AtomicU64::new(RESNOR_DEFAULT.to_bits());

    /// Current absolute positional tolerance of the calling thread.
    #[inline]
    #[must_use]
    pub fn resabs() -> f64 {
        RESABS.with(Cell::get)
    }

    /// Square of [`resabs`].
    #[inline]
    #[must_use]
    pub fn resabs_squared() -> f64 {
        let r = resabs();
        r * r
    }

    /// Sets the absolute positional tolerance of the calling thread and returns the previous
    /// value. Other threads are not affected.
    #[inline]
    pub fn set_resabs(value: f64) -> f64 {
        RESABS.with(|c| c.replace(value))
    }

    /// Current process-wide normal/angular tolerance.
    #[inline]
    #[must_use]
    pub fn resnor() -> f64 {
        f64::from_bits(RESNOR_BITS.load(Ordering::Relaxed))
    }

    /// Square of [`resnor`].
    #[inline]
    #[must_use]
    pub fn resnor_squared() -> f64 {
        let r = resnor();
        r * r
    }

    /// Sets the process-wide normal/angular tolerance and returns the previous value.
    #[inline]
    pub fn set_resnor(value: f64) -> f64 {
        f64::from_bits(RESNOR_BITS.swap(value.to_bits(), Ordering::Relaxed))
    }

    /// Fitting tolerance.
    #[inline]
    #[must_use]
    pub const fn resfit() -> f64 {
        RESFIT
    }

    /// Machine-level zero.
    #[inline]
    #[must_use]
    pub const fn resmch() -> f64 {
        RESMCH
    }

    /// Scope guard that sets this thread's `resabs` and restores the previous value on drop.
    ///
    /// The guard cannot be sent to another thread (it is `!Send`), because dropping it there
    /// would restore the wrong thread's value:
    ///
    /// ```compile_fail
    /// fn require_send<T: Send>() {}
    /// require_send::<cw_math::tolerance::kernel::ResabsGuard>();
    /// ```
    #[derive(Debug)]
    pub struct ResabsGuard {
        previous: f64,
        _not_send: PhantomData<*const ()>,
    }

    impl ResabsGuard {
        /// Sets this thread's `resabs` to `value` until the guard is dropped.
        #[must_use = "the previous resabs is restored when the guard is dropped"]
        pub fn new(value: f64) -> Self {
            Self {
                previous: set_resabs(value),
                _not_send: PhantomData,
            }
        }
    }

    impl Drop for ResabsGuard {
        fn drop(&mut self) {
            set_resabs(self.previous);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::kernel::*;
    use super::*;

    #[test]
    fn global_tolerance_values() {
        assert_eq!(Tolerance::GLOBAL.equal_point, 1e-10);
        assert_eq!(Tolerance::GLOBAL.equal_vector, 1e-12);
        assert_eq!(Tolerance::default(), Tolerance::GLOBAL);
        assert_eq!(Tolerance::with_equal_point(0.5), Tolerance::new(0.5, 1e-12));
    }

    #[test]
    fn kernel_defaults() {
        assert_eq!(resabs(), 1e-6);
        assert_eq!(resabs_squared(), 1e-6 * 1e-6);
        assert_eq!(resfit(), 1e-3);
        assert_eq!(resmch(), 1e-11);
        assert_eq!(RESNOR_DEFAULT, 1e-10);
        assert_eq!(APPLICATION_POINT_TOLERANCE, RESABS_DEFAULT);
        assert_eq!(application_point_tolerance(), 1e-6);
    }

    #[test]
    fn application_point_tolerance_follows_thread_resabs() {
        let _g = ResabsGuard::new(1e-4);
        assert_eq!(application_point_tolerance(), 1e-4);
    }

    #[test]
    fn resabs_is_per_thread() {
        {
            let _g = ResabsGuard::new(1e-4);
            assert_eq!(resabs(), 1e-4);
            let other = std::thread::spawn(resabs).join().unwrap();
            assert_eq!(other, 1e-6);
        }
        assert_eq!(resabs(), 1e-6);
    }

    #[test]
    fn resnor_set_and_restore() {
        let old = set_resnor(1e-9);
        assert_eq!(resnor(), 1e-9);
        assert_eq!(resnor_squared(), 1e-9 * 1e-9);
        assert_eq!(application_vector_angle_tolerance(), 1e-9);
        set_resnor(old);
        assert_eq!(resnor(), old);
    }
}
