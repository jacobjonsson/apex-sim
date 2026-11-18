//! Profiling hooks for the [Tracy](https://github.com/wolfpld/tracy) profiler.
//!
//! Off by default. Build with the `tracy` cargo feature to turn them on:
//!
//! ```text
//! cargo run --release -p apex-drive --features tracy -- preview 30
//! ```
//!
//! then connect Tracy's profiler GUI to localhost. The protocol must match:
//! `tracy-client` 0.19 / `tracy-client-sys` 0.30 bundle Tracy 0.14.1, so
//! use the 0.14.x profiler. The client only collects while a
//! profiler is connected (`ondemand`) and only listens on localhost.
//!
//! Without the feature every macro here expands to nothing (a `()`
//! binding, or an `if false` block that keeps its arguments type-checked),
//! so instrumented code compiles to exactly what it was without it.
//!
//! The macros are `#[macro_export]`ed from `apex_core`, and which version
//! they expand to is decided by *this* crate's feature, so callers in other
//! crates need no feature of their own (cargo unifies features: building
//! any crate with `apex-core/tracy` instruments the whole program).
//!
//! - [`profile_scope!`](crate::profile_scope)`("name")`: a zone from here to
//!   the end of the enclosing block.
//! - [`profile_frame!`](crate::profile_frame)`()`: the main frame mark (one
//!   per rendered frame); `profile_frame!("physics")` a secondary one.
//! - [`profile_plot!`](crate::profile_plot)`("name", value)`: a plotted value.
//! - [`thread_name`]: names the calling thread in the profiler.
//!
//! For a physics step's time per phase without Tracy (in every build, in
//! the tools' summaries), see [`crate::phase`].

/// Whether this build is instrumented (`tracy` feature).
pub const ENABLED: bool = cfg!(feature = "tracy");

#[cfg(feature = "tracy")]
#[doc(hidden)]
pub use tracy_client;

/// Name the calling thread in the profiler. No-op without `tracy`.
#[inline(always)]
pub fn thread_name(name: &str) {
    #[cfg(feature = "tracy")]
    if let Some(c) = tracy_client::Client::running() {
        c.set_thread_name(name);
    }
    #[cfg(not(feature = "tracy"))]
    let _ = name;
}

/// Whether a profiler is connected right now (always false without `tracy`).
#[inline(always)]
pub fn connected() -> bool {
    #[cfg(feature = "tracy")]
    return tracy_client::Client::is_connected();
    #[cfg(not(feature = "tracy"))]
    false
}

/// A profiler zone from here to the end of the enclosing block.
#[macro_export]
macro_rules! profile_scope {
    ($name:literal) => {
        let _apex_profile_zone = $crate::__profile_zone!($name);
    };
}

/// A frame mark: `profile_frame!()` for the main (render) frame,
/// `profile_frame!("name")` for a secondary one (physics tick, FFB tick).
#[macro_export]
macro_rules! profile_frame {
    () => {
        $crate::__profile_frame!()
    };
    ($name:literal) => {
        $crate::__profile_frame!($name)
    };
}

/// Plot a value (f64) in the profiler.
#[macro_export]
macro_rules! profile_plot {
    ($name:literal, $value:expr) => {
        $crate::__profile_plot!($name, $value)
    };
}

#[cfg(feature = "tracy")]
#[doc(hidden)]
#[macro_export]
macro_rules! __profile_zone {
    ($name:literal) => {
        $crate::profile::tracy_client::Client::running()
            .map(|c| c.span($crate::profile::tracy_client::span_location!($name), 0))
    };
}

#[cfg(not(feature = "tracy"))]
#[doc(hidden)]
#[macro_export]
macro_rules! __profile_zone {
    ($name:literal) => {
        ()
    };
}

#[cfg(feature = "tracy")]
#[doc(hidden)]
#[macro_export]
macro_rules! __profile_frame {
    () => {
        $crate::profile::tracy_client::frame_mark()
    };
    ($name:literal) => {
        if let Some(c) = $crate::profile::tracy_client::Client::running() {
            c.secondary_frame_mark($crate::profile::tracy_client::frame_name!($name));
        }
    };
}

#[cfg(not(feature = "tracy"))]
#[doc(hidden)]
#[macro_export]
macro_rules! __profile_frame {
    () => {};
    ($name:literal) => {};
}

#[cfg(feature = "tracy")]
#[doc(hidden)]
#[macro_export]
macro_rules! __profile_plot {
    ($name:literal, $value:expr) => {
        if let Some(c) = $crate::profile::tracy_client::Client::running() {
            c.plot($crate::profile::tracy_client::plot_name!($name), $value);
        }
    };
}

#[cfg(not(feature = "tracy"))]
#[doc(hidden)]
#[macro_export]
macro_rules! __profile_plot {
    ($name:literal, $value:expr) => {
        // Type-checked, never evaluated.
        if false {
            let _: f64 = $value;
        }
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    fn instrumented(x: f64) -> f64 {
        crate::profile_scope!("test zone");
        crate::profile_frame!("test frame");
        crate::profile_plot!("test plot", x);
        thread_name("test");
        x * 2.0
    }

    #[test]
    fn hooks_run_with_or_without_a_profiler() {
        assert_eq!(instrumented(1.5), 3.0);
        assert!(!connected() || ENABLED);
    }

    #[cfg(not(feature = "tracy"))]
    #[test]
    fn hooks_are_nothing_when_off() {
        const { assert!(!ENABLED) };
        // The zone guard is the unit value: no storage, no drop code.
        let zone = crate::__profile_zone!("x");
        assert_eq!(std::mem::size_of_val(&zone), 0);
        // A plotted expression is not evaluated.
        let mut evaluated = false;
        crate::profile_plot!("x", {
            evaluated = true;
            1.0
        });
        assert!(!evaluated);
    }
}
