pub const ENABLED: bool = cfg!(feature = "tracy");

#[cfg(feature = "tracy")]
#[doc(hidden)]
pub use tracy_client;

#[inline(always)]
pub fn thread_name(name: &str) {
    #[cfg(feature = "tracy")]
    if let Some(c) = tracy_client::Client::running() {
        c.set_thread_name(name);
    }
    #[cfg(not(feature = "tracy"))]
    let _ = name;
}

#[inline(always)]
pub fn connected() -> bool {
    #[cfg(feature = "tracy")]
    return tracy_client::Client::is_connected();
    #[cfg(not(feature = "tracy"))]
    false
}

#[macro_export]
macro_rules! profile_scope {
    ($name:literal) => {
        let _apex_profile_zone = $crate::__profile_zone!($name);
    };
}

#[macro_export]
macro_rules! profile_frame {
    () => {
        $crate::__profile_frame!()
    };
    ($name:literal) => {
        $crate::__profile_frame!($name)
    };
}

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
        let zone = crate::__profile_zone!("x");
        assert_eq!(std::mem::size_of_val(&zone), 0);
        let mut evaluated = false;
        crate::profile_plot!("x", {
            evaluated = true;
            1.0
        });
        assert!(!evaluated);
    }
}
