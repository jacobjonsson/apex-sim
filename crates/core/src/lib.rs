//! Foundation types shared by every simulation crate.
//!
//! All quantities are SI (m, kg, s, N, rad) unless a name says otherwise.
//! See `docs/CONVENTIONS.md` for axes and sign conventions.

pub mod clock;
pub mod digest;
pub mod latency;
pub mod latest;
pub mod math;
pub mod phase;
pub mod profile;
pub mod rig_summary;
pub mod surface;
pub mod telemetry;
