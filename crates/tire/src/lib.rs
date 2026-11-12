//! Tire force models.
//!
//! The Magic Formula here is the *baseline*: an empirical steady-state model
//! that is well understood and easy to validate. It will be joined by a
//! physical model (brush/carcass, thermal, wear) in a later phase, and the
//! MF model stays as a reference to compare it against.

pub mod mf;
pub mod relaxation;

pub use mf::{MagicFormula, TireForces, TireInput};
pub use relaxation::SlipLag;
