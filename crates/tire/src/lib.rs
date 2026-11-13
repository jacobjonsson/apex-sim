//! Tire models.
//!
//! The Magic Formula here is the *baseline*: an empirical steady-state model
//! that is well understood and easy to validate. It will be joined by a
//! physical model (brush/carcass, wear) in a later phase, and the MF model
//! stays as a reference to compare it against. [`thermal`] adds lumped
//! temperatures and inflation pressure that scale the MF peak grip.
//!
//! [`Tire`] bundles the force model with the structural properties
//! (stiffnesses, radii) that the wheel's transient model needs.

pub mod mf;
pub mod relaxation;
pub mod thermal;
pub mod tire;

pub use mf::{MagicFormula, ParamError, TireForces, TireInput};
pub use relaxation::SlipLag;
pub use thermal::{Ambient, HeatInput, Thermal, ThermalState};
pub use tire::{Enveloping, Structure, Tire};
