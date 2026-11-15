//! Tire models.
//!
//! The Magic Formula here is the *baseline*: an empirical steady-state model
//! that is well understood and easy to validate. [`brush`] is the first
//! slice of the physical model (a discretised brush on a flexible carcass,
//! constant friction); the MF model stays as the reference it is tuned
//! against. [`thermal`] adds lumped temperatures and inflation pressure that
//! scale the peak grip.
//!
//! [`Tire`] bundles the force model with the structural properties
//! (stiffnesses, radii) that the wheel's transient model needs.

pub mod brush;
pub mod brush_fit;
pub mod mf;
pub mod thermal;
pub mod tire;

pub use mf::{MagicFormula, ParamError, TireForces, TireInput};
pub use brush::{Brush, BrushInput, BrushOutput, BrushState, Carcass};
pub use thermal::{Ambient, HeatInput, Thermal, ThermalState};
pub use tire::{Enveloping, Structure, Tire};
