//! Tire models.
//!
//! The Magic Formula here is the *baseline*: an empirical steady-state model
//! that is well understood and easy to validate. [`brush`] is the first
//! slice of the physical model (a discretised brush on a flexible carcass,
//! constant friction or the rubber friction law in [`friction`]); the MF model stays as the reference it is tuned
//! against. [`thermal`] adds lumped temperatures and inflation pressure that
//! scale the peak grip. [`targets`] states what a tire is meant to do (its
//! file's `[targets]`) and checks a brush against it; [`target_fit`] fits
//! the brush to them.
//!
//! [`Tire`] bundles the force model with the structural properties
//! (stiffnesses, radii) that the wheel's transient model needs.

pub mod brush;
pub mod brush_fit;
pub mod friction;
pub mod mf;
pub mod target_fit;
pub mod targets;
pub mod thermal;
pub mod tire;

pub use mf::{MagicFormula, ParamError, TireForces, TireInput};
pub use brush::{Brush, BrushInput, BrushOutput, BrushState, Carcass};
pub use friction::FrictionLaw;
pub use thermal::{Ambient, HeatFlows, HeatInput, Thermal, ThermalState};
pub use tire::{Enveloping, Structure, Tire};
