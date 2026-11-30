#![deny(clippy::disallowed_methods)]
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
pub use tire::{Enveloping, Structure, Tire, Wet};
