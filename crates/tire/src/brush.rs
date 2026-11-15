//! Brush tire model: a discretised brush on a flexible carcass.
//!
//! The first slice of the physical tire model (APE-167). The tread is a row
//! of elastic bristles along the contact patch, from the leading edge at
//! x = +a to the trailing edge at x = -a (x forward, wheel frame). Rolling
//! carries tread material rearward through the patch at the rolling speed
//! V_r = omega r_e. A bristle enters undeflected at the leading edge; while
//! its tip sticks to the road its deflection grows with the slip velocity
//! between its base and the road, and once its force reaches the friction
//! limit mu q_z(x) dx the tip slides and the force stays on the limit.
//! Summing the bristle forces gives Fx, Fy and Mz.
//!
//! # Equations
//!
//! In the patch frame tread material moves at -V_r along x. Following a
//! bristle (material derivative), its deflection (u, v) changes at
//!
//! ```text
//!   Du/Dt = V_sx - de_x/dt        V_sx = V_r - V_x  (> 0 driving)
//!   Dv/Dt = -V_y - de_y/dt
//! ```
//!
//! while its tip adheres, where e is the deflection of the brush base (the
//! tread band) relative to the rim. The bristle force on the tire is
//! f = (c_px u, c_py v) dx, so positive slip angle gives positive Fy and
//! driving slip positive Fx (docs/CONVENTIONS.md).
//!
//! The base hangs from the rim on lumped longitudinal and lateral carcass
//! springs k with dampers d (Romano et al. 2024, lumped form). The base is
//! massless, so the carcass force equals the brush force:
//! k e + d de/dt = sum f. Its deflection is solved implicitly together with
//! the bristles each step, so the relaxation length is not a parameter: it
//! comes out of the brush (2a/3, the mean delay of a rigid-carcass brush,
//! reached fully after rolling one contact length 2a) plus the carcass
//! (C / k, the slip stiffness over the carcass stiffness).
//!
//! # Discretisation
//!
//! `elements` cells of equal length on a grid fixed in the patch (scaled
//! with the patch half-length a). Each step is semi-Lagrangian: a cell's new
//! deflection is the old field at the point its material came from,
//! x + V_r dt (linear interpolation, zero at the leading edge), plus the slip
//! displacement over the time it spent in the patch (all of dt, or since it
//! entered). That is exact for any step length when the field is linear (full
//! adhesion), stable at any speed, and at standstill reduces to integrating
//! each bristle in place. A held car is therefore held by the bristles'
//! static friction: every element is an elastic bristle with a Coulomb limit,
//! stepped with backward Euler (the Dahl/LuGre idea of Chrono's TMeasy,
//! one per element), so no separate low-speed state is needed.
//!
//! Sliding is an implicit return to the friction limit (closest point in the
//! bristle's energy norm, i.e. maximum dissipation). The limit is an ellipse
//! (f_x / mu_x)^2 + (f_y / mu_y)^2 <= (q_z dx)^2, so the tire can grip
//! differently in x and y; in steady sliding the force points along the
//! slip velocity (Svendenius 2007, ch. 4).
//!
//! # Pressure and patch length
//!
//! q_z(x) proportional to 1 - |x / a|^n, n = 2 parabolic to ~4 trapezoidal,
//! normalised so the cells carry exactly Fz (full sliding gives exactly
//! mu Fz). The half-length a comes from the tire: a = c sqrt(R0 delta)
//! (`Tire::brush_half_length`).
//!
//! # Not yet here
//!
//! Friction is a constant mu (sliding speed, temperature and flash heating
//! are APE-168). No camber and no load dependence beyond the patch growing
//! with load, so the slip stiffness grows linearly with Fz (APE-195). No
//! turn slip or bore torque in the brush: the wheel keeps its own twist
//! model.

use crate::mf::TireForces;
use serde::Deserialize;

/// Most cells a brush may have (fixed-size state, no allocation per wheel).
pub const MAX_ELEMENTS: usize = 64;

/// Newton iterations for the carcass/brush coupling (2-3 typically).
const MAX_CARCASS_ITERATIONS: usize = 8;

/// Carcass force balance tolerance, per newton of load [-].
const CARCASS_TOLERANCE: f64 = 1e-5;

/// Newton iterations for the anisotropic friction return (exact in one
/// when x and y match). The result is put exactly on the limit after, so
/// the iterations only refine its direction.
const MAX_RETURN_ITERATIONS: usize = 4;

/// Relative accuracy of the friction return's direction.
const RETURN_TOLERANCE: f64 = 1e-6;

fn default_elements() -> usize {
    30
}

/// Brush parameters, the optional `[brush]` section of a tire file.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Brush {
    /// Cells along the contact patch.
    #[serde(default = "default_elements")]
    pub elements: usize,
    /// c in a = c sqrt(R0 delta) [-] (Chrono uses about 1.0 - 1.2).
    pub patch_length_factor: f64,
    /// n in q_z proportional to 1 - |x / a|^n [-]: 2 parabolic, ~4 trapezoidal.
    pub pressure_exponent: f64,
    /// Longitudinal bristle stiffness per unit patch length c_px [N/m^2].
    /// Slip stiffness (per unit theoretical slip) C_x = 2 c_px a^2.
    pub stiffness_x: f64,
    /// Lateral bristle stiffness per unit patch length c_py [N/m^2].
    pub stiffness_y: f64,
    /// Friction coefficient along the wheel mu_x [-].
    pub friction_x: f64,
    /// Friction coefficient across the wheel mu_y [-].
    pub friction_y: f64,
}

impl Brush {
    pub fn validate(&self) -> Result<(), String> {
        let checks = [
            ((2..=MAX_ELEMENTS).contains(&self.elements), "brush.elements must be 2 ..= 64"),
            (self.patch_length_factor > 0.0, "brush.patch_length_factor must be > 0"),
            (self.pressure_exponent >= 1.0, "brush.pressure_exponent must be >= 1"),
            (self.stiffness_x > 0.0, "brush.stiffness_x must be > 0"),
            (self.stiffness_y > 0.0, "brush.stiffness_y must be > 0"),
            (self.friction_x > 0.0, "brush.friction_x must be > 0"),
            (self.friction_y > 0.0, "brush.friction_y must be > 0"),
        ];
        for (ok, msg) in checks {
            if !ok {
                return Err(msg.to_owned());
            }
        }
        Ok(())
    }

    /// Slip stiffness per unit theoretical slip C_x = 2 c_px a^2 [N].
    pub fn slip_stiffness_x(&self, half_length: f64) -> f64 {
        2.0 * self.stiffness_x * half_length * half_length
    }

    /// Cornering stiffness per unit theoretical slip C_y = 2 c_py a^2 [N].
    pub fn slip_stiffness_y(&self, half_length: f64) -> f64 {
        2.0 * self.stiffness_y * half_length * half_length
    }

    /// Advance the brush and its carcass by `dt` and return the forces.
    pub fn step(&self, state: &mut BrushState, input: &BrushInput, dt: f64) -> BrushOutput {
        let n = self.elements;
        let a = input.half_length;
        if input.fz <= 0.0 || a <= 0.0 || dt <= 0.0 {
            state.reset();
            return BrushOutput::default();
        }
        let dx = 2.0 * a / n as f64;
        let weights = state.pressure_weights(n, self.pressure_exponent);
        let load = input.grip.max(0.0) * input.fz;
        let vr = input.rolling_speed;
        let travel = vr * dt / a; // in units of xi

        // Where each cell's material was at the start of the step, and how
        // long it has been in the patch.
        let mut cells = [Cell::default(); MAX_ELEMENTS];
        for (i, cell) in cells.iter_mut().enumerate().take(n) {
            let x = cell_centre(i, n);
            let from = x + travel;
            let (u0, v0, tau) = if from > 1.0 {
                (0.0, 0.0, (1.0 - x) * a / vr)
            } else if from < -1.0 {
                (0.0, 0.0, (-1.0 - x) * a / vr)
            } else {
                let (u0, v0) = sample(&state.u[..n], &state.v[..n], from);
                (u0, v0, dt)
            };
            *cell = Cell { x: x * a, limit: load * weights[i], u0, v0, tau };
        }

        let k = [self.stiffness_x * dx, self.stiffness_y * dx];
        let mu = [self.friction_x, self.friction_y];
        let c = &input.carcass;
        let spring = [c.stiffness_x, c.stiffness_y];
        let damper = [c.damping_x.max(0.0), c.damping_y.max(0.0)];
        let rigid = spring.map(|s| !s.is_finite());
        let e0 = state.carcass;
        let slip = [input.slip_velocity_x, -input.lateral_velocity];
        let tolerance = CARCASS_TOLERANCE * (1.0 + input.fz);
        // Newton on the carcass balance k (e0 + de) + d de / dt = F(de):
        // moving the base by de takes de / dt off the slip of every cell
        // for the time it spends in the patch.
        // Start from the last step's carcass motion (it moves smoothly).
        let mut de = [0, 1].map(|ax| if rigid[ax] { 0.0 } else { state.carcass_step[ax] });
        let mut out = Solved::default();
        let mut iterations = 0;
        while iterations < MAX_CARCASS_ITERATIONS {
            iterations += 1;
            let s = [slip[0] - de[0] / dt, slip[1] - de[1] / dt];
            evaluate(&cells[..n], k, mu, s, &mut out);
            if rigid[0] && rigid[1] {
                break;
            }
            let residual = [0, 1].map(|ax| {
                if rigid[ax] { 0.0 } else { out.force[ax] - spring[ax] * (e0[ax] + de[ax]) - damper[ax] * de[ax] / dt }
            });
            if residual[0].abs() <= tolerance && residual[1].abs() <= tolerance || iterations == MAX_CARCASS_ITERATIONS {
                break;
            }
            // -d(residual)/d(de): the cells' tangent stiffness (per unit
            // slip displacement, out.tangent) over dt, plus the carcass.
            let mut m = [[0.0; 2]; 2];
            for (r, row) in m.iter_mut().enumerate() {
                for (col, v) in row.iter_mut().enumerate() {
                    *v = out.tangent[r][col] / dt;
                }
                row[r] += spring[r] + damper[r] / dt;
            }
            let step = if rigid[0] {
                [0.0, residual[1] / m[1][1]]
            } else if rigid[1] {
                [residual[0] / m[0][0], 0.0]
            } else {
                let det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
                [(m[1][1] * residual[0] - m[0][1] * residual[1]) / det, (m[0][0] * residual[1] - m[1][0] * residual[0]) / det]
            };
            de[0] += step[0];
            de[1] += step[1];
        }

        let e = [0, 1].map(|axis| if rigid[axis] { 0.0 } else { e0[axis] + de[axis] });
        let mut mz = 0.0;
        for (i, cell) in cells.iter().enumerate().take(n) {
            let (fx, fy) = (out.fx[i], out.fy[i]);
            let (u, v) = (fx / k[0], fy / k[1]);
            state.u[i] = u;
            state.v[i] = v;
            // Each bristle force acts at its tip: (x + e_x + u, e_y + v).
            mz += (cell.x + e[0] + u) * fy - (e[1] + v) * fx;
        }
        state.carcass_step = [e[0] - e0[0], e[1] - e0[1]];
        state.carcass = e;
        BrushOutput {
            forces: TireForces { fx: out.force[0], fy: out.force[1], mz },
            sliding: out.sliding as f64 / n as f64,
            carcass_deflection: e,
            iterations,
        }
    }

    /// Steady-state forces at practical slip (kappa, alpha), the same for any
    /// carcass (in a steady state its deflection does not change). Computed
    /// as one step long enough for every cell to enter during it: exact in
    /// pure slip, and in combined slip when the x and y friction and
    /// stiffness match. Theoretical slip is kappa / (1 + kappa) and
    /// tan(alpha) / (1 + kappa).
    pub fn steady_state(&self, fz: f64, half_length: f64, kappa: f64, alpha: f64, grip: f64) -> BrushOutput {
        let vx = 1.0;
        let vr = (vx * (1.0 + kappa)).max(1e-9);
        let input = BrushInput {
            fz,
            half_length,
            rolling_speed: vr,
            slip_velocity_x: vr - vx,
            lateral_velocity: -vx * alpha.tan(),
            grip,
            carcass: Carcass::RIGID,
        };
        // Every cell enters during the step: tau = (a - x) / V_r.
        let dt = 2.0 * half_length / vr * (1.0 + 1e-9);
        self.step(&mut BrushState::default(), &input, dt)
    }
}

/// The carcass between rim and brush base.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Carcass {
    /// Longitudinal stiffness [N/m]; infinite for a rigid carcass.
    pub stiffness_x: f64,
    /// Lateral stiffness [N/m]; infinite for a rigid carcass.
    pub stiffness_y: f64,
    /// Longitudinal damping [N s/m].
    pub damping_x: f64,
    /// Lateral damping [N s/m].
    pub damping_y: f64,
}

impl Carcass {
    pub const RIGID: Self = Self { stiffness_x: f64::INFINITY, stiffness_y: f64::INFINITY, damping_x: 0.0, damping_y: 0.0 };
}

/// Per-step inputs, wheel frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrushInput {
    /// Vertical load [N].
    pub fz: f64,
    /// Contact-patch half-length a [m].
    pub half_length: f64,
    /// Rolling speed of the tread V_r = omega r_e [m/s].
    pub rolling_speed: f64,
    /// Longitudinal slip velocity V_sx = V_r - V_x [m/s] (> 0 driving).
    pub slip_velocity_x: f64,
    /// Wheel-centre velocity sideways V_y [m/s].
    pub lateral_velocity: f64,
    /// Friction scale (surface, temperature) [-].
    pub grip: f64,
    pub carcass: Carcass,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BrushOutput {
    pub forces: TireForces,
    /// Fraction of the cells sliding [-].
    pub sliding: f64,
    /// Brush base deflection relative to the rim (x, y) [m].
    pub carcass_deflection: [f64; 2],
    /// Carcass/brush solver iterations this step.
    pub iterations: usize,
}

/// Bristle deflections and the carcass deflection, carried between steps.
#[derive(Debug, Clone, Copy)]
pub struct BrushState {
    u: [f64; MAX_ELEMENTS],
    v: [f64; MAX_ELEMENTS],
    carcass: [f64; 2],
    /// The carcass deflection's change over the last step [m].
    carcass_step: [f64; 2],
    /// Each cell's share of the load (cached: depends only on the cell count
    /// and pressure exponent in `weights_for`).
    weights: [f64; MAX_ELEMENTS],
    weights_for: (usize, u64),
}

impl Default for BrushState {
    fn default() -> Self {
        Self { u: [0.0; MAX_ELEMENTS], v: [0.0; MAX_ELEMENTS], carcass: [0.0; 2], carcass_step: [0.0; 2], weights: [0.0; MAX_ELEMENTS], weights_for: (0, 0) }
    }
}

impl BrushState {
    /// Undeflected: the tire off the ground, or a fresh start.
    pub fn reset(&mut self) {
        self.u = [0.0; MAX_ELEMENTS];
        self.v = [0.0; MAX_ELEMENTS];
        self.carcass = [0.0; 2];
        self.carcass_step = [0.0; 2];
    }

    /// q_z(x_i) dx / Fz for each cell: proportional to 1 - |x / a|^n,
    /// normalised on the cells themselves so full sliding is exactly mu Fz.
    fn pressure_weights(&mut self, n: usize, exponent: f64) -> [f64; MAX_ELEMENTS] {
        let key = (n, exponent.to_bits());
        if self.weights_for != key {
            let shape = |i: usize| 1.0 - cell_centre(i, n).abs().powf(exponent);
            let sum: f64 = (0..n).map(shape).sum();
            self.weights = [0.0; MAX_ELEMENTS];
            for (i, w) in self.weights.iter_mut().enumerate().take(n) {
                *w = shape(i) / sum;
            }
            self.weights_for = key;
        }
        self.weights
    }

    /// Bristle deflections (u, v) of the first `elements` cells, trailing
    /// edge first [m].
    pub fn deflections(&self, elements: usize) -> (&[f64], &[f64]) {
        (&self.u[..elements], &self.v[..elements])
    }

    /// Brush base deflection relative to the rim (x, y) [m].
    pub fn carcass_deflection(&self) -> [f64; 2] {
        self.carcass
    }
}

/// Equal deflections (the cached pressure weights don't count).
impl PartialEq for BrushState {
    fn eq(&self, other: &Self) -> bool {
        self.u == other.u && self.v == other.v && self.carcass == other.carcass
    }
}

/// Centre of cell i of n in xi = x / a, trailing edge (-1) first.
fn cell_centre(i: usize, n: usize) -> f64 {
    -1.0 + (2 * i + 1) as f64 / n as f64
}

#[derive(Debug, Clone, Copy, Default)]
struct Cell {
    /// Position along the patch [m].
    x: f64,
    /// Friction limit q_z dx (times grip) [N].
    limit: f64,
    /// Deflection carried in from where the material was [m].
    u0: f64,
    v0: f64,
    /// Time in the patch during this step [s].
    tau: f64,
}

#[derive(Debug, Clone, Copy)]
struct Solved {
    fx: [f64; MAX_ELEMENTS],
    fy: [f64; MAX_ELEMENTS],
    force: [f64; 2],
    /// d(force) / d(slip displacement of the base) [N/m], summed over the
    /// cells weighted by their time in the patch over dt... per unit slip
    /// velocity: d(force) / d(s) [N s/m].
    tangent: [[f64; 2]; 2],
    sliding: usize,
}

impl Default for Solved {
    fn default() -> Self {
        Self { fx: [0.0; MAX_ELEMENTS], fy: [0.0; MAX_ELEMENTS], force: [0.0; 2], tangent: [[0.0; 2]; 2], sliding: 0 }
    }
}

/// Bristle forces for base slip velocity `s` over the step, and their
/// tangent d(force) / d(s) for the carcass solve.
fn evaluate(cells: &[Cell], k: [f64; 2], mu: [f64; 2], s: [f64; 2], out: &mut Solved) {
    out.force = [0.0; 2];
    out.tangent = [[0.0; 2]; 2];
    out.sliding = 0;
    for (i, c) in cells.iter().enumerate() {
        let gx = k[0] * (c.u0 + s[0] * c.tau);
        let gy = k[1] * (c.v0 + s[1] * c.tau);
        let (zx, zy) = (gx / mu[0], gy / mu[1]);
        let r2 = zx * zx + zy * zy;
        let (fx, fy) = if r2 <= c.limit * c.limit {
            out.tangent[0][0] += k[0] * c.tau;
            out.tangent[1][1] += k[1] * c.tau;
            (gx, gy)
        } else {
            out.sliding += 1;
            // Tangent of the radial return in the friction-scaled plane
            // (exact when x and y scale alike, close enough for Newton
            // otherwise): only the part across the limit's normal moves.
            let r = r2.sqrt();
            let (nx, ny) = (zx / r, zy / r);
            let g = c.limit / r * c.tau;
            out.tangent[0][0] += g * (1.0 - nx * nx) * k[0];
            out.tangent[0][1] -= g * nx * ny * mu[0] / mu[1] * k[1];
            out.tangent[1][0] -= g * nx * ny * mu[1] / mu[0] * k[0];
            out.tangent[1][1] += g * (1.0 - ny * ny) * k[1];
            friction_return(gx, gy, r, k, mu, c.limit)
        };
        out.fx[i] = fx;
        out.fy[i] = fy;
        out.force[0] += fx;
        out.force[1] += fy;
    }
}

/// Return the trial force (gx, gy) of a bristle with stiffness k to the
/// friction ellipse (f_x / mu_x)^2 + (f_y / mu_y)^2 = limit^2 along the
/// closest point in the bristle's energy norm: the tip slides along the
/// ellipse's normal (associative flow, maximum dissipation). With
/// f = g / (1 + lambda k / mu^2) per axis, lambda solves one convex scalar
/// equation; Newton from below converges monotonically.
/// `r` is the trial force's norm in the friction-scaled plane.
fn friction_return(gx: f64, gy: f64, r: f64, k: [f64; 2], mu: [f64; 2], limit: f64) -> (f64, f64) {
    if limit <= 0.0 {
        return (0.0, 0.0);
    }
    let (sx, sy) = (gx / mu[0], gy / mu[1]);
    let b = [k[0] / (mu[0] * mu[0]), k[1] / (mu[1] * mu[1])];
    // Lower bound: both axes shrinking as fast as the faster one.
    let mut lambda = (r / limit - 1.0) / b[0].max(b[1]);
    if b[0] != b[1] {
        for _ in 0..MAX_RETURN_ITERATIONS {
            let (px, py) = (1.0 + lambda * b[0], 1.0 + lambda * b[1]);
            let (ax, ay) = (sx / px, sy / py);
            let h = (ax * ax + ay * ay).sqrt();
            let phi = h - limit;
            if phi <= RETURN_TOLERANCE * limit {
                break;
            }
            let dh = -(ax * ax * b[0] / px + ay * ay * b[1] / py) / h;
            lambda -= phi / dh;
        }
    }
    let (fx, fy) = (gx / (1.0 + lambda * b[0]), gy / (1.0 + lambda * b[1]));
    // Land exactly on the limit.
    let scale = limit / ((fx / mu[0]).powi(2) + (fy / mu[1]).powi(2)).sqrt();
    (fx * scale, fy * scale)
}

/// Linear interpolation of two cell fields at xi (cell centres at
/// -1 + (2i + 1) / n), falling to zero at the patch edges (an edge sampled
/// here is always the leading one: material comes from upstream).
fn sample(u: &[f64], v: &[f64], xi: f64) -> (f64, f64) {
    let n = u.len();
    let p = (xi + 1.0) * n as f64 * 0.5 - 0.5;
    let last = (n - 1) as f64;
    if p <= 0.0 {
        let w = (2.0 * (p + 0.5)).max(0.0);
        (u[0] * w, v[0] * w)
    } else if p >= last {
        let w = (2.0 * (last + 0.5 - p)).max(0.0);
        (u[n - 1] * w, v[n - 1] * w)
    } else {
        let i = p as usize;
        let f = p - i as f64;
        (u[i] * (1.0 - f) + u[i + 1] * f, v[i] * (1.0 - f) + v[i + 1] * f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Isotropic, parabolic: the case Svendenius's closed forms cover.
    fn parabolic() -> Brush {
        Brush {
            elements: 30,
            patch_length_factor: 1.0,
            pressure_exponent: 2.0,
            stiffness_x: 8.0e6,
            stiffness_y: 8.0e6,
            friction_x: 1.4,
            friction_y: 1.4,
        }
    }

    const FZ: f64 = 1500.0;
    const A: f64 = 0.05;

    fn rolling(slip_x: f64, slip_y: f64, carcass: Carcass) -> BrushInput {
        rolling_at(20.0, slip_x, slip_y, carcass)
    }

    /// Theoretical slips: V_sx / V_r and -V_y / V_r.
    fn rolling_at(vr: f64, slip_x: f64, slip_y: f64, carcass: Carcass) -> BrushInput {
        BrushInput {
            fz: FZ,
            half_length: A,
            rolling_speed: vr,
            slip_velocity_x: slip_x * vr,
            lateral_velocity: -slip_y * vr,
            grip: 1.0,
            carcass,
        }
    }

    /// Svendenius / Pacejka parabolic brush, rigid carcass, pure slip:
    /// theta = C sigma / (3 mu Fz); F = mu Fz (3 theta - 3 theta^2 + theta^3)
    /// and Mz = -mu Fz a theta (1 - theta)^3 up to full sliding at theta = 1.
    #[test]
    fn steady_state_matches_the_closed_forms() {
        let b = parabolic();
        let c = b.slip_stiffness_y(A);
        let mu_fz = b.friction_y * FZ;
        for theta in [0.02, 0.1, 0.3, 0.5, 0.7, 0.9, 1.0, 1.5] {
            let sigma = theta * 3.0 * mu_fz / c;
            let t = theta.min(1.0);
            let fy = mu_fz * (3.0 * t - 3.0 * t * t + t * t * t);
            let mz = -mu_fz * A * t * (1.0 - t).powi(3);
            // Stepped to steady state at 1 kHz, and in one step.
            let mut s = BrushState::default();
            let mut out = BrushOutput::default();
            for _ in 0..200 {
                out = b.step(&mut s, &rolling(0.0, sigma, Carcass::RIGID), 1e-3);
            }
            let one = b.steady_state(FZ, A, 0.0, sigma.atan(), 1.0);
            for o in [out, one] {
                // Midpoint cells near the slide transition: within 0.1 % of mu Fz.
                assert!((o.forces.fy - fy).abs() < 1e-3 * mu_fz, "theta {theta}: Fy {} vs {fy}", o.forces.fy);
                assert!((o.forces.mz - mz).abs() < 5e-3 * mu_fz * A, "theta {theta}: Mz {} vs {mz}", o.forces.mz);
                assert!(o.forces.fx.abs() < 1e-9);
                // Sliding starts at x_s = a (2 theta - 1): a share theta slides.
                assert!((o.sliding - t).abs() <= 1.0 / 30.0 + 1e-9, "theta {theta}: sliding {}", o.sliding);
            }
        }
        // Longitudinal is the same law with c_px.
        let sigma = 0.3 * 3.0 * b.friction_x * FZ / b.slip_stiffness_x(A);
        let out = b.steady_state(FZ, A, sigma / (1.0 - sigma), 0.0, 1.0);
        let fx = b.friction_x * FZ * (0.9 - 0.27 + 0.027);
        assert!((out.forces.fx - fx).abs() < 1e-3 * b.friction_x * FZ, "Fx {} vs {fx}", out.forces.fx);
    }

    /// Small slip: C_x = 2 c_px a^2, C_y = 2 c_py a^2, C_z = C_y a / 3.
    #[test]
    fn slip_stiffnesses() {
        let mut b = parabolic();
        b.stiffness_x = 1.2e7;
        let sigma = 1e-4;
        let x = b.steady_state(FZ, A, sigma / (1.0 - sigma), 0.0, 1.0).forces;
        let y = b.steady_state(FZ, A, 0.0, sigma.atan(), 1.0).forces;
        let (cx, cy) = (2.0 * 1.2e7 * A * A, 2.0 * 8.0e6 * A * A);
        assert!((x.fx / sigma / cx - 1.0).abs() < 1e-9, "C_x {}", x.fx / sigma);
        assert!((y.fy / sigma / cy - 1.0).abs() < 1e-9, "C_y {}", y.fy / sigma);
        // Midpoint cells: the moment's x^2 is off by 1 / n^2.
        assert!((-y.mz / sigma / (cy * A / 3.0) - 1.0).abs() < 2.0 / 900.0, "C_z {}", -y.mz / sigma);
    }

    /// Full sliding gives exactly mu Fz in the slip direction, for any
    /// pressure profile, and the friction ellipse in combined slip.
    #[test]
    fn full_sliding_force() {
        let mut b = parabolic();
        b.pressure_exponent = 4.0;
        b.friction_x = 1.5;
        b.stiffness_x = 1.1e7;
        let locked = b.steady_state(FZ, A, -1.0, 0.0, 1.0).forces;
        assert!((locked.fx + 1.5 * FZ).abs() < 1e-6 * FZ, "locked Fx {}", locked.fx);
        let side = b.steady_state(FZ, A, 0.0, 80f64.to_radians(), 0.8).forces;
        assert!((side.fy - 0.8 * 1.4 * FZ).abs() < 1e-6 * FZ, "sliding Fy {}", side.fy);
        let both = b.steady_state(FZ, A, -1.0, 30f64.to_radians(), 1.0).forces;
        let on_ellipse = (both.fx / 1.5).hypot(both.fy / 1.4) / FZ;
        assert!((on_ellipse - 1.0).abs() < 1e-9 && both.fx < 0.0 && both.fy > 0.0, "{both:?}");
    }

    /// Isotropic combined slip: the force follows the slip direction with
    /// the pure-slip magnitude at |sigma| (Svendenius ch. 4).
    #[test]
    fn isotropic_combined_slip() {
        let b = parabolic();
        let c = b.slip_stiffness_y(A);
        let (sx, sy) = (0.03, 0.04);
        let theta = c * 0.05 / (3.0 * b.friction_y * FZ);
        let f = b.friction_y * FZ * (3.0 * theta - 3.0 * theta * theta + theta.powi(3));
        let mut s = BrushState::default();
        let mut out = BrushOutput::default();
        for _ in 0..200 {
            out = b.step(&mut s, &rolling(sx, sy, Carcass::RIGID), 1e-3);
        }
        let (fx, fy) = (out.forces.fx, out.forces.fy);
        assert!((fx.hypot(fy) - f).abs() < 1e-3 * b.friction_y * FZ, "|F| {} vs {f}", fx.hypot(fy));
        assert!((fy / fx - sy / sx).abs() < 1e-3, "direction {}", fy / fx);
    }

    /// Distance rolled after a slip step, sampled every step.
    /// Slip small enough that every cell adheres (the parabolic pressure
    /// makes the trailing cell slide first).
    const STEP_SLIP: f64 = 0.001;

    fn step_response(b: &Brush, carcass: Carcass, lateral: bool, vr: f64, dt: f64, metres: f64) -> Vec<(f64, f64)> {
        let sigma = STEP_SLIP;
        let input = if lateral { rolling_at(vr, 0.0, sigma, carcass) } else { rolling_at(vr, sigma, 0.0, carcass) };
        let mut s = BrushState::default();
        let steps = (metres / (input.rolling_speed * dt)).ceil() as usize;
        (1..=steps)
            .map(|i| {
                let f = b.step(&mut s, &input, dt).forces;
                (i as f64 * input.rolling_speed * dt, if lateral { f.fy } else { f.fx })
            })
            .collect()
    }

    /// Rigid carcass: the force builds up as C sigma (2 a s - s^2 / 2) / (2 a^2)
    /// and is steady once the patch has rolled one contact length 2a. When
    /// a step moves the material a whole number of cells or more than a
    /// cell this is exact; when it moves a fraction of a cell (below ~1.2
    /// m/s per cell length per ms) the interpolation smears the kink where
    /// the slip started over a few cells: then within 2.4 % on the way and
    /// steady (0.1 %) by 1.3 contact lengths.
    #[test]
    fn rigid_carcass_settles_after_one_contact_length() {
        let b = parabolic();
        let steady = b.slip_stiffness_y(A) * STEP_SLIP;
        let cases = [(20.0, 1e-3, 0.0), (60.0, 1e-3, 0.0), (20.0, 1.0 / 360.0, 1e-3), (20.0, 1e-4, 0.012), (2.0, 1e-4, 0.024)];
        for (vr, dt, tolerance) in cases {
            let resp = step_response(&b, Carcass::RIGID, true, vr, dt, 0.4);
            for &(s, f) in &resp {
                let expected = if s < 2.0 * A { steady * (2.0 * A * s - 0.5 * s * s) / (2.0 * A * A) } else { steady };
                assert!((f - expected).abs() <= (tolerance + 1e-9) * steady, "{vr} m/s, dt {dt} s {s:.4}: {f} vs {expected}");
                if s >= 1.3 * 2.0 * A {
                    assert!((f / steady - 1.0).abs() < 1e-3, "{vr} m/s, dt {dt} s {s:.4}: {f} vs steady {steady}");
                }
            }
        }
    }

    /// Mean delay (distance) of the step response, sum of (1 - F / F_ss) ds:
    /// exactly the first-order relaxation length for a linear system.
    fn mean_delay(resp: &[(f64, f64)], steady: f64) -> f64 {
        let mut delay = 0.0;
        let mut prev = (0.0, 0.0);
        for &(s, f) in resp {
            delay += (1.0 - 0.5 * (f + prev.1) / steady) * (s - prev.0);
            prev = (s, f);
        }
        delay
    }

    /// With a carcass the relaxation length is the brush's own 2a/3 plus the
    /// carcass's C / k (series springs: the carcass must wind up C sigma / k
    /// while the slip catches up).
    #[test]
    fn carcass_adds_its_relaxation_length() {
        let b = parabolic();
        let carcass = Carcass { stiffness_x: 3.5e5, stiffness_y: 1.2e5, damping_x: 0.0, damping_y: 0.0 };
        // 1.8 cells a step: fine sampling, little smearing.
        let (vr, dt) = (60.0, 1e-4);
        let rigid = step_response(&b, Carcass::RIGID, true, vr, dt, 0.5);
        let steady = b.slip_stiffness_y(A) * STEP_SLIP;
        let d = mean_delay(&rigid, steady);
        assert!((d / (2.0 * A / 3.0) - 1.0).abs() < 0.01, "rigid: {d} vs {}", 2.0 * A / 3.0);
        for lateral in [false, true] {
            let (c, k) = if lateral { (b.slip_stiffness_y(A), carcass.stiffness_y) } else { (b.slip_stiffness_x(A), carcass.stiffness_x) };
            let resp = step_response(&b, carcass, lateral, vr, dt, 3.0);
            let steady = c * STEP_SLIP;
            assert!((resp.last().unwrap().1 / steady - 1.0).abs() < 1e-3);
            let d = mean_delay(&resp, steady);
            let sigma = 2.0 * A / 3.0 + c / k;
            assert!((d / sigma - 1.0).abs() < 0.01, "lateral {lateral}: {d} vs {sigma}");
        }
    }

    /// At standstill the bristles hold a load below the friction limit
    /// without creeping (static friction), and slide above it.
    #[test]
    fn standstill_holds_by_static_friction() {
        let b = parabolic();
        let carcass = Carcass { stiffness_x: 3.5e5, stiffness_y: 1.2e5, damping_x: 3000.0, damping_y: 6000.0 };
        let mut s = BrushState::default();
        let mut input = BrushInput { fz: FZ, half_length: A, rolling_speed: 0.0, slip_velocity_x: 0.0, lateral_velocity: 0.0, grip: 1.0, carcass };
        // Push the rim sideways by 1 mm, then hold it.
        input.lateral_velocity = -0.01;
        for _ in 0..100 {
            b.step(&mut s, &input, 1e-3);
        }
        input.lateral_velocity = 0.0;
        let held = (0..2000).map(|_| b.step(&mut s, &input, 1e-3).forces.fy).last().unwrap();
        // The base sits between rim spring and bristles: series stiffness.
        let k_brush = b.stiffness_y * 2.0 * A;
        let expected = 1e-3 / (1.0 / k_brush + 1.0 / 1.2e5);
        assert!((held / expected - 1.0).abs() < 1e-4, "held {held} vs {expected}");
        assert_eq!(b.step(&mut s, &input, 1e-3).sliding, 0.0);
        assert!(held < b.friction_y * FZ, "below the limit");
        // Keep pushing: it slides at mu Fz and stays there.
        input.lateral_velocity = -0.01;
        let out = (0..3000).map(|_| b.step(&mut s, &input, 1e-3)).last().unwrap();
        assert!((out.forces.fy / (b.friction_y * FZ) - 1.0).abs() < 1e-6, "sliding {}", out.forces.fy);
        assert_eq!(out.sliding, 1.0);
    }

    #[test]
    fn airborne_resets() {
        let b = parabolic();
        let mut s = BrushState::default();
        b.step(&mut s, &rolling(0.01, 0.02, Carcass::RIGID), 1e-3);
        assert_ne!(s, BrushState::default());
        let mut input = rolling(0.01, 0.02, Carcass::RIGID);
        input.fz = 0.0;
        assert_eq!(b.step(&mut s, &input, 1e-3), BrushOutput::default());
        assert_eq!(s, BrushState::default());
    }

    #[test]
    fn friction_return_lands_on_the_ellipse_along_its_normal() {
        let (k, mu, limit) = ([3.0e5, 1.0e5], [1.6, 1.2], 50.0);
        let (gx, gy) = (400.0, 300.0);
        let (fx, fy) = friction_return(gx, gy, (gx / mu[0]).hypot(gy / mu[1]), k, mu, limit);
        assert!(((fx / mu[0]).hypot(fy / mu[1]) / limit - 1.0).abs() < 1e-12);
        // Slide (deflection removed) is parallel to the ellipse normal.
        let (dx, dy) = ((gx - fx) / k[0], (gy - fy) / k[1]);
        let (nx, ny) = (fx / (mu[0] * mu[0]), fy / (mu[1] * mu[1]));
        assert!((dx * ny - dy * nx).abs() < 1e-9 * dx.hypot(dy) * nx.hypot(ny), "slide not along the normal");
    }

    #[test]
    fn sample_is_linear_and_zero_at_the_edges() {
        let field: Vec<f64> = (0..10).map(|i| 1.0 + i as f64).collect();
        let at = |xi| sample(&field, &field, xi).0;
        assert!((at(-0.9) - 1.0).abs() < 1e-12); // cell 0 centre
        assert!((at(-0.8) - 1.5).abs() < 1e-12);
        assert_eq!(at(1.0), 0.0);
        assert!((at(0.95) - 5.0).abs() < 1e-12);
        assert_eq!(at(-1.0), 0.0);
    }

    #[test]
    fn validation() {
        assert!(parabolic().validate().is_ok());
        for bad in [
            Brush { elements: 1, ..parabolic() },
            Brush { elements: 65, ..parabolic() },
            Brush { pressure_exponent: 0.5, ..parabolic() },
            Brush { friction_y: 0.0, ..parabolic() },
            Brush { stiffness_x: -1.0, ..parabolic() },
        ] {
            assert!(bad.validate().is_err(), "{bad:?}");
        }
    }
}

