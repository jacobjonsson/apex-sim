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
//! # Shape of the base: twist, stretch, bending and camber (APE-195)
//!
//! The lumped carcass above only translates the base, which changes no
//! steady force: on its own the slip stiffness stays 2 c_p a^2, linear in
//! Fz since a^2 grows with the deflection. A real tire's slip stiffnesses
//! saturate with load because the carcass also *deforms* under the patch:
//! part of the slip goes into the carcass instead of the tread. The base
//! therefore has up to four more shape modes, each optional (`None`: rigid)
//! and on its own stiffness (`BaseShape`, `mode_jacobian` below):
//!
//! - twist psi (y) and stretch eps (x), linear along the patch:
//!   y_b = e_y + psi x, driven by the moment of the bristle forces about
//!   the patch centre, k_psi psi = sum x f_y (and k_eps eps = sum x f_x).
//!   The twist is the carcass's yaw compliance of Pacejka's brush with a
//!   flexible carcass (*Tire and Vehicle Dynamics*, 3rd ed., ch. 3); the
//!   stretch its in-plane counterpart (the tread band shears more under the
//!   rear of the patch, where the forces are, than at the front). In
//!   adhesion C / (1 + beta_l), beta_l = (2/3) c_p a^3 / k: grows as a^3.
//!   Being driven by the moment, which collapses as the trailing cells
//!   slide, it unwinds near the peak and sharpens the knee of the curve.
//! - bending (x and y), parabolic: the tread band is a string on the
//!   sidewalls (Pacejka ch. 5, the stretched string): pulled sideways by
//!   the force F in the patch, it returns to the wheel plane outside the
//!   patch over its relaxation length sigma_c, so inside it is curved,
//!   y_b = e_y - q x^2 / (2a), with edge slopes q = F / Lambda,
//!   Lambda = k sigma_c (the carcass stiffness times that length). Tread
//!   rolling from the edge to the centre is carried sideways with the band
//!   and loses deflection: C / (1 + beta_b), beta_b = (2/3) c_p a^2 /
//!   Lambda, growing as a^2. Driven by the force, it keeps growing to the
//!   peak and rounds the knee, more so at high load (as the MF's E does).
//!   Kinematic: q follows the force rather than a strain energy.
//!
//! The fit (`brush_fit`) mixes the two to the MF's Kx(Fz), Ky(Fz) and curve
//! shapes; together C / ((1 + beta_l)(1 + beta_b)). Rolling carries tread
//! material through the shaped base, so a steady mode acts like extra slip
//! (a steady psi adds psi V_r to D v / D t; the bending takes off
//! q x V_r / a). The modes are solved implicitly with the carcass
//! translation, one Newton on up to six unknowns from each cell's tangent
//! (`Solved::cell_tangent`). Without them the brush is exactly the APE-167
//! model. They also set the relaxation length (`relaxation_lengths`).
//!
//! Camber bends the base too: a cambered ring pressed flat touches the road
//! along y_g(x) = x^2 sin(gamma) / (2 R0), the parabola of Pacejka's brush
//! with camber (ch. 3, camber thrust). Bristles enter at the leading edge
//! and stick, so in adhesion v = eps_g sin(gamma) (a^2 - x^2) / (2 R0):
//! thrust towards the lean (positive Fy for positive camber), symmetric, so
//! no twist and no moment until the trailing cells slide. eps_g (the
//! `camber_factor`) is the share of the ring's bending the base really
//! follows; a car tire's flexible tread band follows far less than a rigid
//! ring (Pacejka's epsilon_gamma). The camber parabola is taken to follow
//! the camber at once (no memory of its own), and the patch's length and
//! pressure do not change with camber.
//!
//! # Friction
//!
//! Without a `[brush.friction]` section mu_x and mu_y are constants. With
//! one (`crate::friction`, APE-168, APE-207) each cell's limit follows a
//! rubber friction law in the sliding speed, the surface temperature, the
//! flash temperature of its contacts (the law says whether that follows the
//! cell's own contact pressure) and its sliding history, and mu_x, mu_y
//! scale it per axis. The cell's limit is set once
//! per step, before the carcass and shape solve, and held through its
//! Newton (so the cells' tangents stay exact for it): the speed is the
//! base's slip speed at the solve's starting point (the base's shape modes
//! change each cell's slip a little about it; the law is logarithmic in
//! speed), and the sliding distance is the one the material carried in plus
//! the slide this step would make at the cold limit (so the history is that
//! at the end of the step, as for the deflections, whatever the step
//! length). Each cell's friction work (force times its slide) is the
//! brush's friction power, for the heat.
//!
//! # Not yet here
//!
//! No turn slip or bore torque in the brush: the wheel keeps its own twist
//! model.

use crate::friction::FrictionLaw;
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

/// A cell's slide below this in a step is rounding, not sliding [m].
const MIN_SLIDE: f64 = 1e-12;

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
    /// Friction coefficient along the wheel mu_x [-]; with a friction law,
    /// its scale along the wheel.
    pub friction_x: f64,
    /// Friction coefficient across the wheel mu_y [-]; with a friction law,
    /// its scale across the wheel.
    pub friction_y: f64,
    /// Stiffness of the base's stretch mode k_eps [N m] (generalised force
    /// sum x f_x per unit strain eps); none: rigid (module docs). Saturates
    /// C_x with load: C_x / (1 + (2/3) c_px a^3 / k_eps).
    #[serde(default)]
    pub stretch_stiffness: Option<f64>,
    /// Yaw (twist) stiffness of the base k_psi [N m/rad] against the moment
    /// sum x f_y; none: rigid. Saturates C_y with load the same way.
    #[serde(default)]
    pub twist_stiffness: Option<f64>,
    /// Longitudinal bending stiffness of the tread band Lambda_x [N]: under
    /// a force F the band in the patch curves to x_b = -(F / Lambda) x^2 /
    /// (2a), edge slopes F / Lambda (Lambda = carcass stiffness x the
    /// band's relaxation length outside the patch); none: straight.
    /// Saturates C_x with load: C_x / (1 + c_px a^2 (2/3) / Lambda_x).
    #[serde(default)]
    pub bending_stiffness_x: Option<f64>,
    /// Lateral bending stiffness of the tread band Lambda_y [N]; none:
    /// straight.
    #[serde(default)]
    pub bending_stiffness_y: Option<f64>,
    /// Share eps_g of a rigid ring's camber bending that the base follows
    /// [-]: camber stiffness (2/3) eps_g c_py a^3 / R0 per radian (over
    /// 1 + beta_b with the lateral bending). 0 (the default): no camber
    /// thrust.
    #[serde(default)]
    pub camber_factor: f64,
    /// Rubber friction law (`[brush.friction]`, optional): without it the
    /// friction is the constant mu_x, mu_y.
    #[serde(default)]
    pub friction: Option<FrictionLaw>,
}

impl Brush {
    pub fn validate(&self) -> Result<(), String> {
        let positive_or_none = |k: Option<f64>| k.is_none_or(|k| k > 0.0);
        let checks = [
            ((2..=MAX_ELEMENTS).contains(&self.elements), "brush.elements must be 2 ..= 64"),
            (self.patch_length_factor > 0.0, "brush.patch_length_factor must be > 0"),
            (self.pressure_exponent >= 1.0, "brush.pressure_exponent must be >= 1"),
            (self.stiffness_x > 0.0, "brush.stiffness_x must be > 0"),
            (self.stiffness_y > 0.0, "brush.stiffness_y must be > 0"),
            (self.friction_x > 0.0, "brush.friction_x must be > 0"),
            (self.friction_y > 0.0, "brush.friction_y must be > 0"),
            (positive_or_none(self.stretch_stiffness), "brush.stretch_stiffness must be > 0"),
            (positive_or_none(self.twist_stiffness), "brush.twist_stiffness must be > 0"),
            (positive_or_none(self.bending_stiffness_x), "brush.bending_stiffness_x must be > 0"),
            (positive_or_none(self.bending_stiffness_y), "brush.bending_stiffness_y must be > 0"),
            (self.camber_factor >= 0.0, "brush.camber_factor must be >= 0"),
        ];
        for (ok, msg) in checks {
            if !ok {
                return Err(msg.to_owned());
            }
        }
        self.friction.as_ref().map_or(Ok(()), FrictionLaw::validate)
    }

    /// Road speed of the steady-state curves [m/s]: the friction law's
    /// reference (the curves of a constant-mu brush don't depend on it).
    pub fn reference_speed(&self) -> f64 {
        self.friction.map_or(1.0, |f| f.reference_speed)
    }

    /// Surface temperature of the steady-state curves [K] (the friction
    /// law's reference; 0 without one, where it doesn't matter).
    pub fn reference_temperature(&self) -> f64 {
        self.friction.map_or(0.0, |f| f.reference_temperature())
    }

    /// The input of the steady-state curves at practical slip (kappa,
    /// alpha): [`BrushInput::at_slip`] at the reference speed and
    /// temperature, no camber.
    pub fn reference_input(&self, fz: f64, half_length: f64, kappa: f64, alpha: f64, grip: f64) -> BrushInput {
        BrushInput::at_slip(fz, half_length, kappa, alpha, grip).at(self.reference_speed(), self.reference_temperature())
    }

    /// Slip stiffness per unit theoretical slip C_x = 2 c_px a^2 [N], of the
    /// brush on a rigid base (see [`Self::effective_slip_stiffness`]).
    pub fn slip_stiffness_x(&self, half_length: f64) -> f64 {
        2.0 * self.stiffness_x * half_length * half_length
    }

    /// Cornering stiffness per unit theoretical slip C_y = 2 c_py a^2 [N],
    /// rigid base.
    pub fn slip_stiffness_y(&self, half_length: f64) -> f64 {
        2.0 * self.stiffness_y * half_length * half_length
    }

    /// The modes' stiffnesses (stretch, twist [N m]; bending x, y [N]),
    /// infinite when rigid.
    fn mode_stiffness(&self) -> [f64; MODES] {
        [self.stretch_stiffness, self.twist_stiffness, self.bending_stiffness_x, self.bending_stiffness_y].map(|k| k.unwrap_or(f64::INFINITY))
    }

    /// How much the base's shape modes take off each slip stiffness in
    /// adhesion, per axis (x, y): [beta_l, beta_b] in
    /// C / ((1 + beta_l) (1 + beta_b)). The linear mode's bristles resist it
    /// with sum k_i x_i^2 = (2/3) c_p a^3 (1 - 1/n^2), so
    /// beta_l = that / k_m; the bending takes sum k_i (a^2 - x_i^2) / (2a)
    /// = c_p a^2 (2/3 + 1/(3 n^2)) per unit edge slope, so beta_b = that /
    /// Lambda. Zero for a rigid mode.
    pub fn shape_compliance(&self, half_length: f64) -> [[f64; 2]; 2] {
        let a = half_length;
        let n = self.elements as f64;
        let linear = 2.0 / 3.0 * a.powi(3) * (1.0 - 1.0 / (n * n));
        let bending = a * a * (2.0 / 3.0 + 1.0 / (3.0 * n * n));
        let k = self.mode_stiffness();
        let ratio = |c_p: f64, geometry: f64, k: f64| if k.is_finite() { c_p * geometry / k } else { 0.0 };
        [
            [ratio(self.stiffness_x, linear, k[0]), ratio(self.stiffness_x, bending, k[2])],
            [ratio(self.stiffness_y, linear, k[1]), ratio(self.stiffness_y, bending, k[3])],
        ]
    }

    /// Slip stiffnesses at zero slip (C_x, C_y) [N] with the base's shape
    /// modes: C / ((1 + beta_l) (1 + beta_b)) (module docs).
    pub fn effective_slip_stiffness(&self, half_length: f64) -> [f64; 2] {
        let beta = self.shape_compliance(half_length);
        let rigid = [self.slip_stiffness_x(half_length), self.slip_stiffness_y(half_length)];
        [0, 1].map(|ax| rigid[ax] / ((1.0 + beta[ax][0]) * (1.0 + beta[ax][1])))
    }

    /// Relaxation lengths (sigma_x, sigma_y) [m] in the linear range, the
    /// mean delay of the force after a slip step, on a carcass with
    /// translation stiffnesses `carcass`. With m_l = 1 / (1 + beta_l),
    /// m_b = 1 / (1 + beta_b) and C' the effective slip stiffness:
    ///
    /// sigma = 2a/3 + C' / k - (1 - m_l) a (1 + 1 / (3 m_l)) - 3/2 beta_b m_b m_l a
    ///
    /// 2a/3 from the brush and C' / k from the carcass translation, as
    /// before; both shape modes shorten it. A slip step first loads the
    /// leading edge, whose moment turns the base into the slip (the linear
    /// mode), and the bending only grows with the force, so the force rises
    /// sooner and settles back (derived to first order in the Laplace
    /// variable of the rolled distance, continuous brush).
    pub fn relaxation_lengths(&self, half_length: f64, carcass: &Carcass) -> [f64; 2] {
        let a = half_length;
        let beta = self.shape_compliance(a);
        let c = self.effective_slip_stiffness(a);
        let k = [carcass.stiffness_x, carcass.stiffness_y];
        [0, 1].map(|ax| {
            let m = 1.0 / (1.0 + beta[ax][0]);
            let mb = 1.0 / (1.0 + beta[ax][1]);
            2.0 * a / 3.0 + c[ax] / k[ax] - (1.0 - m) * a * (1.0 + 1.0 / (3.0 * m)) - 1.5 * beta[ax][1] * mb * m * a
        })
    }

    /// Camber stiffness dFy/dgamma at zero slip [N/rad] on a ring of radius
    /// `radius` [m] in adhesion: sum k_i eps_g (a^2 - x_i^2) / (2 R0)
    /// = eps_g c_py a^3 (2/3 + 1/(3 n^2)) / R0, less the lateral bending's
    /// share (1 + beta_b) (the twist sees no moment: the parabola is
    /// symmetric).
    pub fn camber_stiffness(&self, half_length: f64, radius: f64) -> f64 {
        let n = self.elements as f64;
        let beta = self.shape_compliance(half_length)[1][1];
        self.camber_factor * self.stiffness_y * half_length.powi(3) * (2.0 / 3.0 + 1.0 / (3.0 * n * n)) / radius / (1.0 + beta)
    }

    /// Advance the brush and its carcass by `dt` and return the forces.
    pub fn step(&self, state: &mut BrushState, input: &BrushInput, dt: f64) -> BrushOutput {
        self.advance(state, input, dt, false)
    }

    /// `step`, or with `steady` the base's shape held over the step (its
    /// steady state: no change from where the material came from).
    fn advance(&self, state: &mut BrushState, input: &BrushInput, dt: f64, steady: bool) -> BrushOutput {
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
        let base = self.base_shape(input, state.shape, steady);

        // Where each cell's material was at the start of the step, and how
        // long it has been in the patch.
        let law = self.friction.as_ref();
        let mut cells = [Cell::default(); MAX_ELEMENTS];
        // Carried-in deflections without the shape modes' new amplitudes.
        let mut carried = [[0.0; 2]; MAX_ELEMENTS];
        for (i, cell) in cells.iter_mut().enumerate().take(n) {
            let x = cell_centre(i, n);
            let from = x + travel;
            let (u0, v0, slid0, tau, from) = if from > 1.0 {
                (0.0, 0.0, 0.0, (1.0 - x) * a / vr, 1.0)
            } else if from < -1.0 {
                (0.0, 0.0, 0.0, (-1.0 - x) * a / vr, -1.0)
            } else {
                let (u0, v0) = sample(&state.u[..n], &state.v[..n], from);
                let slid0 = if law.is_some() { sample(&state.slid[..n], &state.slid[..n], from).0 } else { 0.0 };
                (u0, v0, slid0, dt, from)
            };
            let moved = base.moved(from * a, x * a, tau / dt);
            carried[i] = [u0 + moved.carried[0], v0 + moved.carried[1]];
            *cell = Cell { x: x * a, limit: load * weights[i], u0: carried[i][0], v0: carried[i][1], slid0, tau, mode: moved.mode };
        }

        let k = [self.stiffness_x * dx, self.stiffness_y * dx];
        let mu = [self.friction_x, self.friction_y];
        let c = &input.carcass;
        let spring = [c.stiffness_x, c.stiffness_y];
        let damper = [c.damping_x.max(0.0), c.damping_y.max(0.0)];
        let e0 = state.carcass;
        let slip = [input.slip_velocity_x, -input.lateral_velocity];
        let tolerance = CARCASS_TOLERANCE * (1.0 + input.fz);
        // Unknowns: the carcass translation over the step (de_x, de_y), then
        // the base modes' new amplitudes q. Newton on the carcass balance
        // k (e0 + de) + d de / dt = F and the modes' k_m q = drive: moving
        // the base by de takes de / dt off the slip of every cell for the
        // time it spends in the patch; a mode moves cell i by q mode_i.
        let mut active = [false; UNKNOWNS];
        active[0] = spring[0].is_finite();
        active[1] = spring[1].is_finite();
        for m in 0..MODES {
            active[2 + m] = base.stiffness[m].is_finite();
        }
        let shaped = active[2..].contains(&true);
        // Start from the last step's carcass motion and shape (they move smoothly).
        let mut z = [0.0; UNKNOWNS];
        z[..2].copy_from_slice(&state.carcass_step);
        z[2..].copy_from_slice(&base.old);
        for (zi, on) in z.iter_mut().zip(active) {
            if !on {
                *zi = 0.0;
            }
        }
        let place = |cells: &mut [Cell], z: &[f64; UNKNOWNS]| {
            for (cell, from) in cells.iter_mut().zip(&carried) {
                cell.u0 = from[0] + z[2] * cell.mode[0] + z[4] * cell.mode[1];
                cell.v0 = from[1] + z[3] * cell.mode[0] + z[5] * cell.mode[1];
            }
        };
        if let Some(law) = law {
            // The cells' friction limits for this step, from the solve's
            // starting point; held through the Newton below.
            if shaped {
                place(&mut cells[..n], &z);
            }
            let s = [slip[0] - z[0] / dt, slip[1] - z[1] / dt];
            set_friction(law, &mut cells[..n], &weights, input, a, s, k, mu);
        }
        let mut out = Solved::default();
        let mut iterations = 0;
        let mut s = slip;
        while iterations < MAX_CARCASS_ITERATIONS {
            iterations += 1;
            s = [slip[0] - z[0] / dt, slip[1] - z[1] / dt];
            if shaped {
                place(&mut cells[..n], &z);
            }
            evaluate(&cells[..n], k, mu, s, &mut out);
            if !active.contains(&true) {
                break;
            }
            let drive = if shaped { mode_drives(&cells[..n], &out) } else { [0.0; MODES] };
            let mut residual = [0.0; UNKNOWNS];
            let mut scale = [1.0; UNKNOWNS];
            for ax in 0..2 {
                residual[ax] = out.force[ax] - spring[ax] * (e0[ax] + z[ax]) - damper[ax] * z[ax] / dt;
            }
            for m in 0..MODES {
                residual[2 + m] = drive[m] - base.stiffness[m] * z[2 + m];
                scale[2 + m] = if m < 2 { a } else { 1.0 };
            }
            for (r, on) in residual.iter_mut().zip(active) {
                if !on {
                    *r = 0.0;
                }
            }
            let converged = (0..UNKNOWNS).all(|j| residual[j].abs() <= tolerance * scale[j]);
            if converged || iterations == MAX_CARCASS_ITERATIONS {
                break;
            }
            // -d(residual)/d(z): the cells' tangent stiffness (per unit
            // slip displacement, out.tangent) over dt, plus the carcass.
            let mut m = [[0.0; UNKNOWNS]; UNKNOWNS];
            for (r, row) in m.iter_mut().take(2).enumerate() {
                row[0] = out.tangent[r][0] / dt;
                row[1] = out.tangent[r][1] / dt;
                row[r] += spring[r] + damper[r] / dt;
            }
            if shaped {
                mode_jacobian(&cells[..n], &out, dt, &mut m);
                for j in 0..MODES {
                    m[2 + j][2 + j] += base.stiffness[j];
                }
            }
            let step = solve_active(m, residual, active);
            for (zi, d) in z.iter_mut().zip(step) {
                *zi += d;
            }
        }

        let e = [0, 1].map(|axis| if active[axis] { e0[axis] + z[axis] } else { 0.0 });
        let mut shape = [0.0; MODES];
        shape.copy_from_slice(&z[2..]);
        let (mut mz, mut work) = (0.0, 0.0);
        for (i, cell) in cells.iter().enumerate().take(n) {
            let (fx, fy) = (out.fx[i], out.fy[i]);
            let (u, v) = (fx / k[0], fy / k[1]);
            // The tip's slide this step: the trial deflection (the base's
            // motion, shape included, with the tip stuck) less the final.
            let (slide_x, slide_y) = (cell.u0 + s[0] * cell.tau - u, cell.v0 + s[1] * cell.tau - v);
            work += fx * slide_x + fy * slide_y;
            if law.is_some() {
                let slide = (slide_x * slide_x + slide_y * slide_y).sqrt();
                state.slid[i] = cell.slid0 + if slide > MIN_SLIDE { slide } else { 0.0 };
            }
            state.u[i] = u;
            state.v[i] = v;
            // Each bristle force acts at its tip: the base (x + e_x, e_y)
            // plus its shape there, plus the deflection (u, v).
            let [bx, by] = base.offset(cell.x, &shape);
            mz += (cell.x + e[0] + bx + u) * fy - (e[1] + by + v) * fx;
        }
        state.carcass_step = [e[0] - e0[0], e[1] - e0[1]];
        state.carcass = e;
        state.shape = shape;
        BrushOutput {
            forces: TireForces { fx: out.force[0], fy: out.force[1], mz },
            sliding: out.sliding as f64 / n as f64,
            carcass_deflection: e,
            carcass_shape: shape,
            iterations,
            friction_power: work.max(0.0) / dt,
        }
    }

    /// The base's shape this step: its modes' stiffnesses and old
    /// amplitudes, and the camber parabola's curvature.
    fn base_shape(&self, input: &BrushInput, old: [f64; MODES], steady: bool) -> BaseShape {
        let stiffness = self.mode_stiffness();
        let curvature = if input.radius > 0.0 { self.camber_factor * input.camber.sin() / input.radius } else { 0.0 };
        let mut held = [0.0; MODES];
        for m in 0..MODES {
            if stiffness[m].is_finite() {
                held[m] = old[m];
            }
        }
        BaseShape { stiffness, old: held, curvature, half_length: input.half_length, steady }
    }

    /// Steady-state forces at practical slip (kappa, alpha), the same for any
    /// carcass translation (in a steady state its deflection does not
    /// change), at the reference speed and temperature, no camber
    /// ([`Self::reference_input`], [`Self::steady`]). Theoretical slip is
    /// kappa / (1 + kappa) and tan(alpha) / (1 + kappa).
    pub fn steady_state(&self, fz: f64, half_length: f64, kappa: f64, alpha: f64, grip: f64) -> BrushOutput {
        self.steady(&self.reference_input(fz, half_length, kappa, alpha, grip))
    }

    /// [`Self::steady_state`] at road speed `speed` [m/s] and surface
    /// temperature `temperature` [K] (they matter only to a friction law).
    #[allow(clippy::too_many_arguments)]
    pub fn steady_state_at(&self, fz: f64, half_length: f64, kappa: f64, alpha: f64, grip: f64, speed: f64, temperature: f64) -> BrushOutput {
        self.steady(&BrushInput::at_slip(fz, half_length, kappa, alpha, grip).at(speed, temperature))
    }

    /// Steady state of `input` (as [`BrushInput::at_slip`] builds it, with
    /// camber, speed and temperature if wanted); the carcass translation is
    /// ignored, the base's shape is held over each step (its steady state).
    /// Constant mu: one step long enough for every cell to enter during it,
    /// exact in pure slip, and in combined slip when the x and y friction and
    /// stiffness match. With a friction law (whose sliding history needs the
    /// material carried through the patch) that step is the start, then steps
    /// that move the material exactly one cell each (exact transport) until
    /// the leading cell's material has reached the trailing edge.
    pub fn steady(&self, input: &BrushInput) -> BrushOutput {
        let input = BrushInput { carcass: Carcass::RIGID, ..*input };
        let vr = input.rolling_speed.max(1e-12);
        let mut state = BrushState::default();
        // Every cell enters during the step: tau = (a - x) / V_r.
        let dt = 2.0 * input.half_length / vr * (1.0 + 1e-9);
        let mut out = self.advance(&mut state, &input, dt, true);
        if self.friction.is_some() {
            let dt = 2.0 * input.half_length / self.elements as f64 / vr;
            for _ in 0..=self.elements {
                out = self.advance(&mut state, &input, dt, true);
            }
        }
        out
    }
}

/// The base's shape modes (module docs): stretch and twist (linear along
/// the patch, driven by the moment of the forces), bending along x and y
/// (parabolic, driven by the force). Mode m moves the base along axis
/// m % 2 (x 0, y 1) with shape kind m / 2 (0 linear, 1 parabolic).
const MODES: usize = 4;
/// Unknowns of the carcass solve: translation x, y, then the modes.
const UNKNOWNS: usize = 2 + MODES;

/// The base's shape modes and camber over one step (module docs).
#[derive(Debug, Clone, Copy)]
struct BaseShape {
    /// The modes' stiffnesses; infinite when rigid.
    stiffness: [f64; MODES],
    /// Their amplitudes at the start of the step.
    old: [f64; MODES],
    /// eps_g sin(gamma) / R0 [1/m]: the camber parabola y_g = x^2 curvature / 2.
    curvature: f64,
    half_length: f64,
    steady: bool,
}

/// How the base moved under one cell during the step.
struct Moved {
    /// Deflection gained from the base's known motion [m] (x, y).
    carried: [f64; 2],
    /// d(deflection) / d(new mode amplitude), per shape kind (linear,
    /// parabolic): the same for both axes.
    mode: [f64; 2],
}

impl BaseShape {
    /// The base offset at `x` [m] per unit amplitude of a mode of shape
    /// `kind`: x (stretch, twist) or -x^2 / (2a) (bending: the amplitude is
    /// the slope at the patch edges).
    fn shape(&self, kind: usize, x: f64) -> f64 {
        if kind == 0 { x } else { -0.5 * x * x / self.half_length }
    }

    /// The bristle at `x` [m] whose material was at `from` [m] (the leading
    /// edge if it entered during the step), in the patch for a share `lag`
    /// of the step: its tip sticks while the base under it moves, so it
    /// gains base(from, then) - base(x, now). A mode's amplitude is taken
    /// to change linearly over the step, so at entry it was
    /// q_new - (q_new - q_old) lag; held fixed in a steady state.
    fn moved(&self, from: f64, x: f64, lag: f64) -> Moved {
        let lag = if self.steady { 0.0 } else { lag };
        let mut carried = [0.0, 0.5 * self.curvature * (from * from - x * x)];
        let mut mode = [0.0; 2];
        for (kind, coefficient) in mode.iter_mut().enumerate() {
            let (h_from, h_x) = (self.shape(kind, from), self.shape(kind, x));
            for (axis, c) in carried.iter_mut().enumerate() {
                *c += self.old[2 * kind + axis] * lag * h_from;
            }
            *coefficient = h_from * (1.0 - lag) - h_x;
        }
        Moved { carried, mode }
    }

    /// Base offset from the patch centre line at `x` [m] (x, y): the modes'
    /// shapes plus the camber parabola.
    fn offset(&self, x: f64, shape: &[f64; MODES]) -> [f64; 2] {
        let mut o = [0.0, 0.5 * self.curvature * x * x];
        for (m, q) in shape.iter().enumerate() {
            o[m % 2] += q * self.shape(m / 2, x);
        }
        o
    }
}

/// What drives each mode: sum x_i f_i (stretch, twist) and sum f_i
/// (bending) along its axis [N m, N].
fn mode_drives(cells: &[Cell], out: &Solved) -> [f64; MODES] {
    let mut d = [0.0, 0.0, out.force[0], out.force[1]];
    for (i, c) in cells.iter().enumerate() {
        d[0] += c.x * out.fx[i];
        d[1] += c.x * out.fy[i];
    }
    d
}

/// Adds the modes' rows and columns to -d(residual)/d(z), from each cell's
/// tangent d f_i / d s (`out.cell_tangent`, D_i): a mode of kind k moves
/// cell i by mode_i(k) per unit amplitude where a slip s moves it by
/// tau_i s, and a mode's balance weighs cell i's force by x_i (linear) or
/// one (bending). So it needs, over the cells, sum D (out.tangent),
/// sum x D, and sum D p_k, sum x D p_k with p_k = mode_i(k) / tau_i.
/// Entries of rigid modes are filled too: the solve skips them.
fn mode_jacobian(cells: &[Cell], out: &Solved, dt: f64, m: &mut [[f64; UNKNOWNS]; UNKNOWNS]) {
    let mut xd = [[0.0; 2]; 2];
    let mut dp = [[[0.0; 2]; 2]; 2];
    let mut xdp = [[[0.0; 2]; 2]; 2];
    for (i, c) in cells.iter().enumerate() {
        let d = &out.cell_tangent[i];
        let p = [c.mode[0] / c.tau, c.mode[1] / c.tau];
        for r in 0..2 {
            for col in 0..2 {
                let v = d[r][col];
                xd[r][col] += c.x * v;
                for k in 0..2 {
                    dp[k][r][col] += v * p[k];
                    xdp[k][r][col] += c.x * v * p[k];
                }
            }
        }
    }
    for l in 0..MODES {
        let (al, kl) = (l % 2, l / 2);
        for r in 0..2 {
            m[r][2 + l] -= dp[kl][r][al];
        }
        for j in 0..MODES {
            let (aj, kj) = (j % 2, j / 2);
            m[2 + j][2 + l] -= if kj == 0 { xdp[kl][aj][al] } else { dp[kl][aj][al] };
        }
    }
    for j in 0..MODES {
        let (aj, kj) = (j % 2, j / 2);
        for col in 0..2 {
            m[2 + j][col] += if kj == 0 { xd[aj][col] } else { out.tangent[aj][col] } / dt;
        }
    }
}

/// Solves m x = r for the active unknowns (Gaussian elimination with
/// partial pivoting); inactive ones stay zero.
fn solve_active(m: [[f64; UNKNOWNS]; UNKNOWNS], r: [f64; UNKNOWNS], active: [bool; UNKNOWNS]) -> [f64; UNKNOWNS] {
    let mut idx = [0; UNKNOWNS];
    let mut n = 0;
    for (j, on) in active.iter().enumerate() {
        if *on {
            idx[n] = j;
            n += 1;
        }
    }
    let mut a = [[0.0; UNKNOWNS + 1]; UNKNOWNS];
    for (row, &i) in a.iter_mut().zip(&idx[..n]) {
        for (col, &j) in idx[..n].iter().enumerate() {
            row[col] = m[i][j];
        }
        row[UNKNOWNS] = r[i];
    }
    for p in 0..n {
        let pivot = (p..n).max_by(|&x, &y| a[x][p].abs().total_cmp(&a[y][p].abs())).unwrap_or(p);
        a.swap(p, pivot);
        if a[p][p] == 0.0 {
            return [0.0; UNKNOWNS];
        }
        let pivot_row = a[p];
        for row in a.iter_mut().take(n).skip(p + 1) {
            let f = row[p] / pivot_row[p];
            for (v, pv) in row[p..n].iter_mut().zip(&pivot_row[p..n]) {
                *v -= f * pv;
            }
            row[UNKNOWNS] -= f * pivot_row[UNKNOWNS];
        }
    }
    let mut x = [0.0; UNKNOWNS];
    for p in (0..n).rev() {
        let mut v = a[p][UNKNOWNS];
        for col in p + 1..n {
            v -= a[p][col] * x[idx[col]];
        }
        x[idx[p]] = v / a[p][p];
    }
    x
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
    /// Friction scale (surface, and temperature and pressure for a
    /// constant-mu brush) [-].
    pub grip: f64,
    /// Tread surface temperature [K], for the friction law (unused without
    /// one).
    pub temperature: f64,
    pub carcass: Carcass,
    /// Inclination (camber) gamma [rad], ISO: positive with the top of the
    /// wheel leaning left (+y).
    pub camber: f64,
    /// Unloaded radius R0 [m], for the camber parabola (0: no camber effect).
    pub radius: f64,
}

impl BrushInput {
    /// Rolling at V_x = 1 m/s with practical slip (kappa, alpha), rigid
    /// carcass, no camber, surface temperature 0 K (set the speed and
    /// temperature a friction law needs with [`Self::at`], or use
    /// [`Brush::reference_input`]).
    pub fn at_slip(fz: f64, half_length: f64, kappa: f64, alpha: f64, grip: f64) -> Self {
        let vx = 1.0;
        let vr = (vx * (1.0 + kappa)).max(1e-9);
        Self {
            fz,
            half_length,
            rolling_speed: vr,
            slip_velocity_x: vr - vx,
            lateral_velocity: -vx * alpha.tan(),
            grip,
            temperature: 0.0,
            carcass: Carcass::RIGID,
            camber: 0.0,
            radius: 0.0,
        }
    }

    /// The same slip at road speed `speed` [m/s] (the velocities scaled by
    /// it: [`Self::at_slip`] is at 1 m/s) and surface temperature
    /// `temperature` [K].
    pub fn at(self, speed: f64, temperature: f64) -> Self {
        Self {
            rolling_speed: self.rolling_speed * speed,
            slip_velocity_x: self.slip_velocity_x * speed,
            lateral_velocity: self.lateral_velocity * speed,
            temperature,
            ..self
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BrushOutput {
    pub forces: TireForces,
    /// Fraction of the cells sliding [-].
    pub sliding: f64,
    /// Brush base deflection relative to the rim (x, y) [m].
    pub carcass_deflection: [f64; 2],
    /// The base's shape modes: stretch eps [-], twist psi [rad], and the
    /// band's bending x, y (slope at the patch edges) [rad].
    pub carcass_shape: [f64; 4],
    /// Carcass/brush solver iterations this step.
    pub iterations: usize,
    /// Friction power of the sliding cells [W]: each cell's force times its
    /// slide this step, over the step.
    pub friction_power: f64,
}

/// Bristle deflections and the carcass deflection, carried between steps.
#[derive(Debug, Clone, Copy)]
pub struct BrushState {
    u: [f64; MAX_ELEMENTS],
    v: [f64; MAX_ELEMENTS],
    carcass: [f64; 2],
    /// The carcass deflection's change over the last step [m].
    carcass_step: [f64; 2],
    /// The base's shape modes (stretch, twist, bending x, y).
    shape: [f64; MODES],
    /// Each cell's share of the load (cached: depends only on the cell count
    /// and pressure exponent in `weights_for`).
    weights: [f64; MAX_ELEMENTS],
    weights_for: (usize, u64),
    /// How far each cell's material has slid since it entered the patch
    /// (friction law only) [m].
    slid: [f64; MAX_ELEMENTS],
}

impl Default for BrushState {
    fn default() -> Self {
        Self {
            u: [0.0; MAX_ELEMENTS],
            v: [0.0; MAX_ELEMENTS],
            carcass: [0.0; 2],
            carcass_step: [0.0; 2],
            shape: [0.0; MODES],
            weights: [0.0; MAX_ELEMENTS],
            weights_for: (0, 0),
            slid: [0.0; MAX_ELEMENTS],
        }
    }
}

impl BrushState {
    /// Undeflected: the tire off the ground, or a fresh start.
    pub fn reset(&mut self) {
        self.u = [0.0; MAX_ELEMENTS];
        self.v = [0.0; MAX_ELEMENTS];
        self.carcass = [0.0; 2];
        self.carcass_step = [0.0; 2];
        self.shape = [0.0; MODES];
        self.slid = [0.0; MAX_ELEMENTS];
    }

    /// How far the material of the first `elements` cells has slid since it
    /// entered the patch, trailing edge first [m] (friction law only).
    pub fn slid(&self, elements: usize) -> &[f64] {
        &self.slid[..elements]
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

    /// The base's shape modes: stretch eps [-], twist psi [rad], bending x,
    /// y [rad].
    pub fn carcass_shape(&self) -> [f64; 4] {
        self.shape
    }
}

/// Equal deflections (the cached pressure weights don't count).
impl PartialEq for BrushState {
    fn eq(&self, other: &Self) -> bool {
        self.u == other.u && self.v == other.v && self.carcass == other.carcass && self.shape == other.shape && self.slid == other.slid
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
    /// Distance slid so far, carried in likewise [m].
    slid0: f64,
    /// Time in the patch during this step [s].
    tau: f64,
    /// Deflection per unit of a base mode's new amplitude [m], per shape
    /// kind (linear, parabolic) (`BaseShape::moved`).
    mode: [f64; 2],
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
    /// Each cell's share of `tangent` (for the base's shape modes).
    cell_tangent: [[[f64; 2]; 2]; MAX_ELEMENTS],
    sliding: usize,
}

impl Default for Solved {
    fn default() -> Self {
        Self {
            fx: [0.0; MAX_ELEMENTS],
            fy: [0.0; MAX_ELEMENTS],
            force: [0.0; 2],
            tangent: [[0.0; 2]; 2],
            cell_tangent: [[[0.0; 2]; 2]; MAX_ELEMENTS],
            sliding: 0,
        }
    }
}

/// Set each cell's friction limit from the friction law for this step: the
/// base slip velocity `s` at the start of the solve gives the sliding speed;
/// the cell's contact pressure (its share of Fz over its length times the
/// law's contact width) its flash temperature; its sliding distance is the
/// one carried in plus the slide it would make this step at its cold limit
/// (the history at the end of the step, independent of the step length).
/// The cells' trial deflections `u0 + s tau` must already include the base's
/// shape at the solve's starting point.
#[allow(clippy::too_many_arguments)]
fn set_friction(law: &FrictionLaw, cells: &mut [Cell], weights: &[f64; MAX_ELEMENTS], input: &BrushInput, a: f64, s: [f64; 2], k: [f64; 2], mu: [f64; 2]) {
    let n = cells.len();
    let dx = 2.0 * a / n as f64;
    let mean_pressure = input.fz / (2.0 * a * law.contact_width);
    let scale = input.grip.max(0.0) * 0.5 * (mu[0] + mu[1]);
    let step = law.at((s[0] * s[0] + s[1] * s[1]).sqrt(), input.temperature, mean_pressure, scale);
    let per_weight = input.fz / (dx * law.contact_width); // pressure per unit weight [Pa]
    let top = weights[..n].iter().fold(0.0, |m: f64, &w| m.max(w));
    let hot = step.hot_table(per_weight * top);
    let cold_cell = step.cold_cell();
    for (c, w) in cells.iter_mut().zip(weights) {
        let cold = c.limit * cold_cell;
        let (ux, vy) = (c.u0 + s[0] * c.tau, c.v0 + s[1] * c.tau);
        let (gx, gy) = (k[0] * ux / mu[0], k[1] * vy / mu[1]);
        let r2 = gx * gx + gy * gy;
        let slid = if r2 > cold * cold { c.slid0 + (1.0 - cold / r2.sqrt()) * (ux * ux + vy * vy).sqrt() } else { c.slid0 };
        c.limit *= if slid > 0.0 { step.blend(hot.at(per_weight * w), slid) } else { cold_cell };
    }
}

/// Bristle forces for base slip velocity `s` over the step, and their
/// tangent d(force) / d(s) for the carcass solve.
fn evaluate(cells: &[Cell], k: [f64; 2], mu: [f64; 2], s: [f64; 2], out: &mut Solved) {
    out.force = [0.0; 2];
    out.tangent = [[0.0; 2]; 2];
    out.sliding = 0;
    for (i, c) in cells.iter().enumerate() {
        let before = out.tangent;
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
        out.cell_tangent[i] = [0, 1].map(|r| [0, 1].map(|col| out.tangent[r][col] - before[r][col]));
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
            stretch_stiffness: None,
            twist_stiffness: None,
            bending_stiffness_x: None,
            bending_stiffness_y: None,
            camber_factor: 0.0,
            friction: None,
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
            temperature: 0.0,
            carcass,
            camber: 0.0,
            radius: 0.0,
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
        let mut input = BrushInput { fz: FZ, half_length: A, rolling_speed: 0.0, slip_velocity_x: 0.0, lateral_velocity: 0.0, grip: 1.0, temperature: 0.0, carcass, camber: 0.0, radius: 0.0 };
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

    /// The parabolic brush on a friction law (`friction::tests::law`).
    fn with_law() -> Brush {
        Brush { friction: Some(crate::friction::tests::law()), ..parabolic() }
    }

    /// Slid sideways from rest at `speed` [m/s] (standstill, rigid carcass)
    /// at surface temperature `tc` [degC]: (distance slid by the middle
    /// cell [m], Fy / Fz, friction power [W]) every step.
    fn slide(b: &Brush, speed: f64, tc: f64, dt: f64, steps: usize) -> Vec<(f64, f64, f64)> {
        let mut s = BrushState::default();
        let input = BrushInput {
            fz: FZ,
            half_length: A,
            rolling_speed: 0.0,
            slip_velocity_x: 0.0,
            lateral_velocity: -speed,
            grip: 1.0,
            temperature: tc + crate::thermal::ZERO_CELSIUS,
            carcass: Carcass::RIGID,
            camber: 0.0,
            radius: 0.0,
        };
        (0..steps)
            .map(|_| {
                let o = b.step(&mut s, &input, dt);
                (s.slid(b.elements)[b.elements / 2], o.forces.fy / FZ, o.friction_power)
            })
            .collect()
    }

    /// History (Persson's cold and hot friction): an element starts sliding
    /// on the cold curve and reaches the hot one within its first few s_0
    /// of sliding (63 % of the way at s_0). Above the window the flash
    /// temperature lowers the friction, below it raises it (there the
    /// lighter edges, sliding first, are already hot when the middle starts:
    /// the patch settles above the cold curve). Once the whole patch slides,
    /// every newton of friction does work at the sliding speed.
    #[test]
    fn friction_turns_from_cold_to_hot_as_the_element_slides() {
        let b = with_law();
        let law = b.friction.unwrap();
        let (speed, dt) = (3.0, 1e-6);
        for (tc, falls) in [(110.0, true), (35.0, false)] {
            let run = slide(&b, speed, tc, dt, 6000);
            // The whole patch slides from the first step the middle one does
            // (rigid base, equal deflection rates, the edges lightest).
            let start = run.iter().position(|r| r.0 > 0.0).expect("slides");
            let at = |s: f64| run.iter().find(|r| r.0 >= s).expect("slid far enough").1;
            let (first, end) = (run[start].1, at(10.0 * law.flash_distance));
            if falls {
                assert!(end < first - 0.005, "{tc} degC: {first} -> {end}");
                let part = (at(law.flash_distance) - first) / (end - first);
                assert!((0.5..0.8).contains(&part), "{tc} degC: {part} of the change after s_0");
            } else {
                let mean_pressure = FZ / (2.0 * A * law.contact_width);
                let cold = b.friction_y * law.at(speed, tc + crate::thermal::ZERO_CELSIUS, mean_pressure, b.friction_y).cold_cell();
                assert!(end > 1.2 * cold, "{tc} degC: {end} vs cold {cold}");
            }
            // Full sliding: friction power = |Fy| v.
            let last = run.last().unwrap();
            assert!((last.2 / (last.1 * FZ * speed) - 1.0).abs() < 1e-3, "power {} vs {}", last.2, last.1 * FZ * speed);
        }
    }

    /// With a friction law the brush's steady state at speed matches what
    /// stepping it at 1 kHz or 360 Hz settles to (the history carried
    /// through the patch, the slide within a step counted), and its friction
    /// power is below the slip power |Fy Vy| in partial sliding: on a rigid
    /// base, and with the base's shape modes, a carcass and camber.
    #[test]
    fn friction_law_steady_state_and_step_size() {
        let carcass = Carcass { stiffness_x: 3.5e5, stiffness_y: 1.2e5, damping_x: 0.0, damping_y: 0.0 };
        let shaped_law = Brush { friction: Some(crate::friction::tests::law()), ..shaped() };
        for (b, carcass, camber) in [(with_law(), Carcass::RIGID, 0.0), (shaped_law, carcass, 0.03)] {
            let t = b.reference_temperature();
            let (speed, radius) = (20.0, 0.27);
            for alpha_deg in [2.0, 6.0, 12.0] {
                let alpha = f64::to_radians(alpha_deg);
                let steady_input = BrushInput { camber, radius, ..b.reference_input(FZ, A, 0.0, alpha, 1.0) };
                let steady = b.steady(&steady_input).forces.fy;
                for dt in [1e-3, 1.0 / 360.0] {
                    let mut s = BrushState::default();
                    let input = BrushInput { temperature: t, camber, radius, ..rolling_at(speed, 0.0, alpha.tan(), carcass) };
                    let out = (0..600).map(|_| b.step(&mut s, &input, dt)).last().unwrap();
                    assert!((out.forces.fy / steady - 1.0).abs() < 0.02, "{alpha_deg} deg, dt {dt}: {} vs {steady}", out.forces.fy);
                    let work = out.forces.fy * speed * alpha.tan();
                    assert!(out.friction_power < work && out.friction_power > 0.0, "{alpha_deg} deg: {} W of {work} W", out.friction_power);
                    assert!(out.iterations < MAX_CARCASS_ITERATIONS, "{alpha_deg} deg, dt {dt}: {} iterations", out.iterations);
                }
            }
        }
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

    /// The parabolic brush with every base mode on, each taking 30 % off its
    /// slip stiffness at A (beta = 0.3).
    fn shaped() -> Brush {
        let b = parabolic();
        let n = b.elements as f64;
        let linear = b.stiffness_y * 2.0 / 3.0 * A.powi(3) * (1.0 - 1.0 / (n * n)) / 0.3;
        let bending = b.stiffness_y * A * A * (2.0 / 3.0 + 1.0 / (3.0 * n * n)) / 0.3;
        Brush {
            stretch_stiffness: Some(linear),
            twist_stiffness: Some(linear),
            bending_stiffness_x: Some(bending),
            bending_stiffness_y: Some(bending),
            camber_factor: 0.5,
            ..b
        }
    }

    /// Each base mode on its own and all together: the slip stiffness at
    /// small slip is C / ((1 + beta_l)(1 + beta_b)), exactly (the discrete
    /// sums are in beta), and only the moment-driven modes move with the
    /// pneumatic trail's moment.
    #[test]
    fn base_modes_soften_the_slip_stiffness_as_their_law_says() {
        let all = shaped();
        let rigid = parabolic();
        let only = |f: fn(&mut Brush)| {
            let mut b = rigid;
            f(&mut b);
            b
        };
        let cases = [
            rigid,
            only(|b| b.stretch_stiffness = shaped().stretch_stiffness),
            only(|b| b.twist_stiffness = shaped().twist_stiffness),
            only(|b| b.bending_stiffness_x = shaped().bending_stiffness_x),
            only(|b| b.bending_stiffness_y = shaped().bending_stiffness_y),
            all,
        ];
        let sigma = 1e-4;
        for b in cases {
            let c = b.effective_slip_stiffness(A);
            let x = b.steady_state(FZ, A, sigma / (1.0 - sigma), 0.0, 1.0);
            let y = b.steady_state(FZ, A, 0.0, sigma.atan(), 1.0);
            assert!((x.forces.fx / sigma / c[0] - 1.0).abs() < 1e-6, "C_x {} vs {}", x.forces.fx / sigma, c[0]);
            assert!((y.forces.fy / sigma / c[1] - 1.0).abs() < 1e-6, "C_y {} vs {}", y.forces.fy / sigma, c[1]);
            assert_eq!(y.sliding, 0.0);
        }
        let beta = all.shape_compliance(A);
        for ax in beta {
            assert!((ax[0] - 0.3).abs() < 1e-12 && (ax[1] - 0.3).abs() < 1e-12, "{beta:?}");
        }
        // Twice the load: the patch grows, a^2 as Fz, so C_rigid doubles but
        // beta_l grows as a^3 and beta_b as a^2: C saturates.
        let a2 = A * 2f64.sqrt();
        let c2 = all.effective_slip_stiffness(a2)[1];
        let expected = 2.0 * rigid.slip_stiffness_y(A) / ((1.0 + 0.3 * 2f64.powf(1.5)) * (1.0 + 0.6));
        assert!((c2 / expected - 1.0).abs() < 1e-12 && c2 < 2.0 * all.effective_slip_stiffness(A)[1]);
    }

    /// With the base modes on, stepping at 1 kHz settles on the one-step
    /// steady state, adhering and sliding, in pure and combined slip.
    #[test]
    fn base_modes_stepped_settle_on_the_steady_state() {
        let b = shaped();
        let carcass = Carcass { stiffness_x: 3.5e5, stiffness_y: 1.2e5, damping_x: 0.0, damping_y: 0.0 };
        let mu_fz = b.friction_y * FZ;
        for (sx, sy) in [(0.0, 0.004), (0.0, 0.02), (0.0, 0.08), (0.01, 0.0), (-0.05, 0.0), (0.02, 0.03), (-0.04, 0.01)] {
            let mut s = BrushState::default();
            let input = rolling(sx, sy, carcass);
            let mut out = BrushOutput::default();
            for _ in 0..1500 {
                out = b.step(&mut s, &input, 1e-3);
            }
            // The same theoretical slips in the one-step steady state.
            let one = b.steady(&BrushInput::at_slip(FZ, A, sx / (1.0 - sx), (sy / (1.0 - sx)).atan(), 1.0));
            for (f, g) in [(out.forces.fx, one.forces.fx), (out.forces.fy, one.forces.fy)] {
                assert!((f - g).abs() < 1e-3 * mu_fz, "slip ({sx}, {sy}): stepped {f} vs steady {g}");
            }
            // The stepped forces act on a carcass deflected by e: their lever
            // about the rim gains e_x Fy - e_y Fx.
            let [ex, ey] = out.carcass_deflection;
            let mz = out.forces.mz - (ex * out.forces.fy - ey * out.forces.fx);
            assert!((mz - one.forces.mz).abs() < 5e-3 * mu_fz * A, "slip ({sx}, {sy}): Mz {mz} vs {}", one.forces.mz);
            assert!(out.iterations < MAX_CARCASS_ITERATIONS, "slip ({sx}, {sy}): {} iterations", out.iterations);
        }
    }

    /// The step response's mean delay with the base modes and a carcass
    /// matches `relaxation_lengths` (continuous brush, so within 3 %). The
    /// bending makes the deflection field parabolic, which the linear
    /// interpolation of a step of 1.8 cells smears a little: it settles
    /// within 0.3 % (exact at 6 cells a step, as at 20 m/s and 1 kHz).
    #[test]
    fn base_modes_relaxation_length() {
        let carcass = Carcass { stiffness_x: 3.5e5, stiffness_y: 1.2e5, damping_x: 0.0, damping_y: 0.0 };
        let (vr, dt) = (60.0, 1e-4);
        let only_linear = Brush { bending_stiffness_x: None, bending_stiffness_y: None, ..shaped() };
        let only_bending = Brush { stretch_stiffness: None, twist_stiffness: None, ..shaped() };
        for b in [shaped(), only_linear, only_bending] {
            let sigma = b.relaxation_lengths(A, &carcass);
            for (ax, lateral) in [(0, false), (1, true)] {
                let resp = step_response(&b, carcass, lateral, vr, dt, 3.0);
                let steady = b.effective_slip_stiffness(A)[ax] * STEP_SLIP;
                let last = resp.last().unwrap().1;
                assert!((last / steady - 1.0).abs() < 3e-3, "lateral {lateral}: settled {last} vs {steady}");
                // Against where it settled (a 0.2 % offset over a 3 m tail
                // would add 5 mm).
                let d = mean_delay(&resp, last);
                assert!((d / sigma[ax] - 1.0).abs() < 0.03, "lateral {lateral}: {d} vs {}", sigma[ax]);
            }
        }
    }

    /// Camber leans the thrust with the wheel: positive camber (top to +y)
    /// gives positive Fy at zero slip, odd in the camber, of the size the
    /// camber stiffness says, with no moment and no twist (the parabola is
    /// symmetric) while every cell adheres. None without a camber factor.
    #[test]
    fn camber_thrust_sign_and_size() {
        let radius = 0.27;
        for b in [Brush { camber_factor: 0.5, ..parabolic() }, shaped()] {
            let at = |gamma: f64| {
                let input = BrushInput { camber: gamma, radius, ..BrushInput::at_slip(FZ, A, 0.0, 0.0, 1.0) };
                b.steady(&input)
            };
            for deg in [0.5f64, 1.0, 2.0, 3.0] {
                let gamma = deg.to_radians();
                let (pos, neg) = (at(gamma), at(-gamma));
                let expected = b.camber_stiffness(A, radius) * gamma.sin();
                assert!(pos.forces.fy > 0.0 && (pos.forces.fy / expected - 1.0).abs() < 1e-6, "{deg} deg: {} vs {expected}", pos.forces.fy);
                assert!((pos.forces.fy + neg.forces.fy).abs() < 1e-9 * expected);
                assert!(pos.forces.mz.abs() < 1e-6 * expected * A && pos.forces.fx.abs() < 1e-9, "{:?}", pos.forces);
                assert!(pos.carcass_shape[1].abs() < 1e-12, "twist {:?}", pos.carcass_shape);
                assert_eq!(pos.sliding, 0.0);
            }
            // Camber adds to side slip in the same sense.
            let slip = 2f64.to_radians();
            let with = BrushInput { camber: 0.05, radius, ..BrushInput::at_slip(FZ, A, 0.0, slip, 1.0) };
            assert!(b.steady(&with).forces.fy > b.steady_state(FZ, A, 0.0, slip, 1.0).forces.fy);
        }
        let none = BrushInput { camber: 0.05, radius, ..BrushInput::at_slip(FZ, A, 0.0, 0.0, 1.0) };
        assert_eq!(parabolic().steady(&none).forces.fy, 0.0);
        // Rolling on the carcass at 1 kHz: the same thrust.
        let b = shaped();
        let carcass = Carcass { stiffness_x: 3.5e5, stiffness_y: 1.2e5, damping_x: 0.0, damping_y: 0.0 };
        let input = BrushInput { camber: 0.05, radius, ..rolling(0.0, 0.0, carcass) };
        let mut s = BrushState::default();
        let fy = (0..1000).map(|_| b.step(&mut s, &input, 1e-3).forces.fy).last().unwrap();
        let expected = b.camber_stiffness(A, radius) * 0.05f64.sin();
        assert!((fy / expected - 1.0).abs() < 1e-3, "rolling: {fy} vs {expected}");
    }

    /// With the base modes on the bristles still hold a load at standstill
    /// without creeping, and slide at mu Fz above it; rolling backwards works
    /// the same way round.
    #[test]
    fn base_modes_at_standstill_and_reversing() {
        let b = shaped();
        let carcass = Carcass { stiffness_x: 3.5e5, stiffness_y: 1.2e5, damping_x: 3000.0, damping_y: 6000.0 };
        let mut s = BrushState::default();
        let mut input = BrushInput { fz: FZ, half_length: A, rolling_speed: 0.0, slip_velocity_x: 0.0, lateral_velocity: -0.01, grip: 1.0, temperature: 0.0, carcass, camber: 0.0, radius: 0.0 };
        for _ in 0..100 {
            b.step(&mut s, &input, 1e-3);
        }
        input.lateral_velocity = 0.0;
        let at_2s = (0..2000).map(|_| b.step(&mut s, &input, 1e-3).forces.fy).last().unwrap();
        let at_5s = (0..3000).map(|_| b.step(&mut s, &input, 1e-3).forces.fy).last().unwrap();
        // Held to the carcass solver's tolerance (it accepts the last step's
        // carcass motion while the force balance is within 1e-5 Fz).
        assert!(at_2s > 0.0 && at_2s < b.friction_y * FZ && (at_5s - at_2s).abs() < 2e-5 * FZ, "held {at_2s} then {at_5s}");
        input.lateral_velocity = -0.01;
        let out = (0..3000).map(|_| b.step(&mut s, &input, 1e-3)).last().unwrap();
        assert!((out.forces.fy / (b.friction_y * FZ) - 1.0).abs() < 1e-6, "sliding {}", out.forces.fy);
        // Backwards at 10 m/s with the same slip velocities: same force (the
        // slip is a velocity difference), the moment's sign turned over.
        let fwd = rolling_at(10.0, 0.0, 0.01, carcass);
        let back = BrushInput { rolling_speed: -10.0, ..fwd };
        let (mut sf, mut sb) = (BrushState::default(), BrushState::default());
        let f = (0..2000).map(|_| b.step(&mut sf, &fwd, 1e-3)).last().unwrap();
        let r = (0..2000).map(|_| b.step(&mut sb, &back, 1e-3)).last().unwrap();
        assert!((f.forces.fy - r.forces.fy).abs() < 1e-6 * f.forces.fy && (f.forces.mz + r.forces.mz).abs() < 1e-6 * f.forces.mz.abs(), "{f:?} vs {r:?}");
    }

    #[test]
    fn validation() {
        assert!(parabolic().validate().is_ok());
        assert!(shaped().validate().is_ok());
        for bad in [
            Brush { elements: 1, ..parabolic() },
            Brush { elements: 65, ..parabolic() },
            Brush { pressure_exponent: 0.5, ..parabolic() },
            Brush { friction_y: 0.0, ..parabolic() },
            Brush { stiffness_x: -1.0, ..parabolic() },
            Brush { twist_stiffness: Some(0.0), ..parabolic() },
            Brush { stretch_stiffness: Some(-1.0), ..parabolic() },
            Brush { bending_stiffness_y: Some(0.0), ..parabolic() },
            Brush { camber_factor: -0.1, ..parabolic() },
        ] {
            assert!(bad.validate().is_err(), "{bad:?}");
        }
    }
}

