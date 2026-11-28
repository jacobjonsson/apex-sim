#![deny(clippy::disallowed_types)]

use apex_core::fmath::PortableMath;
use crate::friction::FrictionLaw;
use crate::mf::TireForces;
use serde::Deserialize;

pub const MAX_ELEMENTS: usize = 64;

const MAX_CARCASS_ITERATIONS: usize = 8;

const CARCASS_TOLERANCE: f64 = 1e-5;

const MAX_RETURN_ITERATIONS: usize = 4;

const RETURN_TOLERANCE: f64 = 1e-6;

const MIN_SLIDE: f64 = 1e-12;

fn default_elements() -> usize {
    30
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Brush {
    #[serde(default = "default_elements")]
    pub elements: usize,
    pub patch_length_factor: f64,
    pub pressure_exponent: f64,
    pub stiffness_x: f64,
    pub stiffness_y: f64,
    pub friction_x: f64,
    pub friction_y: f64,
    #[serde(default)]
    pub stretch_stiffness: Option<f64>,
    #[serde(default)]
    pub twist_stiffness: Option<f64>,
    #[serde(default)]
    pub bending_stiffness_x: Option<f64>,
    #[serde(default)]
    pub bending_stiffness_y: Option<f64>,
    #[serde(default)]
    pub camber_factor: f64,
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

    pub fn reference_speed(&self) -> f64 {
        self.friction.map_or(1.0, |f| f.reference_speed)
    }

    pub fn reference_temperature(&self) -> f64 {
        self.friction.map_or(0.0, |f| f.reference_temperature())
    }

    pub fn reference_input(&self, fz: f64, half_length: f64, kappa: f64, alpha: f64, grip: f64) -> BrushInput {
        BrushInput::at_slip(fz, half_length, kappa, alpha, grip).at(self.reference_speed(), self.reference_temperature())
    }

    pub fn slip_stiffness_x(&self, half_length: f64) -> f64 {
        2.0 * self.stiffness_x * half_length * half_length
    }

    pub fn slip_stiffness_y(&self, half_length: f64) -> f64 {
        2.0 * self.stiffness_y * half_length * half_length
    }

    fn mode_stiffness(&self) -> [f64; MODES] {
        [self.stretch_stiffness, self.twist_stiffness, self.bending_stiffness_x, self.bending_stiffness_y].map(|k| k.unwrap_or(f64::INFINITY))
    }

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

    pub fn effective_slip_stiffness(&self, half_length: f64) -> [f64; 2] {
        let beta = self.shape_compliance(half_length);
        let rigid = [self.slip_stiffness_x(half_length), self.slip_stiffness_y(half_length)];
        [0, 1].map(|ax| rigid[ax] / ((1.0 + beta[ax][0]) * (1.0 + beta[ax][1])))
    }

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

    pub fn camber_stiffness(&self, half_length: f64, radius: f64) -> f64 {
        let n = self.elements as f64;
        let beta = self.shape_compliance(half_length)[1][1];
        self.camber_factor * self.stiffness_y * half_length.powi(3) * (2.0 / 3.0 + 1.0 / (3.0 * n * n)) / radius / (1.0 + beta)
    }

    pub fn step(&self, state: &mut BrushState, input: &BrushInput, dt: f64) -> BrushOutput {
        self.advance(state, input, dt, false)
    }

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
        let travel = vr * dt / a;
        let base = self.base_shape(input, state.shape, steady);

        let law = self.friction.as_ref();
        let mut cells = [Cell::default(); MAX_ELEMENTS];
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
        let mut active = [false; UNKNOWNS];
        active[0] = spring[0].is_finite();
        active[1] = spring[1].is_finite();
        for m in 0..MODES {
            active[2 + m] = base.stiffness[m].is_finite();
        }
        let shaped = active[2..].contains(&true);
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
        let mut mz = 0.0;
        for (i, cell) in cells.iter().enumerate().take(n) {
            let (fx, fy) = (out.fx[i], out.fy[i]);
            let (u, v) = (fx / k[0], fy / k[1]);
            if law.is_some() {
                let (slide_x, slide_y) = (cell.u0 + s[0] * cell.tau - u, cell.v0 + s[1] * cell.tau - v);
                let slide = (slide_x * slide_x + slide_y * slide_y).sqrt();
                state.slid[i] = cell.slid0 + if slide > MIN_SLIDE { slide } else { 0.0 };
            }
            state.u[i] = u;
            state.v[i] = v;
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
        }
    }

    fn base_shape(&self, input: &BrushInput, old: [f64; MODES], steady: bool) -> BaseShape {
        let stiffness = self.mode_stiffness();
        let curvature = if input.radius > 0.0 { self.camber_factor * input.camber.psin() / input.radius } else { 0.0 };
        let mut held = [0.0; MODES];
        for m in 0..MODES {
            if stiffness[m].is_finite() {
                held[m] = old[m];
            }
        }
        BaseShape { stiffness, old: held, curvature, half_length: input.half_length, steady }
    }

    pub fn steady_state(&self, fz: f64, half_length: f64, kappa: f64, alpha: f64, grip: f64) -> BrushOutput {
        self.steady(&self.reference_input(fz, half_length, kappa, alpha, grip))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn steady_state_at(&self, fz: f64, half_length: f64, kappa: f64, alpha: f64, grip: f64, speed: f64, temperature: f64) -> BrushOutput {
        self.steady(&BrushInput::at_slip(fz, half_length, kappa, alpha, grip).at(speed, temperature))
    }

    pub fn steady(&self, input: &BrushInput) -> BrushOutput {
        let input = BrushInput { carcass: Carcass::RIGID, ..*input };
        let vr = input.rolling_speed.max(1e-12);
        let mut state = BrushState::default();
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

const MODES: usize = 4;
const UNKNOWNS: usize = 2 + MODES;

#[derive(Debug, Clone, Copy)]
struct BaseShape {
    stiffness: [f64; MODES],
    old: [f64; MODES],
    curvature: f64,
    half_length: f64,
    steady: bool,
}

struct Moved {
    carried: [f64; 2],
    mode: [f64; 2],
}

impl BaseShape {
    fn shape(&self, kind: usize, x: f64) -> f64 {
        if kind == 0 { x } else { -0.5 * x * x / self.half_length }
    }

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

    fn offset(&self, x: f64, shape: &[f64; MODES]) -> [f64; 2] {
        let mut o = [0.0, 0.5 * self.curvature * x * x];
        for (m, q) in shape.iter().enumerate() {
            o[m % 2] += q * self.shape(m / 2, x);
        }
        o
    }
}

fn mode_drives(cells: &[Cell], out: &Solved) -> [f64; MODES] {
    let mut d = [0.0, 0.0, out.force[0], out.force[1]];
    for (i, c) in cells.iter().enumerate() {
        d[0] += c.x * out.fx[i];
        d[1] += c.x * out.fy[i];
    }
    d
}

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

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Carcass {
    pub stiffness_x: f64,
    pub stiffness_y: f64,
    pub damping_x: f64,
    pub damping_y: f64,
}

impl Carcass {
    pub const RIGID: Self = Self { stiffness_x: f64::INFINITY, stiffness_y: f64::INFINITY, damping_x: 0.0, damping_y: 0.0 };
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrushInput {
    pub fz: f64,
    pub half_length: f64,
    pub rolling_speed: f64,
    pub slip_velocity_x: f64,
    pub lateral_velocity: f64,
    pub grip: f64,
    pub temperature: f64,
    pub carcass: Carcass,
    pub camber: f64,
    pub radius: f64,
}

impl BrushInput {
    pub fn at_slip(fz: f64, half_length: f64, kappa: f64, alpha: f64, grip: f64) -> Self {
        let vx = 1.0;
        let vr = (vx * (1.0 + kappa)).max(1e-9);
        Self {
            fz,
            half_length,
            rolling_speed: vr,
            slip_velocity_x: vr - vx,
            lateral_velocity: -vx * alpha.ptan(),
            grip,
            temperature: 0.0,
            carcass: Carcass::RIGID,
            camber: 0.0,
            radius: 0.0,
        }
    }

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
    pub sliding: f64,
    pub carcass_deflection: [f64; 2],
    pub carcass_shape: [f64; 4],
    pub iterations: usize,
}

#[derive(Debug, Clone, Copy)]
pub struct BrushState {
    u: [f64; MAX_ELEMENTS],
    v: [f64; MAX_ELEMENTS],
    carcass: [f64; 2],
    carcass_step: [f64; 2],
    shape: [f64; MODES],
    weights: [f64; MAX_ELEMENTS],
    weights_for: (usize, u64),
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
    pub fn reset(&mut self) {
        self.u = [0.0; MAX_ELEMENTS];
        self.v = [0.0; MAX_ELEMENTS];
        self.carcass = [0.0; 2];
        self.carcass_step = [0.0; 2];
        self.shape = [0.0; MODES];
        self.slid = [0.0; MAX_ELEMENTS];
    }

    pub fn slid(&self, elements: usize) -> &[f64] {
        &self.slid[..elements]
    }

    fn pressure_weights(&mut self, n: usize, exponent: f64) -> [f64; MAX_ELEMENTS] {
        let key = (n, exponent.to_bits());
        if self.weights_for != key {
            let shape = |i: usize| 1.0 - cell_centre(i, n).abs().ppowf(exponent);
            let sum: f64 = (0..n).map(shape).sum();
            self.weights = [0.0; MAX_ELEMENTS];
            for (i, w) in self.weights.iter_mut().enumerate().take(n) {
                *w = shape(i) / sum;
            }
            self.weights_for = key;
        }
        self.weights
    }

    pub fn deflections(&self, elements: usize) -> (&[f64], &[f64]) {
        (&self.u[..elements], &self.v[..elements])
    }

    pub fn carcass_deflection(&self) -> [f64; 2] {
        self.carcass
    }

    pub fn carcass_shape(&self) -> [f64; 4] {
        self.shape
    }
}

impl PartialEq for BrushState {
    fn eq(&self, other: &Self) -> bool {
        self.u == other.u && self.v == other.v && self.carcass == other.carcass && self.shape == other.shape && self.slid == other.slid
    }
}

fn cell_centre(i: usize, n: usize) -> f64 {
    -1.0 + (2 * i + 1) as f64 / n as f64
}

#[derive(Debug, Clone, Copy, Default)]
struct Cell {
    x: f64,
    limit: f64,
    u0: f64,
    v0: f64,
    slid0: f64,
    tau: f64,
    mode: [f64; 2],
}

#[derive(Debug, Clone, Copy)]
struct Solved {
    fx: [f64; MAX_ELEMENTS],
    fy: [f64; MAX_ELEMENTS],
    force: [f64; 2],
    tangent: [[f64; 2]; 2],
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

#[allow(clippy::too_many_arguments)]
fn set_friction(law: &FrictionLaw, cells: &mut [Cell], weights: &[f64; MAX_ELEMENTS], input: &BrushInput, a: f64, s: [f64; 2], k: [f64; 2], mu: [f64; 2]) {
    let n = cells.len();
    let dx = 2.0 * a / n as f64;
    let mean_pressure = input.fz / (2.0 * a * law.contact_width);
    let scale = input.grip.max(0.0) * 0.5 * (mu[0] + mu[1]);
    let step = law.at((s[0] * s[0] + s[1] * s[1]).sqrt(), input.temperature, mean_pressure, scale);
    let per_weight = input.fz / (dx * law.contact_width);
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

fn friction_return(gx: f64, gy: f64, r: f64, k: [f64; 2], mu: [f64; 2], limit: f64) -> (f64, f64) {
    if limit <= 0.0 {
        return (0.0, 0.0);
    }
    let (sx, sy) = (gx / mu[0], gy / mu[1]);
    let b = [k[0] / (mu[0] * mu[0]), k[1] / (mu[1] * mu[1])];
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
    let scale = limit / ((fx / mu[0]).powi(2) + (fy / mu[1]).powi(2)).sqrt();
    (fx * scale, fy * scale)
}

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
            let mut s = BrushState::default();
            let mut out = BrushOutput::default();
            for _ in 0..200 {
                out = b.step(&mut s, &rolling(0.0, sigma, Carcass::RIGID), 1e-3);
            }
            let one = b.steady_state(FZ, A, 0.0, sigma.patan(), 1.0);
            for o in [out, one] {
                assert!((o.forces.fy - fy).abs() < 1e-3 * mu_fz, "theta {theta}: Fy {} vs {fy}", o.forces.fy);
                assert!((o.forces.mz - mz).abs() < 5e-3 * mu_fz * A, "theta {theta}: Mz {} vs {mz}", o.forces.mz);
                assert!(o.forces.fx.abs() < 1e-9);
                assert!((o.sliding - t).abs() <= 1.0 / 30.0 + 1e-9, "theta {theta}: sliding {}", o.sliding);
            }
        }
        let sigma = 0.3 * 3.0 * b.friction_x * FZ / b.slip_stiffness_x(A);
        let out = b.steady_state(FZ, A, sigma / (1.0 - sigma), 0.0, 1.0);
        let fx = b.friction_x * FZ * (0.9 - 0.27 + 0.027);
        assert!((out.forces.fx - fx).abs() < 1e-3 * b.friction_x * FZ, "Fx {} vs {fx}", out.forces.fx);
    }

    #[test]
    fn slip_stiffnesses() {
        let mut b = parabolic();
        b.stiffness_x = 1.2e7;
        let sigma = 1e-4;
        let x = b.steady_state(FZ, A, sigma / (1.0 - sigma), 0.0, 1.0).forces;
        let y = b.steady_state(FZ, A, 0.0, sigma.patan(), 1.0).forces;
        let (cx, cy) = (2.0 * 1.2e7 * A * A, 2.0 * 8.0e6 * A * A);
        assert!((x.fx / sigma / cx - 1.0).abs() < 1e-9, "C_x {}", x.fx / sigma);
        assert!((y.fy / sigma / cy - 1.0).abs() < 1e-9, "C_y {}", y.fy / sigma);
        assert!((-y.mz / sigma / (cy * A / 3.0) - 1.0).abs() < 2.0 / 900.0, "C_z {}", -y.mz / sigma);
    }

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
        let on_ellipse = (both.fx / 1.5).phypot(both.fy / 1.4) / FZ;
        assert!((on_ellipse - 1.0).abs() < 1e-9 && both.fx < 0.0 && both.fy > 0.0, "{both:?}");
    }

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
        assert!((fx.phypot(fy) - f).abs() < 1e-3 * b.friction_y * FZ, "|F| {} vs {f}", fx.phypot(fy));
        assert!((fy / fx - sy / sx).abs() < 1e-3, "direction {}", fy / fx);
    }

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

    fn mean_delay(resp: &[(f64, f64)], steady: f64) -> f64 {
        let mut delay = 0.0;
        let mut prev = (0.0, 0.0);
        for &(s, f) in resp {
            delay += (1.0 - 0.5 * (f + prev.1) / steady) * (s - prev.0);
            prev = (s, f);
        }
        delay
    }

    #[test]
    fn carcass_adds_its_relaxation_length() {
        let b = parabolic();
        let carcass = Carcass { stiffness_x: 3.5e5, stiffness_y: 1.2e5, damping_x: 0.0, damping_y: 0.0 };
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

    #[test]
    fn standstill_holds_by_static_friction() {
        let b = parabolic();
        let carcass = Carcass { stiffness_x: 3.5e5, stiffness_y: 1.2e5, damping_x: 3000.0, damping_y: 6000.0 };
        let mut s = BrushState::default();
        let mut input = BrushInput { fz: FZ, half_length: A, rolling_speed: 0.0, slip_velocity_x: 0.0, lateral_velocity: 0.0, grip: 1.0, temperature: 0.0, carcass, camber: 0.0, radius: 0.0 };
        input.lateral_velocity = -0.01;
        for _ in 0..100 {
            b.step(&mut s, &input, 1e-3);
        }
        input.lateral_velocity = 0.0;
        let held = (0..2000).map(|_| b.step(&mut s, &input, 1e-3).forces.fy).last().unwrap();
        let k_brush = b.stiffness_y * 2.0 * A;
        let expected = 1e-3 / (1.0 / k_brush + 1.0 / 1.2e5);
        assert!((held / expected - 1.0).abs() < 1e-4, "held {held} vs {expected}");
        assert_eq!(b.step(&mut s, &input, 1e-3).sliding, 0.0);
        assert!(held < b.friction_y * FZ, "below the limit");
        input.lateral_velocity = -0.01;
        let out = (0..3000).map(|_| b.step(&mut s, &input, 1e-3)).last().unwrap();
        assert!((out.forces.fy / (b.friction_y * FZ) - 1.0).abs() < 1e-6, "sliding {}", out.forces.fy);
        assert_eq!(out.sliding, 1.0);
    }

    fn with_law() -> Brush {
        Brush { friction: Some(crate::friction::tests::law()), ..parabolic() }
    }

    fn slide(b: &Brush, speed: f64, tc: f64, dt: f64, steps: usize) -> Vec<(f64, f64)> {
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
                (s.slid(b.elements)[b.elements / 2], o.forces.fy / FZ)
            })
            .collect()
    }

    #[test]
    fn friction_turns_from_cold_to_hot_as_the_element_slides() {
        let b = with_law();
        let law = b.friction.unwrap();
        let (speed, dt) = (3.0, 1e-6);
        for (tc, falls) in [(110.0, true), (35.0, false)] {
            let run = slide(&b, speed, tc, dt, 6000);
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
        }
    }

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
                    let input = BrushInput { temperature: t, camber, radius, ..rolling_at(speed, 0.0, alpha.ptan(), carcass) };
                    let out = (0..600).map(|_| b.step(&mut s, &input, dt)).last().unwrap();
                    assert!((out.forces.fy / steady - 1.0).abs() < 0.02, "{alpha_deg} deg, dt {dt}: {} vs {steady}", out.forces.fy);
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
        let (fx, fy) = friction_return(gx, gy, (gx / mu[0]).phypot(gy / mu[1]), k, mu, limit);
        assert!(((fx / mu[0]).phypot(fy / mu[1]) / limit - 1.0).abs() < 1e-12);
        let (dx, dy) = ((gx - fx) / k[0], (gy - fy) / k[1]);
        let (nx, ny) = (fx / (mu[0] * mu[0]), fy / (mu[1] * mu[1]));
        assert!((dx * ny - dy * nx).abs() < 1e-9 * dx.phypot(dy) * nx.phypot(ny), "slide not along the normal");
    }

    #[test]
    fn sample_is_linear_and_zero_at_the_edges() {
        let field: Vec<f64> = (0..10).map(|i| 1.0 + i as f64).collect();
        let at = |xi| sample(&field, &field, xi).0;
        assert!((at(-0.9) - 1.0).abs() < 1e-12);
        assert!((at(-0.8) - 1.5).abs() < 1e-12);
        assert_eq!(at(1.0), 0.0);
        assert!((at(0.95) - 5.0).abs() < 1e-12);
        assert_eq!(at(-1.0), 0.0);
    }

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
            let y = b.steady_state(FZ, A, 0.0, sigma.patan(), 1.0);
            assert!((x.forces.fx / sigma / c[0] - 1.0).abs() < 1e-6, "C_x {} vs {}", x.forces.fx / sigma, c[0]);
            assert!((y.forces.fy / sigma / c[1] - 1.0).abs() < 1e-6, "C_y {} vs {}", y.forces.fy / sigma, c[1]);
            assert_eq!(y.sliding, 0.0);
        }
        let beta = all.shape_compliance(A);
        for ax in beta {
            assert!((ax[0] - 0.3).abs() < 1e-12 && (ax[1] - 0.3).abs() < 1e-12, "{beta:?}");
        }
        let a2 = A * 2f64.sqrt();
        let c2 = all.effective_slip_stiffness(a2)[1];
        let expected = 2.0 * rigid.slip_stiffness_y(A) / ((1.0 + 0.3 * 2f64.ppowf(1.5)) * (1.0 + 0.6));
        assert!((c2 / expected - 1.0).abs() < 1e-12 && c2 < 2.0 * all.effective_slip_stiffness(A)[1]);
    }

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
            let one = b.steady(&BrushInput::at_slip(FZ, A, sx / (1.0 - sx), (sy / (1.0 - sx)).patan(), 1.0));
            for (f, g) in [(out.forces.fx, one.forces.fx), (out.forces.fy, one.forces.fy)] {
                assert!((f - g).abs() < 1e-3 * mu_fz, "slip ({sx}, {sy}): stepped {f} vs steady {g}");
            }
            let [ex, ey] = out.carcass_deflection;
            let mz = out.forces.mz - (ex * out.forces.fy - ey * out.forces.fx);
            assert!((mz - one.forces.mz).abs() < 5e-3 * mu_fz * A, "slip ({sx}, {sy}): Mz {mz} vs {}", one.forces.mz);
            assert!(out.iterations < MAX_CARCASS_ITERATIONS, "slip ({sx}, {sy}): {} iterations", out.iterations);
        }
    }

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
                let d = mean_delay(&resp, last);
                assert!((d / sigma[ax] - 1.0).abs() < 0.03, "lateral {lateral}: {d} vs {}", sigma[ax]);
            }
        }
    }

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
                let expected = b.camber_stiffness(A, radius) * gamma.psin();
                assert!(pos.forces.fy > 0.0 && (pos.forces.fy / expected - 1.0).abs() < 1e-6, "{deg} deg: {} vs {expected}", pos.forces.fy);
                assert!((pos.forces.fy + neg.forces.fy).abs() < 1e-9 * expected);
                assert!(pos.forces.mz.abs() < 1e-6 * expected * A && pos.forces.fx.abs() < 1e-9, "{:?}", pos.forces);
                assert!(pos.carcass_shape[1].abs() < 1e-12, "twist {:?}", pos.carcass_shape);
                assert_eq!(pos.sliding, 0.0);
            }
            let slip = 2f64.to_radians();
            let with = BrushInput { camber: 0.05, radius, ..BrushInput::at_slip(FZ, A, 0.0, slip, 1.0) };
            assert!(b.steady(&with).forces.fy > b.steady_state(FZ, A, 0.0, slip, 1.0).forces.fy);
        }
        let none = BrushInput { camber: 0.05, radius, ..BrushInput::at_slip(FZ, A, 0.0, 0.0, 1.0) };
        assert_eq!(parabolic().steady(&none).forces.fy, 0.0);
        let b = shaped();
        let carcass = Carcass { stiffness_x: 3.5e5, stiffness_y: 1.2e5, damping_x: 0.0, damping_y: 0.0 };
        let input = BrushInput { camber: 0.05, radius, ..rolling(0.0, 0.0, carcass) };
        let mut s = BrushState::default();
        let fy = (0..1000).map(|_| b.step(&mut s, &input, 1e-3).forces.fy).last().unwrap();
        let expected = b.camber_stiffness(A, radius) * 0.05f64.psin();
        assert!((fy / expected - 1.0).abs() < 1e-3, "rolling: {fy} vs {expected}");
    }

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
        assert!(at_2s > 0.0 && at_2s < b.friction_y * FZ && (at_5s - at_2s).abs() < 2e-5 * FZ, "held {at_2s} then {at_5s}");
        input.lateral_velocity = -0.01;
        let out = (0..3000).map(|_| b.step(&mut s, &input, 1e-3)).last().unwrap();
        assert!((out.forces.fy / (b.friction_y * FZ) - 1.0).abs() < 1e-6, "sliding {}", out.forces.fy);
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
