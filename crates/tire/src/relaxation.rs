//! Slip relaxation: the carcass needs to roll some distance before the
//! force-generating slip catches up with the kinematic slip. This first-order
//! lag is what makes a tire respond over *distance*, not time, and it matters
//! a lot for force feedback and transient handling.
//!
//! Known limitation: the lag freezes at standstill (speed -> 0). Low-speed
//! handling (parking, pit-box launches) needs a damped carcass-deflection
//! model instead; that is planned with the physical tire model.

#[derive(Debug, Clone, Copy)]
pub struct SlipLag {
    /// Relaxation length sigma [m].
    pub length: f64,
    state: f64,
}

impl SlipLag {
    pub fn new(length: f64) -> Self {
        assert!(length > 0.0, "relaxation length must be positive");
        Self { length, state: 0.0 }
    }

    pub fn value(&self) -> f64 {
        self.state
    }

    pub fn reset(&mut self, value: f64) {
        self.state = value;
    }

    /// Advance by `dt` at rolling speed `speed` toward kinematic slip `target`.
    /// Uses the exact solution of the linear ODE, so it is unconditionally
    /// stable for any step size.
    pub fn step(&mut self, target: f64, speed: f64, dt: f64) -> f64 {
        let k = 1.0 - (-(speed.abs() * dt / self.length)).exp();
        self.state += (target - self.state) * k;
        self.state
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reaches_63_percent_after_one_relaxation_length() {
        let mut lag = SlipLag::new(0.4);
        let (speed, dt): (f64, f64) = (20.0, 1e-3);
        let steps = (0.4 / speed / dt).round() as usize; // time to roll sigma
        for _ in 0..steps {
            lag.step(1.0, speed, dt);
        }
        assert!((lag.value() - (1.0 - (-1.0f64).exp())).abs() < 1e-9);
    }

    #[test]
    fn holds_at_standstill() {
        let mut lag = SlipLag::new(0.4);
        lag.reset(0.2);
        assert_eq!(lag.step(1.0, 0.0, 0.01), 0.2);
    }
}
