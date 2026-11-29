use apex_core::fmath::PortableMath;
use apex_core::surface::Surface;
use apex_vehicle::{Car, CarOutput, Ground};

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Wear {
    pub rubber: f64,
    pub grime: f64,
    pub chips: f64,
    pub spray: f64,
    pub dust: f64,
}

const GRAVITY: f64 = 9.81;
const OFF_TRACK_RESISTANCE: f64 = 0.01;
const RUBBER_FULL: f64 = 25_000.0;
const GRIME_FULL: f64 = 60_000.0;
const CHIPS_FULL: f64 = 80_000.0;
const SPRAY_FULL: f64 = 8_000.0;
const DUST_FULL: f64 = 3.0e7;
const GRIME_WET: f64 = 3.0;
const GRIME_OFF: f64 = 10.0;
const CHIPS_OFF: f64 = 30.0;
const CHIP_SPEED: f64 = 50.0;

pub struct Exposure {
    pub distance: f64,
    pub lateral_g: f64,
    pub speed: f64,
    pub wet: f64,
    pub off_track: f64,
    pub brake_energy: f64,
}

impl Exposure {
    pub fn of(car: &Car, out: &CarOutput, dt: f64) -> Exposure {
        let speed = car.state.velocity.length();
        let ground = car.ground();
        let off = out.corners.iter().filter(|c| ground.contact(c.contact).properties.rolling_resistance > OFF_TRACK_RESISTANCE).count();
        Exposure {
            distance: speed * dt,
            lateral_g: (speed * car.state.angular_velocity.z).abs() / GRAVITY,
            speed,
            wet: match ground {
                Ground::Track(t) => t.conditions().wetness.clamp(0.0, 1.0),
                _ => 0.0,
            },
            off_track: off as f64 / out.corners.len() as f64,
            brake_energy: out.corners.iter().map(|c| c.brake.power.max(0.0)).sum::<f64>() * dt,
        }
    }
}

impl Wear {
    pub fn grown(self, e: &Exposure) -> Wear {
        let d = e.distance;
        Wear {
            rubber: self.rubber + d * e.lateral_g,
            grime: self.grime + d * (1.0 + GRIME_WET * e.wet + GRIME_OFF * e.off_track),
            chips: self.chips + d * ((e.speed / CHIP_SPEED).powi(2) + CHIPS_OFF * e.off_track),
            spray: self.spray + d * e.wet,
            dust: self.dust + e.brake_energy,
        }
    }

    pub fn amounts(&self) -> [f32; 4] {
        [(self.rubber, RUBBER_FULL), (self.grime, GRIME_FULL), (self.chips, CHIPS_FULL), (self.spray, SPRAY_FULL)].map(|(x, full)| saturating(x, full))
    }

    pub fn dust(&self) -> f32 {
        saturating(self.dust, DUST_FULL)
    }

    pub fn worn(amount: f64) -> Wear {
        let at = |full: f64| -full * (1.0 - amount.clamp(0.0, 0.999)).pln();
        Wear { rubber: at(RUBBER_FULL), grime: at(GRIME_FULL), chips: at(CHIPS_FULL), spray: at(SPRAY_FULL), dust: at(DUST_FULL) }
    }
}

fn saturating(x: f64, full: f64) -> f32 {
    (1.0 - (-x.max(0.0) / full).pexp()) as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    fn exposure(distance: f64) -> Exposure {
        Exposure { distance, lateral_g: 1.0, speed: 40.0, wet: 0.0, off_track: 0.0, brake_energy: 0.0 }
    }

    #[test]
    fn wear_builds_with_running_and_never_goes_back() {
        let mut w = Wear::default();
        assert_eq!(w.amounts(), [0.0; 4]);
        let mut last = w.amounts();
        for _ in 0..50 {
            w = w.grown(&exposure(1_000.0));
            let now = w.amounts();
            assert!(now.iter().zip(&last).all(|(a, b)| a >= b));
            last = now;
        }
        assert!(last[0] > 0.8 && last[1] > 0.5 && last[3] == 0.0, "50 km dry: {last:?}");
    }

    #[test]
    fn off_track_and_wet_running_dirty_the_car_faster() {
        let dry = Wear::default().grown(&exposure(5_000.0)).amounts();
        let off = Wear::default().grown(&Exposure { off_track: 0.5, ..exposure(5_000.0) }).amounts();
        let wet = Wear::default().grown(&Exposure { wet: 1.0, ..exposure(5_000.0) }).amounts();
        assert!(off[1] > 2.0 * dry[1] && off[2] > 2.0 * dry[2], "grime and chips off track: {dry:?} -> {off:?}");
        assert!(wet[1] > dry[1] && wet[3] > 0.4 && dry[3] == 0.0, "grime and spray in the wet: {dry:?} -> {wet:?}");
    }

    #[test]
    fn worn_gives_the_amount_asked_for() {
        let a = Wear::worn(0.6).amounts();
        assert!(a.iter().all(|&x| (x - 0.6).abs() < 1e-5), "{a:?}");
        assert!((Wear::worn(0.6).dust() - 0.6).abs() < 1e-5);
    }
}
