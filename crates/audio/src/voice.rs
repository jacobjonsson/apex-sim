use serde::Deserialize;

pub const MAX_CYLINDERS: usize = 16;
pub const FORMANTS: usize = 4;

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EngineVoice {
    pub cylinders: usize,
    pub firing_intervals: Vec<f32>,
    pub cylinder_trim: Vec<f32>,
    pub exhaust_formants: [[f32; 3]; FORMANTS],
    pub pulse_share: f32,
    pub body_hz: f32,
    pub body_gain: f32,
    pub loud_rpm: f32,
    pub intake: IntakeVoice,
    pub pops: PopVoice,
    #[serde(default)]
    pub turbo: Option<TurboVoice>,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct IntakeVoice {
    pub base_hz: f32,
    pub hz_per_rpm: f32,
    pub q: f32,
    pub gain: f32,
    pub full_rpm: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PopVoice {
    pub min_rpm: f32,
    pub chance: f32,
    pub level: f32,
    pub cut_crackle: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TurboVoice {
    pub whistle_hz: f32,
    pub whistle_gain: f32,
    pub hiss_gain: f32,
    pub flutter_hz: f32,
    pub flutter_gain: f32,
    pub blow_off_gain: f32,
    pub blow_off_s: f32,
}

impl EngineVoice {
    pub fn validate(&self) -> Result<(), String> {
        let n = self.cylinders;
        if !(1..=MAX_CYLINDERS).contains(&n) {
            return Err(format!("sound.cylinders must be in 1 ..= {MAX_CYLINDERS}"));
        }
        if self.firing_intervals.len() != n || self.cylinder_trim.len() != n {
            return Err("sound.firing_intervals and sound.cylinder_trim need one value per cylinder, in firing order".into());
        }
        let mean = self.firing_intervals.iter().sum::<f32>() / n as f32;
        if self.firing_intervals.iter().any(|&v| !(v > 0.0 && v.is_finite())) || (mean - 1.0).abs() > 1e-3 {
            return Err("sound.firing_intervals must be > 0 and average 1 (each the share of the mean interval after that cylinder fires)".into());
        }
        if self.cylinder_trim.iter().any(|&v| !(0.0..=2.0).contains(&v)) {
            return Err("sound.cylinder_trim must be in 0 ..= 2".into());
        }
        if self.exhaust_formants.iter().any(|&[f, q, g]| !(f > 10.0 && f < 20_000.0 && q > 0.1 && q < 50.0 && (0.0..=4.0).contains(&g))) {
            return Err("sound.exhaust_formants are [hz in 10 ..= 20000, q in 0.1 ..= 50, gain in 0 ..= 4]".into());
        }
        let i = &self.intake;
        let p = &self.pops;
        let checks = [
            (self.pulse_share > 0.0 && self.pulse_share <= 1.0, "sound.pulse_share must be in (0, 1]"),
            (self.body_hz > 10.0 && self.body_hz < 2000.0, "sound.body_hz must be in (10, 2000)"),
            ((0.0..=4.0).contains(&self.body_gain), "sound.body_gain must be in 0 ..= 4"),
            (self.loud_rpm > 500.0, "sound.loud_rpm must be > 500"),
            (i.base_hz > 10.0 && i.hz_per_rpm >= 0.0 && i.q > 0.1, "sound.intake needs base_hz > 10, hz_per_rpm >= 0 and q > 0.1"),
            ((0.0..=4.0).contains(&i.gain) && i.full_rpm > 500.0, "sound.intake needs gain in 0 ..= 4 and full_rpm > 500"),
            ((0.0..=1.0).contains(&p.chance) && (0.0..=1.0).contains(&p.cut_crackle), "sound.pops: chance and cut_crackle are shares of firings, 0 ..= 1"),
            ((0.0..=2.0).contains(&p.level) && p.min_rpm >= 0.0, "sound.pops: level in 0 ..= 2, min_rpm >= 0"),
        ];
        if let Some((_, msg)) = checks.iter().find(|(ok, _)| !ok) {
            return Err((*msg).to_owned());
        }
        if let Some(t) = &self.turbo {
            let checks = [
                (t.whistle_hz > 100.0 && t.whistle_hz < 20_000.0, "sound.turbo.whistle_hz must be in (100, 20000)"),
                (t.flutter_hz > 1.0 && t.flutter_hz < 200.0, "sound.turbo.flutter_hz must be in (1, 200)"),
                (t.blow_off_s > 0.0 && t.blow_off_s < 3.0, "sound.turbo.blow_off_s must be in (0, 3)"),
                ([t.whistle_gain, t.hiss_gain, t.flutter_gain, t.blow_off_gain].iter().all(|g| (0.0..=2.0).contains(g)), "sound.turbo gains must be in 0 ..= 2"),
            ];
            if let Some((_, msg)) = checks.iter().find(|(ok, _)| !ok) {
                return Err((*msg).to_owned());
            }
        }
        Ok(())
    }

    pub(crate) fn per_cylinder(values: &[f32]) -> [f32; MAX_CYLINDERS] {
        std::array::from_fn(|k| values.get(k).copied().unwrap_or(1.0))
    }
}
