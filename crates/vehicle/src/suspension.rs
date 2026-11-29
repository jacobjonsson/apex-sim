#![deny(clippy::disallowed_types)]

use apex_core::fmath::PortableMath;
use apex_core::math::Vec3;
use serde::Deserialize;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CornerKinematics {
    pub contact_rate: Vec3,
    pub camber_rate: f64,
    pub steer_rate: f64,
    pub pitch_rate: f64,
    side: f64,
    sv_ic: (f64, f64),
    linkage: Option<Linkage>,
    spatial: Option<SpatialLinkage>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CornerPose {
    pub travel: f64,
    pub contact: Vec3,
    pub contact_rate: Vec3,
    pub camber: f64,
    pub camber_rate: f64,
    pub steer: f64,
    pub steer_rate: f64,
    pub steer_per_rack: f64,
    pub pitch: f64,
    pub pitch_rate: f64,
    pub toe_axis: Option<ToeAxis>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToeAxis {
    pub point: Vec3,
    pub direction: Vec3,
}

impl CornerPose {
    pub fn anti_brake(&self, front: bool, brake_share: f64, cg_height: f64, wheelbase: f64) -> f64 {
        let ahead = if front { 1.0 } else { -1.0 };
        ahead * self.contact_rate.x * wheelbase / cg_height * brake_share
    }

    pub fn anti_squat(&self, front: bool, wheel_radius: f64, cg_height: f64, wheelbase: f64) -> f64 {
        let toward_middle = if front { -1.0 } else { 1.0 };
        -toward_middle * (self.contact_rate.x + wheel_radius * self.pitch_rate) * wheelbase / cg_height
    }

    pub fn turn_rate(&self) -> Vec3 {
        let (s, c) = self.pitch.psin_cos();
        Vec3::new(-self.camber_rate * c, self.pitch_rate, self.camber_rate * s)
    }

    pub fn sv_instant_centre(&self) -> Option<(f64, f64)> {
        (self.pitch_rate.abs() > 1e-12)
            .then(|| (self.contact.x + 1.0 / self.pitch_rate, self.contact.z - self.contact_rate.x / self.pitch_rate))
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxleGeometry {
    pub track: f64,
    pub roll_centre_height: f64,
    pub fv_swing_arm_length: f64,
    pub sv_swing_arm_length: f64,
    pub sv_ic_height: f64,
    pub bump_steer: f64,
    pub linkage: Option<LinkageGeometry>,
    pub hardpoints: Option<Hardpoints>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkageGeometry {
    pub ball_joint_heights: [f64; 2],
    pub arm_lengths: [f64; 2],
    pub axis_inclination: f64,
    pub axis_offset: f64,
    pub axis_caster: f64,
    pub axis_trail: f64,
    pub static_camber: f64,
    pub wheel_radius: f64,
    pub tie_rod: Option<TieRodGeometry>,
    pub pivot_sweep: [f64; 2],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TieRodGeometry {
    pub outer: Vec3,
    pub inner: (f64, f64),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wishbone {
    pub front: Vec3,
    pub rear: Vec3,
    pub ball_joint: Vec3,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hardpoints {
    pub lower: Wishbone,
    pub upper: Wishbone,
    pub tie_rod: [Vec3; 2],
    pub static_camber: f64,
    pub wheel_radius: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RideHeightValues {
    pub roll_centre_height: f64,
    pub fv_swing_arm_length: f64,
    pub sv_swing_arm_length: f64,
    pub sv_ic_height: f64,
    pub bump_steer: f64,
}

impl Hardpoints {
    pub fn axis(&self) -> (f64, f64, f64, f64) {
        let (l, u) = (self.lower.ball_joint, self.upper.ball_joint);
        let e = u - l;
        let ground = l - e * (l.z / e.z);
        ((-e.x).patan2(e.z), (-e.y).patan2(e.z), ground.x, -ground.y)
    }

    pub fn chassis_pivots(&self, left: bool) -> [[Vec3; 2]; 2] {
        let s = if left { 1.0 } else { -1.0 };
        [[on_side(self.lower.front, s), on_side(self.lower.rear, s)], [on_side(self.upper.front, s), on_side(self.upper.rear, s)]]
    }

    pub fn shifted(&self, shift: Vec3) -> Self {
        let m = |p: Vec3| p + shift;
        let w = |a: &Wishbone| Wishbone { front: m(a.front), rear: m(a.rear), ball_joint: m(a.ball_joint) };
        Self { lower: w(&self.lower), upper: w(&self.upper), tie_rod: self.tie_rod.map(m), ..*self }
    }
}

impl AxleGeometry {
    pub fn corner(&self, front: bool, left: bool) -> CornerKinematics {
        let side = if left { 1.0 } else { -1.0 };
        let toward_middle = if front { -1.0 } else { 1.0 };
        let sv = self.sv_ic_height / self.sv_swing_arm_length;
        let spatial = self
            .hardpoints(front)
            .and_then(|h| h.map(|h| SpatialLinkage::new(&h)).transpose())
            .expect("linkage validated when the car was loaded");
        CornerKinematics {
            contact_rate: Vec3::new(-toward_middle * sv, side * self.roll_centre_height / (0.5 * self.track), 1.0),
            camber_rate: -side / self.fv_swing_arm_length,
            steer_rate: -side * self.bump_steer,
            pitch_rate: toward_middle / self.sv_swing_arm_length,
            side,
            sv_ic: (toward_middle * self.sv_swing_arm_length, self.sv_ic_height),
            linkage: if spatial.is_some() {
                None
            } else {
                self.linkage.map(|g| Linkage::new(&g, self.fv_ic()).expect("linkage validated when the car was loaded"))
            },
            spatial,
        }
    }

    pub fn validate(&self, front: bool) -> Result<(), String> {
        let range = if let Some(h) = self.hardpoints(front)? {
            let l = SpatialLinkage::new(&h)?;
            if self.hardpoints.is_some() {
                self.check_ride_height(&l.ride_height_values(front, self.track))?;
            }
            l.range
        } else if let Some(g) = &self.linkage {
            Linkage::new(g, self.fv_ic())?.range
        } else {
            return Ok(());
        };
        if range.0 > -0.08 || range.1 < 0.08 {
            return Err(format!(
                "linkage only moves from {:.0} to {:+.0} mm of travel (needs +-80 mm)",
                range.0 * 1e3,
                range.1 * 1e3
            ));
        }
        Ok(())
    }

    fn check_ride_height(&self, v: &RideHeightValues) -> Result<(), String> {
        let close = |a: f64, b: f64, abs: f64, rel: f64| (a - b).abs() <= abs + rel * b.abs();
        let ok = close(v.roll_centre_height, self.roll_centre_height, 1e-3, 0.0)
            && close(v.fv_swing_arm_length, self.fv_swing_arm_length, 0.0, 0.01)
            && close(v.sv_swing_arm_length, self.sv_swing_arm_length, 0.0, 0.01)
            && close(v.sv_ic_height, self.sv_ic_height, 1e-3, 0.0)
            && close(v.bump_steer.to_degrees(), self.bump_steer.to_degrees(), 0.05, 0.0);
        if ok {
            return Ok(());
        }
        Err(format!(
            "hardpoints give roll_centre_height = {:.4}, fv_swing_arm_length = {:.3}, sv_swing_arm_length = {:.3}, \
             sv_ic_height = {:.4}, bump_steer_deg_per_m = {:.3}; the axle's values must match (within 1 mm, 1 %, 0.05 deg/m)",
            v.roll_centre_height,
            v.fv_swing_arm_length,
            v.sv_swing_arm_length,
            v.sv_ic_height,
            v.bump_steer.to_degrees()
        ))
    }

    pub fn hardpoints(&self, front: bool) -> Result<Option<Hardpoints>, String> {
        if self.hardpoints.is_some() {
            return Ok(self.hardpoints);
        }
        let Some(g) = &self.linkage else { return Ok(None) };
        let Some(tie_rod) = &g.tie_rod else { return Ok(None) };
        let [hl, hu] = g.ball_joint_heights;
        if !(hl > 0.0 && hu > hl && g.arm_lengths.iter().all(|&a| a > 0.05) && g.wheel_radius > 0.0) {
            return Err("linkage: need 0 < lower < upper ball joint height and arm lengths > 50 mm".into());
        }
        if g.pivot_sweep.iter().any(|s| s.is_nan() || s.abs() > 30f64.to_radians()) {
            return Err("linkage: sweep_deg must be within +-30 deg".into());
        }
        let k = self.corner_linear(front);
        let omega = Vec3::new(-k.camber_rate, k.pitch_rate, 0.0);
        let e = Vec3::new(-g.axis_caster.ptan(), -g.axis_inclination.ptan(), 1.0);
        let ground = Vec3::new(g.axis_trail, -g.axis_offset, 0.0);
        let (lbj, ubj) = (ground + e * hl, ground + e * hu);
        let velocity = |p: Vec3| k.contact_rate + omega.cross(p);
        let arm = |bj: Vec3, len: f64, sweep: f64| -> Result<Wishbone, String> {
            let n = velocity(bj).try_normalize().ok_or("linkage: a ball joint does not move")?;
            let axis = (Vec3::X - n * n.x).try_normalize().ok_or("linkage: a ball joint moves fore-aft")?;
            let axis = if sweep == 0.0 { axis } else { axis * sweep.pcos() + axis.cross(n) * sweep.psin() };
            let out = axis.cross(n);
            let out = if out.y < 0.0 { -out } else { out };
            let pivot = bj - out * len;
            Ok(Wishbone { front: pivot + axis * PIVOT_SPREAD, rear: pivot - axis * PIVOT_SPREAD, ball_joint: bj })
        };
        let u = (ubj - lbj).try_normalize().ok_or("linkage: ball joints coincide")?;
        let tan_g = g.static_camber.ptan();
        let turn = (k.steer_rate - omega.y * tan_g) / (u.y * tan_g + u.z);
        let omega = omega + u * turn;
        let outer = tie_rod.outer;
        let v = velocity(lbj) + omega.cross(outer - lbj);
        let (x, y) = tie_rod.inner;
        if v.z.abs() < 1e-3 {
            return Err("linkage.tie_rod: the outer joint does not rise with the wheel".into());
        }
        let inner = Vec3::new(x, y, outer.z - ((x - outer.x) * v.x + (y - outer.y) * v.y) / v.z);
        if (inner - outer).length() < 0.05 {
            return Err("linkage.tie_rod: the rod must be longer than 50 mm".into());
        }
        Ok(Some(Hardpoints {
            lower: arm(lbj, g.arm_lengths[0], g.pivot_sweep[0])?,
            upper: arm(ubj, g.arm_lengths[1], g.pivot_sweep[1])?,
            tie_rod: [inner, outer],
            static_camber: g.static_camber,
            wheel_radius: g.wheel_radius,
        }))
    }

    fn corner_linear(&self, front: bool) -> CornerKinematics {
        Self { linkage: None, hardpoints: None, ..*self }.corner(front, true)
    }

    fn fv_ic(&self) -> V2 {
        V2::new(-self.fv_swing_arm_length, self.fv_ic_height())
    }

    pub fn fv_ic_height(&self) -> f64 {
        self.roll_centre_height * self.fv_swing_arm_length / (0.5 * self.track)
    }

    pub fn camber_gain(&self) -> f64 {
        -1.0 / self.fv_swing_arm_length
    }

    pub fn anti_brake(&self, brake_share: f64, cg_height: f64, wheelbase: f64) -> f64 {
        self.sv_ic_height / self.sv_swing_arm_length * wheelbase / cg_height * brake_share
    }

    pub fn anti_squat(&self, wheel_radius: f64, cg_height: f64, wheelbase: f64) -> f64 {
        (self.sv_ic_height - wheel_radius) / self.sv_swing_arm_length * wheelbase / cg_height
    }
}

impl CornerKinematics {
    pub fn is_linkage(&self) -> bool {
        self.linkage.is_some() || self.spatial.is_some()
    }

    pub fn is_spatial(&self) -> bool {
        self.spatial.is_some()
    }

    pub fn check_rack(&self, span: f64) -> Result<(), String> {
        self.spatial.as_ref().ok_or("steering through the rack needs a tie rod: [front.hardpoints] or a [front.linkage] with a tie_rod")?.check_rack(span)
    }

    pub fn pose(&self, travel: f64) -> CornerPose {
        self.pose_with_rack(travel, 0.0)
    }

    pub fn pose_with_rack(&self, travel: f64, rack: f64) -> CornerPose {
        if let Some(sp) = &self.spatial {
            let s = self.side;
            let st = sp.solve(travel, s * rack);
            return CornerPose {
                travel,
                contact: Vec3::new(st.contact.x, s * st.contact.y, travel),
                contact_rate: Vec3::new(st.contact_rate.x, s * st.contact_rate.y, 1.0),
                camber: s * st.camber,
                camber_rate: s * st.camber_rate,
                steer: s * st.steer,
                steer_rate: s * st.steer_rate,
                steer_per_rack: st.steer_per_rack,
                pitch: st.pitch,
                pitch_rate: st.pitch_rate,
                toe_axis: (st.ubj - st.lbj).try_normalize().map(|u| {
                    let mirror = |v: Vec3| Vec3::new(v.x, s * v.y, v.z);
                    ToeAxis { point: mirror(st.lbj - st.contact), direction: mirror(u) }
                }),
            };
        }
        let steer = self.steer_rate * travel;
        let Some(linkage) = &self.linkage else {
            return CornerPose {
                travel,
                contact: self.contact_rate * travel,
                contact_rate: self.contact_rate,
                camber: self.camber_rate * travel,
                camber_rate: self.camber_rate,
                steer,
                steer_rate: self.steer_rate,
                steer_per_rack: 0.0,
                pitch: self.pitch_rate * travel,
                pitch_rate: self.pitch_rate,
                toe_axis: None,
            };
        };
        let fv = linkage.solve(travel);
        let (pitch, dz_dpitch) = self.side_view(travel);
        let (x_ic, h) = self.sv_ic;
        let (s, c) = pitch.psin_cos();
        let s_ = self.side;
        CornerPose {
            travel,
            contact: Vec3::new(x_ic * (1.0 - c) - h * s, s_ * fv.contact.y, travel),
            contact_rate: Vec3::new((x_ic * s - h * c) / dz_dpitch, s_ * fv.contact_rate, 1.0),
            camber: s_ * fv.camber,
            camber_rate: s_ * fv.camber_rate,
            steer,
            steer_rate: self.steer_rate,
            steer_per_rack: 0.0,
            pitch,
            pitch_rate: 1.0 / dz_dpitch,
            toe_axis: None,
        }
    }

    fn side_view(&self, travel: f64) -> (f64, f64) {
        let (x_ic, h) = self.sv_ic;
        let mut p = travel * self.pitch_rate;
        let mut rate = x_ic;
        for _ in 0..12 {
            let (s, c) = p.psin_cos();
            let err = x_ic * s + h * (1.0 - c) - travel;
            rate = x_ic * c + h * s;
            if err.abs() < 1e-14 {
                break;
            }
            p -= err / rate;
        }
        (p, rate)
    }

    pub fn linkage_points(&self, travel: f64) -> Option<LinkagePoints> {
        let s = self.side;
        if let Some(sp) = &self.spatial {
            let st = sp.solve(travel, 0.0);
            let body = |p: Vec3| (s * p.y, p.z);
            return Some(LinkagePoints {
                lower_pivot: body(sp.lower.through_x(sp.lbj0.x)),
                upper_pivot: body(sp.upper.through_x(sp.ubj0.x)),
                lower_ball_joint: body(st.lbj),
                upper_ball_joint: body(st.ubj),
                wheel_centre: body(st.centre),
            });
        }
        let l = self.linkage.as_ref()?;
        let st = l.solve(travel);
        let body = |p: V2| (s * p.y, p.z);
        Some(LinkagePoints {
            lower_pivot: body(l.lower_pivot),
            upper_pivot: body(l.upper_pivot),
            lower_ball_joint: body(st.lbj),
            upper_ball_joint: body(st.ubj),
            wheel_centre: body(st.centre),
        })
    }

    pub fn solved_linkage(&self, travel: f64, rack: f64) -> Option<SolvedLinkage> {
        let sp = self.spatial.as_ref()?;
        let s = self.side;
        let st = sp.solve(travel, s * rack);
        let car_side = |p: Vec3| on_side(p, s);
        Some(SolvedLinkage {
            lower_ball_joint: car_side(st.lbj),
            upper_ball_joint: car_side(st.ubj),
            tie_rod: [car_side(sp.inner + Vec3::Y * (s * rack)), car_side(st.outer)],
        })
    }

    pub fn fv_instant_centre(&self, travel: f64) -> Option<(f64, f64)> {
        if self.spatial.is_some() {
            let p = self.pose(travel);
            let w = -p.camber_rate * p.pitch.pcos();
            return (w.abs() > 1e-12).then(|| (p.contact.y - 1.0 / w, p.contact.z + p.contact_rate.y / w));
        }
        let l = self.linkage.as_ref()?;
        let ic = l.solve(travel).ic?;
        Some((self.side * ic.y, ic.z))
    }
}

fn on_side(p: Vec3, side: f64) -> Vec3 {
    Vec3::new(p.x, side * p.y, p.z)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolvedLinkage {
    pub lower_ball_joint: Vec3,
    pub upper_ball_joint: Vec3,
    pub tie_rod: [Vec3; 2],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkagePoints {
    pub lower_pivot: (f64, f64),
    pub upper_pivot: (f64, f64),
    pub lower_ball_joint: (f64, f64),
    pub upper_ball_joint: (f64, f64),
    pub wheel_centre: (f64, f64),
}

pub fn roll_centre(track: f64, left: &CornerPose, right: &CornerPose) -> Option<(f64, f64)> {
    let line = |p: &CornerPose, y0: f64| {
        let point = V2::new(y0 + p.contact.y, p.contact.z);
        (point, V2::new(1.0, -p.contact_rate.y))
    };
    let (a, da) = line(left, 0.5 * track);
    let (b, db) = line(right, -0.5 * track);
    let ic = intersect(a, da, b, db)?;
    Some((ic.y, ic.z))
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BumpStop {
    pub gap: f64,
    pub rate: f64,
    pub progression: f64,
    #[serde(default)]
    pub hysteresis: f64,
    #[serde(default)]
    pub damping: f64,
}

const BUMP_STOP_MAX_RATE: f64 = 10.0;

const HYSTERESIS_RATE: f64 = 2.0;

const RUBBER_DAMPING_ONSET: f64 = 0.002;

impl BumpStop {
    pub fn force(&self, travel: f64) -> f64 {
        let x = travel - self.gap;
        if x <= 0.0 {
            return 0.0;
        }
        let p = self.progression;
        let solid = p * (BUMP_STOP_MAX_RATE - 1.0).sqrt();
        let progressive = |x: f64| self.rate * (x + x * x * x / (3.0 * p * p));
        if x <= solid { progressive(x) } else { progressive(solid) + BUMP_STOP_MAX_RATE * self.rate * (x - solid) }
    }

    pub fn stiffness(&self, travel: f64) -> f64 {
        let x = travel - self.gap;
        if x <= 0.0 {
            return 0.0;
        }
        let r = x / self.progression;
        self.rate * (1.0 + r * r).min(BUMP_STOP_MAX_RATE)
    }

    pub fn hysteresis_force(&self, h: f64, travel: f64, dx: f64) -> f64 {
        let bound = self.hysteresis * self.force(travel);
        (h + HYSTERESIS_RATE * self.stiffness(travel) * dx).clamp(-bound, bound)
    }

    pub fn damping_force(&self, travel: f64, rate: f64) -> f64 {
        let x = travel - self.gap;
        if x <= 0.0 || self.damping == 0.0 {
            return 0.0;
        }
        self.damping * (self.stiffness(travel) / self.rate) * (x / RUBBER_DAMPING_ONSET).min(1.0) * rate
    }

    pub fn validate(&self) -> Result<(), String> {
        if !(self.gap >= 0.0 && self.rate > 0.0 && self.progression > 0.0) {
            return Err("bump_stop: gap must be >= 0, rate and progression > 0".into());
        }
        if !(self.damping >= 0.0 && self.damping < 1e5) {
            return Err("bump_stop: damping must be in [0, 1e5) N s/m".into());
        }
        if !(0.0..=0.5).contains(&self.hysteresis) {
            return Err("bump_stop: hysteresis must be in [0, 0.5]".into());
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DroopLimit {
    pub droop: f64,
}

const DROOP_STOP_RATE: f64 = 5.0e5;
const DROOP_STOP_DAMPING: f64 = 2500.0;

impl DroopLimit {
    pub fn force(&self, travel: f64, rate: f64) -> f64 {
        let pen = -self.droop - travel;
        if pen <= 0.0 {
            return 0.0;
        }
        -(DROOP_STOP_RATE * pen - DROOP_STOP_DAMPING * rate).max(0.0)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Compliance {
    #[serde(default)]
    pub lateral_toe_deg_per_kn: f64,
    #[serde(default)]
    pub braking_toe_deg_per_kn: f64,
    #[serde(default)]
    pub lateral_camber_deg_per_kn: f64,
}

impl Compliance {
    pub fn deflection(&self, left: bool, fx: f64, fy: f64) -> (f64, f64) {
        let side = if left { 1.0 } else { -1.0 };
        let kn = |deg_per_kn: f64| deg_per_kn.to_radians() * 1e-3;
        let inboard = -side * fy;
        let toe_out = kn(self.lateral_toe_deg_per_kn) * inboard - kn(self.braking_toe_deg_per_kn) * fx;
        (side * toe_out, side * kn(self.lateral_camber_deg_per_kn) * inboard)
    }

    pub fn is_zero(&self) -> bool {
        *self == Self::default()
    }

    pub fn validate(&self) -> Result<(), String> {
        let ok = [self.lateral_toe_deg_per_kn, self.braking_toe_deg_per_kn, self.lateral_camber_deg_per_kn]
            .iter()
            .all(|v| v.abs() <= 1.0);
        if ok { Ok(()) } else { Err("compliance: each value must be within +-1 deg/kN".into()) }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct V2 {
    y: f64,
    z: f64,
}

impl V2 {
    const fn new(y: f64, z: f64) -> Self {
        Self { y, z }
    }
    fn add(self, o: Self) -> Self {
        Self::new(self.y + o.y, self.z + o.z)
    }
    fn sub(self, o: Self) -> Self {
        Self::new(self.y - o.y, self.z - o.z)
    }
    fn scale(self, k: f64) -> Self {
        Self::new(self.y * k, self.z * k)
    }
    fn cross(self, o: Self) -> f64 {
        self.y * o.z - self.z * o.y
    }
    fn len(self) -> f64 {
        self.y.phypot(self.z)
    }
    fn perp(self) -> Self {
        Self::new(-self.z, self.y)
    }
    fn rotate(self, angle: f64) -> Self {
        let (s, c) = angle.psin_cos();
        Self::new(self.y * c - self.z * s, self.y * s + self.z * c)
    }
    fn angle(self) -> f64 {
        self.z.patan2(self.y)
    }
}

fn intersect(a: V2, da: V2, b: V2, db: V2) -> Option<V2> {
    let den = da.cross(db);
    if den.abs() < 1e-12 * da.len() * db.len() {
        return None;
    }
    Some(a.add(da.scale(b.sub(a).cross(db) / den)))
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Linkage {
    lower_pivot: V2,
    upper_pivot: V2,
    lower_arm: f64,
    upper_arm: f64,
    lbj: V2,
    ubj: V2,
    centre: V2,
    coupler: f64,
    coupler_angle: f64,
    phi0: f64,
    branch: f64,
    camber0: f64,
    radius: f64,
    range: (f64, f64),
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct FvState {
    phi: f64,
    contact: V2,
    camber: f64,
    dz_dphi: f64,
    contact_rate: f64,
    camber_rate: f64,
    ic: Option<V2>,
    lbj: V2,
    ubj: V2,
    centre: V2,
}

impl Linkage {
    fn new(g: &LinkageGeometry, ic: V2) -> Result<Self, String> {
        let [hl, hu] = g.ball_joint_heights;
        let [al, au] = g.arm_lengths;
        if !(hl > 0.0 && hu > hl && al > 0.0 && au > 0.0 && g.wheel_radius > 0.0) {
            return Err("linkage: need 0 < lower < upper ball joint height and arm lengths > 0".into());
        }
        let (s, t) = (g.axis_offset, g.axis_inclination.ptan());
        let lbj = V2::new(-s - hl * t, hl);
        let ubj = V2::new(-s - hu * t, hu);
        let towards_ic = |bj: V2, len: f64| -> Result<V2, String> {
            let d = ic.sub(bj);
            if d.len() < 1e-6 {
                return Err("linkage: a ball joint sits on the instant centre".into());
            }
            Ok(bj.add(d.scale(len / d.len())))
        };
        let lower_pivot = towards_ic(lbj, al)?;
        let upper_pivot = towards_ic(ubj, au)?;
        let r = g.wheel_radius;
        let (sg, cg) = g.static_camber.psin_cos();
        let up = ubj.sub(lbj);
        let mut l = Self {
            lower_pivot,
            upper_pivot,
            lower_arm: al,
            upper_arm: au,
            lbj,
            ubj,
            centre: V2::new(r * sg, r * cg),
            coupler: up.len(),
            coupler_angle: up.angle(),
            phi0: lbj.sub(lower_pivot).angle(),
            branch: upper_pivot.sub(lbj).cross(up).signum(),
            camber0: g.static_camber,
            radius: r,
            range: (0.0, 0.0),
        };
        let reach = |dir: f64| -> f64 {
            let mut q: f64 = 0.0;
            while q.abs() < 0.15 && l.try_solve(q + dir * 1e-3).is_some() {
                q += dir * 1e-3;
            }
            q
        };
        l.range = (reach(-1.0), reach(1.0));
        if l.range.0 > -0.001 || l.range.1 < 0.001 {
            return Err("linkage: does not move from ride height".into());
        }
        Ok(l)
    }

    fn at(&self, phi: f64) -> Option<FvState> {
        let lbj = self.lower_pivot.add(V2::new(phi.pcos(), phi.psin()).scale(self.lower_arm));
        let d = self.upper_pivot.sub(lbj);
        let dist = d.len();
        let a = (self.coupler * self.coupler - self.upper_arm * self.upper_arm + dist * dist) / (2.0 * dist);
        let h2 = self.coupler * self.coupler - a * a;
        if h2 < 0.0 || dist < 1e-9 {
            return None;
        }
        let u = d.scale(1.0 / dist);
        let mid = lbj.add(u.scale(a));
        let ubj = [mid.add(u.perp().scale(h2.sqrt())), mid.sub(u.perp().scale(h2.sqrt()))]
            .into_iter()
            .find(|p| d.cross(p.sub(lbj)).signum() == self.branch)?;
        let turn = ubj.sub(lbj).angle() - self.coupler_angle;
        let centre = lbj.add(self.centre.sub(self.lbj).rotate(turn));
        let camber = self.camber0 - turn;
        let contact = centre.sub(V2::new(camber.psin(), camber.pcos()).scale(self.radius));

        let v_lbj = lbj.sub(self.lower_pivot).perp();
        let (p1, p2) = (ubj.sub(lbj).perp(), ubj.sub(self.upper_pivot).perp());
        let det = -p1.y * p2.z + p2.y * p1.z;
        if det.abs() < 1e-15 {
            return None;
        }
        let w = (v_lbj.y * p2.z - p2.y * v_lbj.z) / det;
        let v_c = v_lbj.add(contact.sub(lbj).perp().scale(w));
        if v_c.z.abs() < 1e-12 {
            return None;
        }
        let ic = intersect(self.lower_pivot, lbj.sub(self.lower_pivot), self.upper_pivot, ubj.sub(self.upper_pivot));
        Some(FvState {
            phi,
            contact,
            camber: -turn,
            dz_dphi: v_c.z,
            contact_rate: v_c.y / v_c.z,
            camber_rate: -w / v_c.z,
            ic,
            lbj,
            ubj,
            centre,
        })
    }

    fn try_solve(&self, travel: f64) -> Option<FvState> {
        let start = self.at(self.phi0)?;
        let mut st = self.at(self.phi0 + travel / start.dz_dphi)?;
        for _ in 0..30 {
            let err = st.contact.z - travel;
            if err.abs() < 1e-13 {
                return Some(st);
            }
            st = self.at(st.phi - err / st.dz_dphi)?;
        }
        ((st.contact.z - travel).abs() < 1e-9).then_some(st)
    }

    fn solve(&self, travel: f64) -> FvState {
        let q = if travel.is_finite() { travel.clamp(self.range.0, self.range.1) } else { 0.0 };
        let mut st = self.try_solve(q).expect("inside the linkage's range");
        let beyond = travel - q;
        if beyond != 0.0 {
            let shift = V2::new(st.contact_rate, 1.0).scale(beyond);
            st.contact = st.contact.add(shift);
            st.camber += st.camber_rate * beyond;
            st.lbj = st.lbj.add(shift);
            st.ubj = st.ubj.add(shift);
            st.centre = st.centre.add(shift);
        }
        st
    }
}

const PIVOT_SPREAD: f64 = 0.15;

fn rotate(v: Vec3, e: Vec3, angle: f64) -> Vec3 {
    let (s, c) = angle.psin_cos();
    v * c + e.cross(v) * s + e * (e.dot(v) * (1.0 - c))
}

fn turn_upright(v: Vec3, camber: f64, pitch: f64) -> Vec3 {
    let (sc, cc) = camber.psin_cos();
    let w = Vec3::new(v.x, v.y * cc + v.z * sc, -v.y * sc + v.z * cc);
    let (sp, cp) = pitch.psin_cos();
    Vec3::new(w.x * cp + w.z * sp, w.y, -w.x * sp + w.z * cp)
}

fn solve_angle(a: f64, b: f64, c: f64, sign: f64) -> Option<f64> {
    let k = c / a.phypot(b);
    if k.is_nan() || k.abs() > 1.0 {
        return None;
    }
    let t = b.patan2(a) + sign * k.pacos();
    Some(if t > std::f64::consts::PI { t - std::f64::consts::TAU } else { t })
}

fn branch_at_zero(a: f64, b: f64, c: f64) -> Result<f64, String> {
    let near = |sign: f64| solve_angle(a, b, c, sign).map_or(f64::INFINITY, f64::abs);
    let sign = if near(1.0) <= near(-1.0) { 1.0 } else { -1.0 };
    if near(sign) > 1e-6 {
        return Err("hardpoints: the linkage does not assemble at ride height (a link is the wrong length)".into());
    }
    if b.abs() < 1e-9 * a.phypot(b) {
        return Err("hardpoints: the linkage is at a dead centre at ride height".into());
    }
    Ok(sign)
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Arm {
    pivot: Vec3,
    axis: Vec3,
    r0: Vec3,
    b0: Vec3,
}

impl Arm {
    fn new(w: &Wishbone) -> Result<Self, String> {
        let axis = (w.front - w.rear).try_normalize().filter(|_| (w.front - w.rear).length() > 1e-3);
        let axis = axis.ok_or("hardpoints: a wishbone's front and rear pivots coincide")?;
        let axis = if axis.x < 0.0 { -axis } else { axis };
        let pivot = w.rear + axis * (w.ball_joint - w.rear).dot(axis);
        let r0 = w.ball_joint - pivot;
        if r0.length() < 0.05 {
            return Err("hardpoints: a ball joint is within 50 mm of its wishbone's pivot axis".into());
        }
        Ok(Self { pivot, axis, r0, b0: axis.cross(r0) })
    }

    fn at(&self, angle: f64) -> Vec3 {
        let (s, c) = angle.psin_cos();
        self.pivot + self.r0 * c + self.b0 * s
    }

    fn through_x(&self, x: f64) -> Vec3 {
        self.pivot + self.axis * ((x - self.pivot.x) / self.axis.x)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpatialLinkage {
    lower: Arm,
    upper: Arm,
    lbj0: Vec3,
    ubj0: Vec3,
    coupler: f64,
    e0: Vec3,
    e0_yz: (f64, f64),
    upper_branch: f64,
    inner: Vec3,
    outer0: Vec3,
    rod: f64,
    rod_branch: f64,
    spin0: Vec3,
    centre0: Vec3,
    dz0: f64,
    range: (f64, f64),
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct SpatialState {
    theta: f64,
    contact: Vec3,
    contact_rate: Vec3,
    dz_dtheta: f64,
    camber: f64,
    camber_rate: f64,
    pitch: f64,
    pitch_rate: f64,
    steer: f64,
    steer_rate: f64,
    steer_per_rack: f64,
    lbj: Vec3,
    ubj: Vec3,
    outer: Vec3,
    centre: Vec3,
}

impl SpatialLinkage {
    pub fn new(h: &Hardpoints) -> Result<Self, String> {
        let (lower, upper) = (Arm::new(&h.lower)?, Arm::new(&h.upper)?);
        let (lbj0, ubj0) = (h.lower.ball_joint, h.upper.ball_joint);
        let coupler = (ubj0 - lbj0).length();
        if !(ubj0.z > lbj0.z + 0.05 && coupler > 0.05) {
            return Err("hardpoints: the upper ball joint must be over 50 mm above the lower".into());
        }
        let e0 = (ubj0 - lbj0) / coupler;
        let [inner, outer0] = h.tie_rod;
        let rod = (outer0 - inner).length();
        if rod < 0.05 {
            return Err("hardpoints: the tie rod must be longer than 50 mm".into());
        }
        if h.wheel_radius.is_nan() || h.wheel_radius <= 0.0 {
            return Err("hardpoints: wheel radius must be > 0".into());
        }
        let (sg, cg) = h.static_camber.psin_cos();
        let mut l = Self {
            lower,
            upper,
            lbj0,
            ubj0,
            coupler,
            e0,
            e0_yz: (e0.y.phypot(e0.z), e0.z.patan2(e0.y)),
            upper_branch: 1.0,
            inner,
            outer0,
            rod,
            rod_branch: 1.0,
            spin0: Vec3::new(0.0, cg, -sg),
            centre0: Vec3::new(0.0, sg, cg) * h.wheel_radius,
            dz0: 1.0,
            range: (0.0, 0.0),
        };
        let (a, b, c) = l.upper_equation(lbj0);
        l.upper_branch = branch_at_zero(a, b, c)?;
        let (a, b, c, _, _) = l.rod_equation(lbj0, e0, outer0 - lbj0, inner);
        l.rod_branch = branch_at_zero(a, b, c)?;
        let st = l.at(0.0, 0.0).ok_or("hardpoints: the linkage locks at ride height")?;
        if st.contact.length() > 1e-9 {
            return Err("hardpoints: the linkage does not assemble at ride height".into());
        }
        l.dz0 = st.dz_dtheta;
        let reach = |dir: f64| -> f64 {
            let mut q: f64 = 0.0;
            while q.abs() < 0.15 && l.try_solve(q + dir * 1e-3, 0.0).is_some() {
                q += dir * 1e-3;
            }
            q
        };
        l.range = (reach(-1.0), reach(1.0));
        if l.range.0 > -0.001 || l.range.1 < 0.001 {
            return Err("hardpoints: the linkage does not move from ride height".into());
        }
        Ok(l)
    }

    fn upper_equation(&self, lbj: Vec3) -> (f64, f64, f64) {
        let q = self.upper.pivot - lbj;
        let rr = self.upper.r0.length_squared();
        (2.0 * q.dot(self.upper.r0), 2.0 * q.dot(self.upper.b0), self.coupler * self.coupler - q.length_squared() - rr)
    }

    fn rod_equation(&self, lbj: Vec3, u: Vec3, m: Vec3, inner: Vec3) -> (f64, f64, f64, Vec3, Vec3) {
        let m_par = u * m.dot(u);
        let m_perp = m - m_par;
        let g = lbj + m_par - inner;
        let n = u.cross(m_perp);
        let c = self.rod * self.rod - g.length_squared() - m_perp.length_squared();
        (2.0 * g.dot(m_perp), 2.0 * g.dot(n), c, m_par, m_perp)
    }

    fn at(&self, theta: f64, rack: f64) -> Option<SpatialState> {
        let lbj = self.lower.at(theta);
        let (a, b, c) = self.upper_equation(lbj);
        let ubj = self.upper.at(solve_angle(a, b, c, self.upper_branch)?);
        let du = ubj - lbj;
        let u = du / du.length();
        let (rho, beta) = self.e0_yz;
        let k = u.y / rho;
        if k.is_nan() || k.abs() > 1.0 {
            return None;
        }
        let camber = beta - k.pacos();
        let w = turn_upright(self.e0, camber, 0.0);
        let pitch = (w.z * u.x - w.x * u.z).patan2(w.z * u.z + w.x * u.x);
        let unsteered = |p: Vec3| lbj + turn_upright(p - self.lbj0, camber, pitch);
        let contact = unsteered(Vec3::ZERO);

        let v_l = self.lower.axis.cross(lbj - self.lower.pivot);
        let k_u = self.upper.axis.cross(ubj - self.upper.pivot);
        let den = k_u.dot(du);
        if den.abs() < 1e-12 {
            return None;
        }
        let u_rate = (k_u * (v_l.dot(du) / den) - v_l) / self.coupler;
        let (sp, cp) = pitch.psin_cos();
        let camber_rate = u_rate.y / w.z;
        let pitch_rate = (u_rate.x + camber_rate * sp * u.y) / u.z;
        let omega = Vec3::new(-camber_rate * cp, pitch_rate, camber_rate * sp);
        let v_c = v_l + omega.cross(contact - lbj);
        if v_c.z.abs() < 1e-12 {
            return None;
        }

        let inner = self.inner + Vec3::Y * rack;
        let m = turn_upright(self.outer0 - self.lbj0, camber, pitch);
        let (a, b, c, m_par, m_perp) = self.rod_equation(lbj, u, m, inner);
        let psi = solve_angle(a, b, c, self.rod_branch)?;
        let (s, co) = psi.psin_cos();
        let outer = lbj + m_par + m_perp * co + u.cross(m_perp) * s;
        let spin = rotate(turn_upright(self.spin0, camber, pitch), u, psi);
        let across = u.cross(u_rate);
        let (arm, rod) = (outer - lbj, outer - inner);
        let den = u.cross(arm).dot(rod);
        if den.abs() < 1e-12 {
            return None;
        }
        let total = across + u * (-(v_l + across.cross(arm)).dot(rod) / den);
        let heading_rate = |da: Vec3| (spin.x * da.y - da.x * spin.y) / (spin.x * spin.x + spin.y * spin.y);
        let steer_rate = heading_rate(total.cross(spin));
        let steer_per_rack = heading_rate(u.cross(spin) * (rod.y / den));

        let per = 1.0 / v_c.z;
        Some(SpatialState {
            theta,
            contact,
            contact_rate: v_c * per,
            dz_dtheta: v_c.z,
            camber,
            camber_rate: camber_rate * per,
            pitch,
            pitch_rate: pitch_rate * per,
            steer: (-spin.x).patan2(spin.y),
            steer_rate: steer_rate * per,
            steer_per_rack,
            lbj,
            ubj,
            outer,
            centre: unsteered(self.centre0),
        })
    }

    fn try_solve(&self, travel: f64, rack: f64) -> Option<SpatialState> {
        let mut st = self.at(travel / self.dz0, rack)?;
        for _ in 0..30 {
            let err = st.contact.z - travel;
            if err.abs() < 1e-13 {
                return Some(st);
            }
            st = self.at(st.theta - err / st.dz_dtheta, rack)?;
        }
        ((st.contact.z - travel).abs() < 1e-9).then_some(st)
    }

    fn solve(&self, travel: f64, rack: f64) -> SpatialState {
        let q = if travel.is_finite() { travel.clamp(self.range.0, self.range.1) } else { 0.0 };
        let rack = if rack.is_finite() { rack } else { 0.0 };
        let mut st = self.try_solve(q, rack).unwrap_or_else(|| self.solve_past_rack(q, rack));
        let beyond = travel - q;
        if beyond != 0.0 {
            let shift = st.contact_rate * beyond;
            st.contact += shift;
            st.camber += st.camber_rate * beyond;
            st.pitch += st.pitch_rate * beyond;
            st.steer += st.steer_rate * beyond;
            st.lbj += shift;
            st.ubj += shift;
            st.outer += shift;
            st.centre += shift;
        }
        st
    }

    #[cold]
    fn solve_past_rack(&self, travel: f64, rack: f64) -> SpatialState {
        let mut st = self
            .try_solve(travel, 0.0)
            .or_else(|| self.try_solve(0.0, 0.0))
            .expect("the linkage assembles at ride height (checked at load)");
        let (q, centre) = (st.contact.z, st.steer_per_rack);
        let (mut ok, mut bad) = (0.0, rack);
        for _ in 0..40 {
            let mid = 0.5 * (ok + bad);
            match self.try_solve(q, mid).filter(|s| s.steer_per_rack * centre > 0.0 && s.steer_per_rack.abs() <= 2.0 * centre.abs()) {
                Some(s) => (ok, st) = (mid, s),
                None => bad = mid,
            }
        }
        st.steer_per_rack = 0.0;
        st
    }

    pub fn check_rack(&self, span: f64) -> Result<(), String> {
        let centre = self.solve(0.0, 0.0).steer_per_rack;
        let (lo, hi) = self.range;
        let n = ((hi - lo) / 0.005).ceil() as usize;
        for k in 0..=n {
            let q = lo + (hi - lo) * k as f64 / n as f64;
            for j in -10..=10 {
                let rack = span * f64::from(j) / 10.0;
                let ok = self.try_solve(q, rack).is_some_and(|st| st.steer_per_rack * centre > 0.0);
                if !ok {
                    return Err(format!(
                        "the tie rod cannot follow the rack {:+.1} mm from centre at {:+.0} mm of travel \
                         (it needs {:.1} mm each way at the lock)",
                        rack * 1e3,
                        q * 1e3,
                        span * 1e3
                    ));
                }
            }
        }
        Ok(())
    }

    pub fn ride_height_values(&self, front: bool, track: f64) -> RideHeightValues {
        let st = self.solve(0.0, 0.0);
        let toward_middle = if front { -1.0 } else { 1.0 };
        let sv = toward_middle / st.pitch_rate;
        RideHeightValues {
            roll_centre_height: st.contact_rate.y * 0.5 * track,
            fv_swing_arm_length: -1.0 / st.camber_rate,
            sv_swing_arm_length: sv,
            sv_ic_height: -toward_middle * st.contact_rate.x * sv,
            bump_steer: -st.steer_rate,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axle() -> AxleGeometry {
        AxleGeometry {
            track: 1.3,
            roll_centre_height: 0.05,
            fv_swing_arm_length: 2.0,
            sv_swing_arm_length: 3.0,
            sv_ic_height: 0.12,
            bump_steer: 0.01,
            linkage: None,
            hardpoints: None,
        }
    }

    fn with_linkage() -> AxleGeometry {
        AxleGeometry {
            linkage: Some(LinkageGeometry {
                ball_joint_heights: [0.12, 0.36],
                arm_lengths: [0.48, 0.36],
                axis_inclination: 9f64.to_radians(),
                axis_offset: 0.025,
                static_camber: -1.5f64.to_radians(),
                wheel_radius: 0.26,
                axis_caster: 7f64.to_radians(),
                axis_trail: 0.02,
                tie_rod: None,
                pivot_sweep: [0.0; 2],
            }),
            ..axle()
        }
    }

    fn horizontal_per_bump(point: (f64, f64), ic: (f64, f64)) -> f64 {
        let (dh, dz) = (point.0 - ic.0, point.1 - ic.1);
        -dz / dh
    }

    #[test]
    fn contact_patch_rotates_about_the_instant_centres() {
        let a = axle();
        for (front, left) in [(true, true), (true, false), (false, true), (false, false)] {
            let k = a.corner(front, left);
            let side = if left { 1.0 } else { -1.0 };
            let y_c = side * 0.5 * a.track;
            let ic = (y_c - side * a.fv_swing_arm_length, a.fv_ic_height());
            assert!((k.contact_rate.y - horizontal_per_bump((y_c, 0.0), ic)).abs() < 1e-12);
            let ic_x = if front { -a.sv_swing_arm_length } else { a.sv_swing_arm_length };
            assert!((k.contact_rate.x - horizontal_per_bump((0.0, 0.0), (ic_x, a.sv_ic_height))).abs() < 1e-12);
            assert!(k.contact_rate.y * side > 0.0);
        }
    }

    #[test]
    fn roll_centre_is_where_the_force_line_crosses_the_centreline() {
        let a = axle();
        let k = a.corner(true, true);
        let rc = 0.5 * a.track * k.contact_rate.y;
        assert!((rc - a.roll_centre_height).abs() < 1e-12);
        let (l, r) = (k.pose(0.0), a.corner(true, false).pose(0.0));
        let (y, z) = roll_centre(a.track, &l, &r).unwrap();
        assert!(y.abs() < 1e-12 && (z - a.roll_centre_height).abs() < 1e-12);
    }

    #[test]
    fn bump_leans_the_top_of_the_wheel_inboard_and_toes_in() {
        let a = axle();
        let (l, r) = (a.corner(true, true), a.corner(true, false));
        assert!(l.camber_rate < 0.0 && r.camber_rate > 0.0);
        assert!(l.steer_rate < 0.0 && r.steer_rate > 0.0);
    }

    #[test]
    fn anti_percentages_from_side_view_geometry() {
        let mut a = axle();
        a.sv_ic_height = a.sv_swing_arm_length * 0.3 / 2.3 / 0.6;
        assert!((a.anti_brake(0.6, 0.3, 2.3) - 1.0).abs() < 1e-12);
        a.sv_ic_height = 0.26;
        assert!(a.anti_squat(0.26, 0.3, 2.3).abs() < 1e-12, "IC at hub height: no anti-squat");
    }

    #[test]
    fn linkage_matches_the_linear_model_at_ride_height() {
        let (lin, non) = (axle(), with_linkage());
        for (front, left) in [(true, true), (true, false), (false, true), (false, false)] {
            let (a, b) = (lin.corner(front, left).pose(0.0), non.corner(front, left).pose(0.0));
            assert!(b.contact.length() < 1e-12, "{:?}", b.contact);
            assert!((a.contact_rate - b.contact_rate).length() < 1e-9, "{:?} vs {:?}", a.contact_rate, b.contact_rate);
            assert!((a.camber_rate - b.camber_rate).abs() < 1e-9);
            assert!((a.pitch_rate - b.pitch_rate).abs() < 1e-12);
            assert_eq!(a.steer, b.steer);
        }
        assert!(non.validate(true).is_ok());
    }

    #[test]
    fn pose_rates_are_the_derivatives() {
        let a = with_linkage();
        for (front, left) in [(true, true), (false, false)] {
            let k = a.corner(front, left);
            for q in [-0.06, -0.03, -0.01, 0.0, 0.015, 0.04, 0.07] {
                let h = 1e-6;
                let (lo, mid, hi) = (k.pose(q - h), k.pose(q), k.pose(q + h));
                assert!((mid.contact.z - q).abs() < 1e-12);
                let fd = (hi.contact - lo.contact) / (2.0 * h);
                assert!((fd - mid.contact_rate).length() < 1e-6, "q {q}: {fd:?} vs {:?}", mid.contact_rate);
                assert!(((hi.camber - lo.camber) / (2.0 * h) - mid.camber_rate).abs() < 1e-6, "q {q}");
                assert!(((hi.pitch - lo.pitch) / (2.0 * h) - mid.pitch_rate).abs() < 1e-6, "q {q}");
            }
        }
    }

    #[test]
    fn force_line_runs_through_the_wishbone_instant_centre() {
        let a = with_linkage();
        let k = a.corner(true, false);
        for q in [-0.05, 0.0, 0.03, 0.06] {
            let p = k.pose(q);
            let (icy, icz) = k.fv_instant_centre(q).unwrap();
            let (dy, dz) = (icy - p.contact.y, icz - p.contact.z);
            assert!((dy * p.contact_rate.y + dz).abs() < 1e-9 * (dy * dy + dz * dz).sqrt(), "q {q}");
        }
    }

    #[test]
    fn curves_have_shape_and_the_roll_centre_migrates() {
        let (lin, non) = (axle(), with_linkage());
        let (k, kl) = (non.corner(true, true), lin.corner(true, true));
        let gain = |q: f64| k.pose(q).camber_rate;
        assert!(gain(0.04) < gain(0.0) && gain(0.0) < gain(-0.04), "{} {} {}", gain(-0.04), gain(0.0), gain(0.04));
        for q in [-0.01, 0.01] {
            let d = (k.pose(q).camber - kl.pose(q).camber).to_degrees();
            assert!(d.abs() < 0.01, "q {q}: {d} deg from linear");
        }
        let r = non.corner(true, false);
        let rc = |q: f64| roll_centre(non.track, &k.pose(q), &r.pose(q)).unwrap();
        assert!(rc(0.0).0.abs() < 1e-12 && (rc(0.0).1 - non.roll_centre_height).abs() < 1e-9);
        let (down, up) = (rc(0.03).1 - 0.03, rc(-0.03).1 + 0.03);
        println!("heave +-30 mm: roll centre {down} / {up} m above the ground");
        assert!(down < non.roll_centre_height && up > non.roll_centre_height, "{down} {up}");
        let rolled = roll_centre(non.track, &k.pose(-0.02), &r.pose(0.02)).unwrap();
        assert!(rolled.0.abs() > 0.01, "{rolled:?}");
        let linear = roll_centre(lin.track, &kl.pose(-0.02), &lin.corner(true, false).pose(0.02)).unwrap();
        println!("rolled 20 mm: linkage {rolled:?}, linear {linear:?}");
        assert!((rolled.0 - linear.0).abs() > 0.01, "{rolled:?} vs linear {linear:?}");
    }

    #[test]
    fn side_view_rotates_exactly_about_the_instant_centre() {
        let a = with_linkage();
        let k = a.corner(true, true);
        let (x_ic, h) = (-a.sv_swing_arm_length, a.sv_ic_height);
        for q in [-0.05, 0.05] {
            let p = k.pose(q);
            let d0 = x_ic.phypot(h);
            let d = (p.contact.x - x_ic).phypot(p.contact.z - h);
            assert!((d - d0).abs() < 1e-12);
            assert!(p.pitch * q < 0.0);
        }
    }

    #[test]
    fn linkage_points_keep_the_arm_lengths_and_follow_the_travel() {
        let a = with_linkage();
        let g = a.linkage.unwrap();
        let d = |p: (f64, f64), q: (f64, f64)| (p.0 - q.0).phypot(p.1 - q.1);
        for left in [true, false] {
            let k = a.corner(true, left);
            let side = if left { 1.0 } else { -1.0 };
            let rest = k.linkage_points(0.0).unwrap();
            for travel in [-0.07, -0.02, 0.0, 0.03, 0.07, 0.2] {
                let p = k.linkage_points(travel).unwrap();
                assert_eq!(p.lower_pivot, rest.lower_pivot, "chassis pivots are fixed");
                if travel.abs() < 0.1 {
                    assert!((d(p.lower_pivot, p.lower_ball_joint) - g.arm_lengths[0]).abs() < 1e-9);
                    assert!((d(p.upper_pivot, p.upper_ball_joint) - g.arm_lengths[1]).abs() < 1e-9);
                }
                let pose = k.pose(travel);
                assert!((d(p.wheel_centre, (pose.contact.y, pose.contact.z)) - g.wheel_radius).abs() < 1e-9);
                assert!(side * (p.lower_ball_joint.0 - p.lower_pivot.0) > 0.3);
                assert!((p.lower_ball_joint.1 - rest.lower_ball_joint.1 - travel).abs() < 0.02 + 0.1 * travel.abs());
            }
        }
        assert!(a.corner(true, true).linkage_points(0.0).is_some());
        assert!(axle().corner(true, true).linkage_points(0.0).is_none(), "linear model: no linkage");
    }

    #[test]
    fn bump_stop_is_progressive_and_continuous() {
        let b = BumpStop { gap: 0.02, rate: 50000.0, progression: 0.01, hysteresis: 0.0, damping: 0.0 };
        assert_eq!(b.force(0.02), 0.0);
        assert_eq!(b.force(-0.1), 0.0);
        assert!((b.stiffness(0.02 + 1e-9) - 50000.0).abs() < 1.0);
        assert!((b.stiffness(0.03) - 100000.0).abs() < 1e-6, "doubles at the progression");
        for x in [0.001, 0.01, 0.029, 0.03, 0.031, 0.05] {
            let h = 1e-7;
            let fd = (b.force(0.02 + x + h) - b.force(0.02 + x - h)) / (2.0 * h);
            assert!((fd / b.stiffness(0.02 + x) - 1.0).abs() < 1e-5, "x {x}: {fd} vs {}", b.stiffness(0.02 + x));
        }
        assert_eq!(b.stiffness(0.2), 500000.0);
    }

    #[test]
    fn droop_limit_only_pulls() {
        let d = DroopLimit { droop: 0.03 };
        assert_eq!(d.force(-0.02, -1.0), 0.0);
        assert!(d.force(-0.032, 0.0) < -900.0);
        assert_eq!(d.force(-0.0301, 2.0), 0.0);
    }

    fn with_tie_rod() -> AxleGeometry {
        let mut a = with_linkage();
        a.linkage.as_mut().unwrap().tie_rod =
            Some(TieRodGeometry { outer: Vec3::new(-0.08, -0.10, 0.17), inner: (-0.08, -0.47) });
        a
    }

    const CORNERS: [(bool, bool); 4] = [(true, true), (true, false), (false, true), (false, false)];

    #[test]
    fn the_solved_linkage_keeps_its_lengths_and_follows_the_rack() {
        let a = with_tie_rod();
        for (front, left) in CORNERS {
            let k = a.corner(front, left);
            let side = if left { 1.0 } else { -1.0 };
            let rest = k.solved_linkage(0.0, 0.0).unwrap();
            let [lower, upper] = a.hardpoints(front).unwrap().unwrap().chassis_pivots(left);
            let lengths = |l: &SolvedLinkage| {
                let arm = |bj: Vec3, p: [Vec3; 2]| [(bj - p[0]).length(), (bj - p[1]).length()];
                let [a, b] = arm(l.lower_ball_joint, lower);
                let [c, d] = arm(l.upper_ball_joint, upper);
                [a, b, c, d, (l.tie_rod[1] - l.tie_rod[0]).length(), (l.upper_ball_joint - l.lower_ball_joint).length()]
            };
            assert!(rest.lower_ball_joint.y * side < 0.0 && lower[0].y * side < rest.lower_ball_joint.y * side, "pivots inboard of the ball joints");
            for (travel, rack) in [(0.05, 0.0), (-0.04, 0.0), (0.02, 0.01), (0.0, -0.012)] {
                let l = k.solved_linkage(travel, rack).unwrap();
                for (x, y) in lengths(&rest).into_iter().zip(lengths(&l)) {
                    assert!((x - y).abs() < 1e-9, "{front} {left} at {travel} {rack}: {x} -> {y}");
                }
                assert!((l.tie_rod[0].y - rest.tie_rod[0].y - rack).abs() < 1e-12, "the inner joint rides on the rack");
                let pose = k.pose_with_rack(travel, rack);
                assert!((l.lower_ball_joint.z - rest.lower_ball_joint.z - pose.contact.z).abs() < 0.02);
            }
        }
        assert!(axle().corner(true, true).solved_linkage(0.0, 0.0).is_none(), "no 3D linkage, nothing solved");
    }

    #[test]
    fn spatial_linkage_matches_the_linear_model_at_ride_height() {
        let (lin, sp) = (axle(), with_tie_rod());
        for (front, left) in CORNERS {
            let k = sp.corner(front, left);
            assert!(k.is_spatial() && k.is_linkage());
            let (a, b) = (lin.corner(front, left).pose(0.0), k.pose(0.0));
            assert!(b.contact.length() < 1e-12, "{:?}", b.contact);
            assert!((a.contact_rate - b.contact_rate).length() < 1e-9, "{:?} vs {:?}", a.contact_rate, b.contact_rate);
            assert!((a.camber_rate - b.camber_rate).abs() < 1e-9, "{} vs {}", a.camber_rate, b.camber_rate);
            assert!((a.pitch_rate - b.pitch_rate).abs() < 1e-9, "{} vs {}", a.pitch_rate, b.pitch_rate);
            assert!((a.steer_rate - b.steer_rate).abs() < 1e-9, "{} vs {}", a.steer_rate, b.steer_rate);
            assert!(b.steer.abs() < 1e-12 && b.camber.abs() < 1e-12 && b.pitch.abs() < 1e-12);
            let ic = b.sv_instant_centre().unwrap();
            let x_ic = if front { -lin.sv_swing_arm_length } else { lin.sv_swing_arm_length };
            assert!((ic.0 - x_ic).abs() < 1e-7 && (ic.1 - lin.sv_ic_height).abs() < 1e-9, "{ic:?}");
            assert!((b.anti_brake(front, 0.6, 0.3, 2.4) - lin.anti_brake(0.6, 0.3, 2.4)).abs() < 1e-8);
            assert!((b.anti_squat(front, 0.27, 0.3, 2.4) - lin.anti_squat(0.27, 0.3, 2.4)).abs() < 1e-8);
            let v = sp.corner(front, true).spatial.unwrap().ride_height_values(front, sp.track);
            assert!((v.roll_centre_height - lin.roll_centre_height).abs() < 1e-9 && (v.sv_ic_height - lin.sv_ic_height).abs() < 1e-9);
            assert!((v.bump_steer - lin.bump_steer).abs() < 1e-9 && (v.fv_swing_arm_length - lin.fv_swing_arm_length).abs() < 1e-7);
        }
        assert!(sp.validate(true).is_ok() && sp.validate(false).is_ok());
    }

    #[test]
    fn spatial_pose_rates_are_the_derivatives() {
        let a = with_tie_rod();
        for front in [true, false] {
            let (k, r) = (a.corner(front, true), a.corner(front, false));
            for q in [-0.06, -0.03, -0.01, 0.0, 0.015, 0.04, 0.07] {
                let h = 1e-6;
                let (lo, mid, hi) = (k.pose(q - h), k.pose(q), k.pose(q + h));
                let d = |f: fn(&CornerPose) -> f64| (f(&hi) - f(&lo)) / (2.0 * h);
                let fd = (hi.contact - lo.contact) / (2.0 * h);
                assert!((fd - mid.contact_rate).length() < 1e-6, "q {q}: {fd:?} vs {:?}", mid.contact_rate);
                assert!((d(|p| p.camber) - mid.camber_rate).abs() < 1e-6, "q {q}");
                assert!((d(|p| p.pitch) - mid.pitch_rate).abs() < 1e-6, "q {q}");
                assert!((d(|p| p.steer) - mid.steer_rate).abs() < 1e-6, "q {q}: {} vs {}", d(|p| p.steer), mid.steer_rate);
                let m = r.pose(q);
                assert!((m.contact.y + mid.contact.y).abs() < 1e-15 && m.contact.x == mid.contact.x);
                assert!(m.camber == -mid.camber && m.steer == -mid.steer && m.pitch == mid.pitch);
            }
        }
    }

    #[test]
    fn rack_steers_the_wheel_about_the_ball_joints() {
        let a = with_tie_rod();
        let (k, r) = (a.corner(true, true), a.corner(true, false));
        k.check_rack(0.03).unwrap();
        assert!(k.pose(0.0).steer_per_rack < -1.0, "{}", k.pose(0.0).steer_per_rack);
        for q in [-0.05, 0.0, 0.03] {
            assert_eq!(k.pose_with_rack(q, 0.0), k.pose(q));
            for x in [-0.025, -0.01, 0.004, 0.02] {
                let h = 1e-6;
                let mid = k.pose_with_rack(q, x);
                let by_rack = (k.pose_with_rack(q, x + h).steer - k.pose_with_rack(q, x - h).steer) / (2.0 * h);
                assert!((by_rack - mid.steer_per_rack).abs() < 1e-6, "q {q} x {x}: {by_rack} vs {}", mid.steer_per_rack);
                let by_travel = (k.pose_with_rack(q + h, x).steer - k.pose_with_rack(q - h, x).steer) / (2.0 * h);
                assert!((by_travel - mid.steer_rate).abs() < 1e-6, "q {q} x {x}: {by_travel} vs {}", mid.steer_rate);
                let plain = k.pose(q);
                assert!((mid.contact - plain.contact).length() < 1e-15 && mid.camber == plain.camber && mid.pitch == plain.pitch);
                assert!(mid.steer.signum() == -x.signum() && mid.steer.abs() > 0.5 * x.abs());
                let m = r.pose_with_rack(q, -x);
                assert!((m.steer + mid.steer).abs() < 1e-15 && m.steer_per_rack == mid.steer_per_rack);
            }
        }
        assert!(k.check_rack(0.5).is_err());
        assert!(a.corner(true, true).pose(0.0).steer_per_rack != 0.0 && axle().corner(true, true).check_rack(0.01).is_err());
    }

    #[test]
    fn rack_past_the_rod_holds_instead_of_panicking() {
        let k = with_tie_rod().corner(true, true);
        assert!(k.check_rack(0.5).is_err());
        for q in [-0.04, 0.0, 0.03] {
            let plain = k.pose(q);
            for dir in [-1.0, 1.0] {
                let past = k.pose_with_rack(q, dir * 0.5);
                let further = k.pose_with_rack(q, dir * 0.6);
                assert!(past.steer.is_finite() && past.steer_rate.is_finite() && past.steer_per_rack == 0.0, "{past:?}");
                assert!((past.steer - further.steer).abs() < 1e-9, "{} vs {}", past.steer, further.steer);
                let inside = k.pose_with_rack(q, dir * 0.02);
                assert!((past.steer - plain.steer) * (inside.steer - plain.steer) > 0.0);
                assert!((past.steer - plain.steer).abs() > (inside.steer - plain.steer).abs(), "q {q}: {} vs {}", past.steer, inside.steer);
                assert!((past.contact - plain.contact).length() < 1e-9 && (past.camber - plain.camber).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn spatial_links_stay_rigid() {
        let a = with_tie_rod();
        let h = a.hardpoints(true).unwrap().unwrap();
        let l = SpatialLinkage::new(&h).unwrap();
        let to_axis = |w: &Wishbone, p: Vec3| {
            let e = (w.front - w.rear) / (w.front - w.rear).length();
            (p - w.rear - e * (p - w.rear).dot(e)).length()
        };
        let len0 = [to_axis(&h.lower, h.lower.ball_joint), to_axis(&h.upper, h.upper.ball_joint)];
        let rod0 = (h.tie_rod[1] - h.tie_rod[0]).length();
        for q in [-0.08, -0.03, 0.02, 0.05, 0.08] {
            let st = l.solve(q, 0.0);
            assert!((st.contact.z - q).abs() < 1e-12);
            assert!((to_axis(&h.lower, st.lbj) - len0[0]).abs() < 1e-12);
            assert!((to_axis(&h.upper, st.ubj) - len0[1]).abs() < 1e-12);
            assert!(((st.ubj - st.lbj).length() - l.coupler).abs() < 1e-12);
            assert!(((st.outer - h.tie_rod[0]).length() - rod0).abs() < 1e-12, "q {q}");
            assert!(((st.centre - st.contact).length() - h.wheel_radius).abs() < 1e-12);
        }
    }

    #[test]
    fn given_hardpoints_are_the_same_linkage() {
        let built = with_tie_rod();
        for front in [true, false] {
            let given = AxleGeometry { linkage: None, hardpoints: built.hardpoints(front).unwrap(), ..built };
            assert!(given.validate(front).is_ok(), "{:?}", given.validate(front));
            for q in [-0.05, 0.0, 0.03] {
                assert_eq!(given.corner(front, false).pose(q), built.corner(front, false).pose(q));
            }
            let off = AxleGeometry { roll_centre_height: built.roll_centre_height + 0.01, ..given };
            let e = off.validate(front).unwrap_err();
            assert!(e.contains("roll_centre_height = 0.0500"), "{e}");
        }
        let mut h = built.hardpoints(true).unwrap().unwrap();
        h.tie_rod[0].z += 0.3;
        h.tie_rod[0].y += 0.3;
        let short = Hardpoints { tie_rod: [h.tie_rod[1] + Vec3::new(0.0, 0.0, 0.01), h.tie_rod[1]], ..h };
        assert!(SpatialLinkage::new(&short).is_err());
    }

    #[test]
    fn side_view_instant_centre_moves_with_travel() {
        let (fixed, sp) = (with_linkage(), with_tie_rod());
        let (kf, ks) = (fixed.corner(true, true), sp.corner(true, true));
        let anti = |k: &CornerKinematics, q: f64| k.pose(q).anti_brake(true, 0.6, 0.3, 2.4);
        let ic = |k: &CornerKinematics, q: f64| k.pose(q).sv_instant_centre().unwrap();
        for q in [-0.04, 0.04] {
            assert!((ic(&kf, q).0 + fixed.sv_swing_arm_length).abs() < 1e-9 && (ic(&kf, q).1 - fixed.sv_ic_height).abs() < 1e-9);
            let (moved, a) = (ic(&ks, q), anti(&ks, q));
            println!("travel {q}: 3D side-view IC {moved:?}, anti-dive {a:.4} (fixed IC {:.4})", anti(&kf, q));
            assert!((moved.1 - fixed.sv_ic_height).abs() > 1e-3, "{moved:?}");
            assert!((a - anti(&kf, q)).abs() > 1e-3);
            assert!(ks.pose(q).pitch * q < 0.0, "front bump pitches the top of the upright rearward");
        }
    }

    #[test]
    fn swept_pivots_bend_the_anti_curves() {
        let swept = |deg: f64| {
            let mut a = with_tie_rod();
            a.linkage.as_mut().unwrap().pivot_sweep = [deg.to_radians(); 2];
            a
        };
        let (lin, flat, fwd, back) = (axle(), with_tie_rod(), swept(5.0), swept(-5.0));
        for (front, left) in CORNERS {
            let (a, b) = (lin.corner(front, left).pose(0.0), fwd.corner(front, left).pose(0.0));
            assert!((a.contact_rate - b.contact_rate).length() < 1e-9, "{:?} vs {:?}", a.contact_rate, b.contact_rate);
            assert!((a.camber_rate - b.camber_rate).abs() < 1e-9 && (a.pitch_rate - b.pitch_rate).abs() < 1e-9);
            assert!((a.steer_rate - b.steer_rate).abs() < 1e-9);
        }
        let h = fwd.hardpoints(true).unwrap().unwrap();
        for w in [&h.lower, &h.upper] {
            let d = w.front - w.rear;
            let sweep = (-d.y).patan2(d.x).to_degrees();
            assert!(sweep > 4.0 && sweep < 7.0, "plan-view sweep {sweep} deg");
        }
        let anti = |a: &AxleGeometry, q: f64| a.corner(true, true).pose(q).anti_brake(true, 0.6, 0.3, 2.4);
        let bend = |a: &AxleGeometry| (anti(a, 0.04) - anti(a, -0.04)) / anti(a, 0.0);
        println!("anti-dive -40 / 0 / +40 mm: unswept {:.4} {:.4} {:.4}, +5 deg {:.4} {:.4} {:.4}, -5 deg {:.4} {:.4} {:.4}",
            anti(&flat, -0.04), anti(&flat, 0.0), anti(&flat, 0.04),
            anti(&fwd, -0.04), anti(&fwd, 0.0), anti(&fwd, 0.04),
            anti(&back, -0.04), anti(&back, 0.0), anti(&back, 0.04));
        assert!(bend(&flat).abs() < 0.02, "unswept {}", bend(&flat));
        assert!(bend(&fwd) < -0.1 && bend(&back) > 0.1, "{} {}", bend(&fwd), bend(&back));
        let k = fwd.corner(true, false);
        for q in [-0.05, 0.0, 0.04] {
            let e = 1e-6;
            let (lo, mid, hi) = (k.pose(q - e), k.pose(q), k.pose(q + e));
            assert!(((hi.contact - lo.contact) / (2.0 * e) - mid.contact_rate).length() < 1e-6, "q {q}");
            assert!(((hi.pitch - lo.pitch) / (2.0 * e) - mid.pitch_rate).abs() < 1e-6, "q {q}");
            assert!(((hi.steer - lo.steer) / (2.0 * e) - mid.steer_rate).abs() < 1e-6, "q {q}");
        }
        assert!(fwd.validate(true).is_ok() && fwd.validate(false).is_ok());
        assert!(swept(40.0).hardpoints(true).is_err());
        assert_eq!(swept(0.0).hardpoints(true).unwrap(), flat.hardpoints(true).unwrap());
    }

    #[test]
    fn compliance_yields_to_the_tire_forces() {
        let c = Compliance { lateral_toe_deg_per_kn: 0.1, braking_toe_deg_per_kn: 0.05, lateral_camber_deg_per_kn: 0.2 };
        let (steer, camber) = c.deflection(true, 0.0, -2000.0);
        assert!((steer.to_degrees() - 0.2).abs() < 1e-12 && (camber.to_degrees() - 0.4).abs() < 1e-12, "{steer} {camber}");
        let (rs, rc) = c.deflection(false, 0.0, 2000.0);
        assert!((rs + steer).abs() < 1e-15 && (rc + camber).abs() < 1e-15);
        let (bs, bc) = c.deflection(true, -3000.0, 0.0);
        assert!((bs.to_degrees() - 0.15).abs() < 1e-12 && bc == 0.0);
        assert!(c.deflection(false, -3000.0, 0.0).0 < 0.0, "right wheel toes out to the right");
        assert_eq!(Compliance::default().deflection(true, -3000.0, 2000.0), (0.0, 0.0));
        assert!(Compliance::default().is_zero() && !c.is_zero());
        assert!(Compliance { lateral_toe_deg_per_kn: 2.0, ..c }.validate().is_err());
    }

    #[test]
    fn rubber_damping_fades_in_and_stiffens() {
        let b = BumpStop { gap: 0.02, rate: 30000.0, progression: 0.008, hysteresis: 0.15, damping: 60.0 };
        assert_eq!(b.damping_force(0.019, 1.0), 0.0);
        assert!(b.damping_force(0.0201, 1.0) < 0.06 * 60.0, "{}", b.damping_force(0.0201, 1.0));
        assert!((b.damping_force(0.022, 1.0) - 60.0 * b.stiffness(0.022) / b.rate).abs() < 1e-9);
        assert!((b.damping_force(0.028, -0.5) + 0.5 * 120.0).abs() < 1e-9, "doubles at the progression");
        assert_eq!(BumpStop { damping: 0.0, ..b }.damping_force(0.03, 1.0), 0.0);
        assert!(BumpStop { damping: -1.0, ..b }.validate().is_err() && b.validate().is_ok());
    }

    #[test]
    fn tie_rod_gives_a_bump_steer_curve() {
        let mut a = with_tie_rod();
        a.bump_steer = 0.0;
        let k = a.corner(true, true);
        assert!(k.pose(0.0).steer_rate.abs() < 1e-12);
        let toe = |k: &CornerKinematics, q: f64| k.pose(q).steer.to_degrees();
        let curve: Vec<f64> = [-0.04, -0.02, 0.02, 0.04].iter().map(|&q| toe(&k, q)).collect();
        println!("bump steer at -40/-20/+20/+40 mm: {curve:?} deg");
        assert!(curve.iter().any(|t| t.abs() > 1e-3), "{curve:?}");
        a.linkage.as_mut().unwrap().tie_rod.as_mut().unwrap().inner.1 = -0.30;
        let k2 = a.corner(true, true);
        let bend = |k: &CornerKinematics| toe(k, 0.04) + toe(k, -0.04);
        assert!(bend(&k) * bend(&k2) < 0.0 || (bend(&k) - bend(&k2)).abs() > 0.02, "{} {}", bend(&k), bend(&k2));
    }

    #[test]
    fn spatial_front_view_ic_and_drawing() {
        let a = with_tie_rod();
        for left in [true, false] {
            let k = a.corner(true, left);
            let rest = k.linkage_points(0.0).unwrap();
            for q in [-0.05, 0.0, 0.03, 0.06] {
                let p = k.pose(q);
                let (icy, icz) = k.fv_instant_centre(q).unwrap();
                let (dy, dz) = (icy - p.contact.y, icz - p.contact.z);
                assert!((dy * p.contact_rate.y + dz).abs() < 1e-9 * dy.phypot(dz), "q {q}");
                let lp = k.linkage_points(q).unwrap();
                assert_eq!(lp.lower_pivot, rest.lower_pivot);
                assert!(((lp.wheel_centre.0 - p.contact.y).phypot(lp.wheel_centre.1 - p.contact.z) - 0.26).abs() < 2e-3);
            }
        }
        let (icy, icz) = a.corner(true, true).fv_instant_centre(0.0).unwrap();
        assert!((icy + a.fv_swing_arm_length).abs() < 1e-9 && (icz - a.fv_ic_height()).abs() < 1e-9);
    }

    fn rubber_loop(b: &BumpStop, depth: f64, n: usize) -> (f64, f64) {
        let (mut h, mut q, mut f) = (0.0, b.gap, 0.0);
        let (mut put, mut back) = (0.0, 0.0);
        for k in 1..=2 * n {
            let dx = if k <= n { depth / n as f64 } else { -depth / n as f64 };
            q += dx;
            h = b.hysteresis_force(h, q, dx);
            let f2 = b.force(q) + h;
            let w = 0.5 * (f + f2) * dx;
            if dx > 0.0 { put += w } else { back -= w }
            f = f2;
        }
        (put, back)
    }

    #[test]
    fn rubber_hysteresis_loop() {
        let b = BumpStop { gap: 0.02, rate: 30000.0, progression: 0.008, hysteresis: 0.15, damping: 0.0 };
        let elastic = |x: f64| {
            let n = 2000;
            (0..n).map(|k| 0.5 * (b.force(b.gap + x * k as f64 / n as f64) + b.force(b.gap + x * (k + 1) as f64 / n as f64)) * x / n as f64).sum::<f64>()
        };
        for depth in [0.005, 0.015, 0.03] {
            let (put, back) = rubber_loop(&b, depth, 1000);
            let (put_c, back_c) = rubber_loop(&b, depth, 280);
            let lost = put - back;
            let e = elastic(depth);
            println!("rubber {:.0} mm: in {put:.2} J, back {back:.2} J, lost {:.1} % of elastic {e:.2} J", depth * 1e3, 100.0 * lost / e);
            assert!(lost > 0.0 && lost < 2.0 * b.hysteresis * e * 1.001, "{lost} vs {e}");
            assert!(lost > 2.0 * b.hysteresis * e * 0.8, "{lost} vs {e}");
            assert!(((put_c - back_c) / lost - 1.0).abs() < 0.02, "step size: {} vs {lost}", put_c - back_c);
        }
        let elastic_only = BumpStop { hysteresis: 0.0, ..b };
        let (put, back) = rubber_loop(&elastic_only, 0.02, 1000);
        assert!((put - back).abs() < 1e-9 * put);
        assert!(BumpStop { hysteresis: 0.6, ..b }.validate().is_err());
    }

    #[test]
    fn rubber_hysteresis_is_smooth_at_a_reversal() {
        let b = BumpStop { gap: 0.02, rate: 30000.0, progression: 0.008, hysteresis: 0.15, damping: 0.0 };
        let (mut h, mut q) = (0.0, b.gap);
        for _ in 0..100 {
            q += 1e-4;
            h = b.hysteresis_force(h, q, 1e-4);
        }
        assert!((h - b.hysteresis * b.force(q)).abs() < 1e-9, "loading curve");
        let mut f = b.force(q) + h;
        for k in 0..400 {
            let dx = 2e-6 * if (k / 5) % 2 == 0 { -1.0 } else { 1.0 };
            q += dx;
            h = b.hysteresis_force(h, q, dx);
            let f2 = b.force(q) + h;
            assert!((f2 - f).abs() <= (1.0 + b.hysteresis + HYSTERESIS_RATE) * b.stiffness(q) * dx.abs() * 1.0001, "step {k}");
            f = f2;
        }
    }
}
