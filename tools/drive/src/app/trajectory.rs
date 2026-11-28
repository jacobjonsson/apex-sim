use apex_core::fmath::PortableMath;
use apex_core::math::Quat;
use apex_core::trajectory::{TrajectoryChannel, TrajectoryWriter};
use apex_vehicle::car::{FL, FR, RL, RR};
use apex_vehicle::{Car, CarOutput, Controls};
use std::f64::consts::{PI, TAU};
use std::fs::File;
use std::io::BufWriter;
use std::path::Path;
use super::AnyResult;

const CORNERS: [(usize, &str); 4] = [(FL, "fl"), (FR, "fr"), (RL, "rl"), (RR, "rr")];

pub(crate) fn trajectory_channels() -> Vec<TrajectoryChannel> {
    let c = TrajectoryChannel::new;
    let mut ch = vec![
        c("steering_wheel", "deg", "input"),
        c("throttle", "-", "input"),
        c("brake", "-", "input"),
        c("clutch", "-", "input"),
        c("x", "m", "position"),
        c("y", "m", "position"),
        c("z", "m", "position"),
        c("roll", "deg", "attitude"),
        c("pitch", "deg", "attitude"),
        c("yaw", "deg", "attitude"),
        c("vx", "m/s", "velocity"),
        c("vy", "m/s", "velocity"),
        c("vz", "m/s", "velocity"),
        c("roll_rate", "deg/s", "velocity"),
        c("pitch_rate", "deg/s", "velocity"),
        c("yaw_rate", "deg/s", "velocity"),
    ];
    for (field, unit) in [("fz", "N"), ("fx", "N"), ("fy", "N"), ("slip_angle", "deg"), ("slip_ratio", "-"), ("wheel_speed", "rad/s")] {
        ch.extend(CORNERS.map(|(_, k)| TrajectoryChannel::new(format!("{field}_{k}"), unit, "tire")));
    }
    for (field, unit) in [("travel", "mm"), ("suspension_force", "N")] {
        ch.extend(CORNERS.map(|(_, k)| TrajectoryChannel::new(format!("{field}_{k}"), unit, "suspension")));
    }
    ch.extend([
        c("steer_angle_fl", "deg", "steering"),
        c("steer_angle_fr", "deg", "steering"),
        c("steering_torque", "N m", "steering"),
        c("rack_torque", "N m", "steering"),
        c("gear", "-", "powertrain"),
        c("rpm", "rpm", "powertrain"),
        c("input_rpm", "rpm", "powertrain"),
        c("engine_torque", "N m", "powertrain"),
        c("clutch_torque", "N m", "powertrain"),
        c("shaft_torque", "N m", "powertrain"),
        c("wheel_torque_rl", "N m", "powertrain"),
        c("wheel_torque_rr", "N m", "powertrain"),
    ]);
    ch
}

fn roll_pitch_yaw(q: Quat) -> [f64; 3] {
    let roll = (2.0 * (q.w * q.x + q.y * q.z)).patan2(1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    let pitch = (2.0 * (q.w * q.y - q.z * q.x)).clamp(-1.0, 1.0).pasin();
    let yaw = (2.0 * (q.w * q.z + q.x * q.y)).patan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    [roll, pitch, yaw]
}

fn unwrap(previous: Option<f64>, angle: f64) -> f64 {
    match previous {
        Some(p) => p + (angle - p + PI).rem_euclid(TAU) - PI,
        None => angle,
    }
}

pub(crate) struct TrajectoryLog {
    writer: TrajectoryWriter<BufWriter<File>>,
    row: Vec<f64>,
    yaw: Option<f64>,
}

impl TrajectoryLog {
    pub(crate) fn create(path: &Path, dt: f64, source: &str) -> AnyResult<Self> {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?;
        }
        let channels = trajectory_channels();
        let row = Vec::with_capacity(channels.len());
        let writer = TrajectoryWriter::new(BufWriter::with_capacity(1 << 20, File::create(path)?), dt, source, &channels)?;
        Ok(Self { writer, row, yaw: None })
    }

    pub(crate) fn push(&mut self, car: &Car, out: &CarOutput, c: &Controls) -> AnyResult<()> {
        trajectory_row(&mut self.row, car, out, c, &mut self.yaw);
        self.writer.push(&self.row)?;
        Ok(())
    }

    pub(crate) fn finish(self) -> AnyResult<u64> {
        let rows = self.writer.rows();
        self.writer.finish()?;
        Ok(rows)
    }
}

pub(crate) fn trajectory_row(row: &mut Vec<f64>, car: &Car, out: &CarOutput, c: &Controls, yaw: &mut Option<f64>) {
    let s = &car.state;
    let [roll, pitch, heading] = roll_pitch_yaw(s.orientation);
    let heading = unwrap(*yaw, heading);
    *yaw = Some(heading);
    let v = car.body_velocity();
    let w = s.angular_velocity;
    row.clear();
    row.extend([c.steering_wheel_angle.to_degrees(), c.throttle, c.brake, c.clutch.unwrap_or(f64::NAN)]);
    row.extend([s.position.x, s.position.y, s.position.z, roll.to_degrees(), pitch.to_degrees(), heading.to_degrees()]);
    row.extend([v.x, v.y, v.z, w.x.to_degrees(), w.y.to_degrees(), w.z.to_degrees()]);
    let k = &out.corners;
    row.extend(CORNERS.map(|(i, _)| k[i].fz));
    row.extend(CORNERS.map(|(i, _)| k[i].wheel.forces.fx));
    row.extend(CORNERS.map(|(i, _)| k[i].wheel.forces.fy));
    row.extend(CORNERS.map(|(i, _)| k[i].wheel.slip_angle.to_degrees()));
    row.extend(CORNERS.map(|(i, _)| k[i].wheel.slip_ratio));
    row.extend(CORNERS.map(|(i, _)| car.wheel(i).omega()));
    row.extend(CORNERS.map(|(i, _)| k[i].travel * 1e3));
    row.extend(CORNERS.map(|(i, _)| k[i].suspension_force));
    let d = &out.drivetrain;
    row.extend([k[FL].steer_angle.to_degrees(), k[FR].steer_angle.to_degrees(), out.steering_torque, out.rack_torque]);
    row.extend([f64::from(d.gear), d.rpm, d.input_rpm, d.engine_torque, d.clutch_torque, d.shaft_torque, d.wheel_torques[RL], d.wheel_torques[RR]]);
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::math::Vec3;

    #[test]
    fn attitude_angles_come_back_from_the_quaternion_and_yaw_is_continuous() {
        let axis = |v, a| Quat::from_axis_angle(v, a);
        let q = axis(Vec3::Z, 0.3) * axis(Vec3::Y, 0.1) * axis(Vec3::X, -0.05);
        let [r, p, y] = roll_pitch_yaw(q);
        assert!((r + 0.05).abs() < 1e-12 && (p - 0.1).abs() < 1e-12 && (y - 0.3).abs() < 1e-12, "{r} {p} {y}");
        let a = unwrap(None, PI - 0.01);
        assert!((unwrap(Some(a), -PI + 0.01) - (PI + 0.01)).abs() < 1e-12);
    }

}
