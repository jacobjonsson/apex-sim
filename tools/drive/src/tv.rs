//! TV cameras for watching the car (APE-42): posts along the track, every
//! [`SPACING`] or so, on alternate sides beyond the edge and up a little,
//! as a broadcaster places them. The car in view is shown from the post it
//! is coming up to, until it is [`LEAD`] past it, then from the next; each
//! post turns to follow the car and zooms so the car fills about the same
//! part of the picture near or far.

use apex_core::math::{Quat, Vec3};
use apex_render::Camera;
use apex_track::Track;

/// Posts about this far apart along the lap [m].
pub const SPACING: f64 = 220.0;
/// A post stands this far beyond the track's edge [m] and this high above
/// the road [m].
pub const OUT: f64 = 9.0;
pub const HEIGHT: f64 = 4.0;
/// The view moves to the next post once the car is this far past one [m].
pub const LEAD: f64 = 30.0;
/// The picture's height at the car [m] (the zoom), and the widest and
/// narrowest field of view [rad].
pub const FRAME: f64 = 9.0;
pub const FOV: [f64; 2] = [0.05, 0.8];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Post {
    /// Along the lap [m].
    pub s: f64,
    pub position: Vec3,
}

/// The track's TV posts, and the car's place on the lap.
#[derive(Debug, Clone)]
pub struct TvCameras {
    pub posts: Vec<Post>,
    length: f64,
    hint: Option<usize>,
}

impl TvCameras {
    pub fn new(track: &Track) -> Self {
        let length = track.length();
        let n = ((length / SPACING).round() as usize).max(3);
        let posts = (0..n)
            .map(|k| {
                let s = k as f64 * length / n as f64;
                let st = track.stations()[track.station_index(s)];
                let side = if k % 2 == 0 { 1.0 } else { -1.0 };
                Post { s, position: st.centre + st.left * (side * (st.half_width + OUT)) + Vec3::Z * HEIGHT }
            })
            .collect();
        Self { posts, length, hint: None }
    }

    /// The post that shows a car at `s` on the lap: the one it is coming
    /// up to, or has passed by less than [`LEAD`].
    pub fn post_for(&self, s: f64) -> usize {
        let len = self.length;
        (0..self.posts.len()).min_by(|&a, &b| ((self.posts[a].s - s + LEAD).rem_euclid(len)).total_cmp(&(self.posts[b].s - s + LEAD).rem_euclid(len))).unwrap_or(0)
    }

    /// The camera on the car at `target` on `track`.
    pub fn camera(&mut self, track: &Track, target: Vec3) -> Camera {
        let loc = track.locate(target, self.hint);
        self.hint = Some(loc.index);
        let post = self.posts[self.post_for(loc.s)];
        look_at(post.position, target)
    }
}

/// A camera at `position` turned to `target`, zoomed to [`FRAME`].
pub fn look_at(position: Vec3, target: Vec3) -> Camera {
    let look = target - position;
    let heading = look.y.atan2(look.x);
    let pitch = -look.z.atan2(look.x.hypot(look.y));
    let distance = look.length().max(1.0);
    Camera {
        position,
        orientation: Quat::from_axis_angle(Vec3::Z, heading) * Quat::from_axis_angle(Vec3::Y, pitch),
        vertical_fov: (2.0 * (0.5 * FRAME / distance).atan()).clamp(FOV[0], FOV[1]),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    /// Posts round the lap on alternate sides beyond the edge; a car is
    /// shown from the post ahead of it until 30 m past, and each camera
    /// looks straight at it, zoomed in further the further it is.
    #[test]
    fn the_post_ahead_looks_at_the_car() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Track::load(&data, "tracks/zandvoort.toml").unwrap();
        let mut tv = TvCameras::new(&track);
        let n = tv.posts.len();
        assert!(n >= 6 && (track.length() / n as f64 - SPACING).abs() < 0.5 * SPACING, "{n} posts");
        for p in &tv.posts {
            let loc = track.locate(p.position, None);
            assert!(loc.offset.abs() > track.stations()[loc.index].half_width + 0.5 * OUT, "a post on the road at {:.0} m", p.s);
        }
        let s1 = tv.posts[1].s;
        assert_eq!(tv.post_for(s1 - 50.0), 1, "coming up to post 1");
        assert_eq!(tv.post_for(s1 + 20.0), 1, "just past it");
        assert_eq!(tv.post_for(s1 + 40.0), 2, "on to the next");
        assert_eq!(tv.post_for(track.length() - 10.0), 0, "round the line");
        let st = track.stations()[track.station_index(s1 - 50.0)];
        let car = st.centre + Vec3::Z * 0.4;
        let cam = tv.camera(&track, car);
        let dir = cam.orientation.rotate(Vec3::X);
        let want = (car - cam.position) * (1.0 / (car - cam.position).length());
        assert!((dir - want).length() < 1e-9);
        let near = look_at(Vec3::ZERO, Vec3::new(20.0, 0.0, 0.0)).vertical_fov;
        let far = look_at(Vec3::ZERO, Vec3::new(150.0, 0.0, 0.0)).vertical_fov;
        assert!(far < near && far >= FOV[0] && near <= FOV[1]);
    }
}
