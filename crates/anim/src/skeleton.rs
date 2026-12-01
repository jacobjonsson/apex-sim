use apex_core::math::{Quat, Transform};

#[derive(Debug, Clone)]
pub struct Skeleton {
    names: Vec<String>,
    parents: Vec<Option<usize>>,
    rest: Vec<Transform>,
    inverse_bind: Vec<Transform>,
    order: Vec<usize>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Pose {
    pub local: Vec<Transform>,
}

impl Skeleton {
    pub fn new(names: Vec<String>, parents: Vec<Option<usize>>, rest: Vec<Transform>, inverse_bind: Vec<Transform>) -> Result<Self, String> {
        let n = names.len();
        if parents.len() != n || rest.len() != n || inverse_bind.len() != n {
            return Err(format!("skeleton: {n} names, {} parents, {} rest poses, {} inverse binds", parents.len(), rest.len(), inverse_bind.len()));
        }
        if n == 0 {
            return Err("skeleton: no joints".into());
        }
        if let Some((k, p)) = parents.iter().enumerate().find_map(|(k, p)| p.filter(|&p| p >= n || p == k).map(|p| (k, p))) {
            return Err(format!("skeleton: joint {} has parent {p}", names[k]));
        }
        let mut order = Vec::with_capacity(n);
        let mut placed = vec![false; n];
        while order.len() < n {
            let before = order.len();
            for k in 0..n {
                if !placed[k] && parents[k].is_none_or(|p| placed[p]) {
                    placed[k] = true;
                    order.push(k);
                }
            }
            if order.len() == before {
                return Err("skeleton: the joints' parents loop".into());
            }
        }
        let unit = |t: &Transform| (t.rotation.dot(t.rotation) - 1.0).abs() < 1e-6 && t.translation.length().is_finite();
        if let Some(k) = (0..n).find(|&k| !unit(&rest[k]) || !unit(&inverse_bind[k])) {
            return Err(format!("skeleton: joint {}'s rest or inverse bind is not a rigid transform", names[k]));
        }
        Ok(Self { names, parents, rest, inverse_bind, order })
    }

    pub fn len(&self) -> usize {
        self.names.len()
    }

    pub fn is_empty(&self) -> bool {
        self.names.is_empty()
    }

    pub fn find(&self, name: &str) -> Option<usize> {
        self.names.iter().position(|n| n == name)
    }

    pub fn name(&self, joint: usize) -> &str {
        &self.names[joint]
    }

    pub fn parent(&self, joint: usize) -> Option<usize> {
        self.parents[joint]
    }

    pub fn rest_local(&self, joint: usize) -> Transform {
        self.rest[joint]
    }

    pub fn rest_pose(&self) -> Pose {
        Pose { local: self.rest.clone() }
    }

    pub fn world(&self, pose: &Pose, out: &mut [Transform]) {
        for &k in &self.order {
            let local = pose.local.get(k).copied().unwrap_or(self.rest[k]);
            out[k] = match self.parents[k] {
                Some(p) => out[p] * local,
                None => local,
            };
        }
    }

    pub fn skinning(&self, world: &[Transform], out: &mut [Transform]) {
        for ((o, w), ib) in out.iter_mut().zip(world).zip(&self.inverse_bind) {
            *o = *w * *ib;
        }
    }

    pub fn set_world_rotation(&self, pose: &mut Pose, world: &mut [Transform], joint: usize, rotation: Quat) {
        let parent = self.parents[joint].map_or(Quat::IDENTITY, |p| world[p].rotation);
        pose.local[joint].rotation = (parent.conjugate() * rotation).normalized();
        self.update_below(pose, world, joint);
    }

    pub fn update_below(&self, pose: &Pose, world: &mut [Transform], joint: usize) {
        let mut started = false;
        for &k in &self.order {
            if k == joint {
                started = true;
            }
            if !started || !(k == joint || self.descends(k, joint)) {
                continue;
            }
            let local = pose.local[k];
            world[k] = match self.parents[k] {
                Some(p) => world[p] * local,
                None => local,
            };
        }
    }

    pub fn descends(&self, joint: usize, from: usize) -> bool {
        let mut p = self.parents[joint];
        while let Some(q) = p {
            if q == from {
                return true;
            }
            p = self.parents[q];
        }
        false
    }

    pub fn chain(&self, from: usize, to: usize) -> Option<Vec<usize>> {
        let mut out = vec![to];
        let mut k = to;
        while k != from {
            k = self.parents[k]?;
            out.push(k);
        }
        out.reverse();
        Some(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::math::Vec3;

    pub(crate) fn arm() -> Skeleton {
        let at = |x: f64| Transform::from_translation(Vec3::new(x, 0.0, 0.0));
        let names = ["hand", "shoulder", "elbow"].map(String::from).to_vec();
        let parents = vec![Some(2), None, Some(1)];
        let rest = vec![at(0.25), at(0.0), at(0.3)];
        let world_rest = [at(0.55), at(0.0), at(0.3)];
        Skeleton::new(names, parents, rest, world_rest.iter().map(Transform::inverse).collect()).unwrap()
    }

    #[test]
    fn joints_compose_from_their_parents_in_any_order() {
        let s = arm();
        let mut world = vec![Transform::IDENTITY; s.len()];
        s.world(&s.rest_pose(), &mut world);
        assert!((world[s.find("hand").unwrap()].translation - Vec3::new(0.55, 0.0, 0.0)).length() < 1e-12);
        let mut skin = vec![Transform::IDENTITY; s.len()];
        s.skinning(&world, &mut skin);
        assert!(skin.iter().all(|t| t.translation.length() < 1e-12 && t.rotation.dot(Quat::IDENTITY).abs() > 1.0 - 1e-12), "the rest pose skins to identity");
        assert_eq!(s.chain(s.find("shoulder").unwrap(), s.find("hand").unwrap()), Some(vec![1, 2, 0]));
        assert_eq!(s.chain(s.find("hand").unwrap(), s.find("shoulder").unwrap()), None);
    }

    #[test]
    fn a_world_rotation_set_on_a_joint_carries_its_children() {
        let s = arm();
        let mut pose = s.rest_pose();
        let mut world = vec![Transform::IDENTITY; s.len()];
        s.world(&pose, &mut world);
        let elbow = s.find("elbow").unwrap();
        let up = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        s.set_world_rotation(&mut pose, &mut world, elbow, up);
        let hand = world[s.find("hand").unwrap()].translation;
        assert!((hand - Vec3::new(0.3, 0.25, 0.0)).length() < 1e-12, "{hand:?}");
        let mut again = vec![Transform::IDENTITY; s.len()];
        s.world(&pose, &mut again);
        assert!(again.iter().zip(&world).all(|(a, b)| (a.translation - b.translation).length() < 1e-12));
    }

    #[test]
    fn a_broken_skeleton_says_what_is_wrong() {
        let t = Transform::IDENTITY;
        let names = |n: usize| (0..n).map(|k| format!("j{k}")).collect::<Vec<_>>();
        assert!(Skeleton::new(names(2), vec![None], vec![t; 2], vec![t; 2]).unwrap_err().contains("parents"));
        assert!(Skeleton::new(names(2), vec![Some(1), Some(0)], vec![t; 2], vec![t; 2]).unwrap_err().contains("loop"));
        assert!(Skeleton::new(names(1), vec![Some(0)], vec![t], vec![t]).is_err());
        let squashed = Transform { rotation: Quat { w: 2.0, x: 0.0, y: 0.0, z: 0.0 }, ..t };
        assert!(Skeleton::new(names(1), vec![None], vec![squashed], vec![t]).unwrap_err().contains("rigid"));
        assert!(Skeleton::new(Vec::new(), Vec::new(), Vec::new(), Vec::new()).is_err());
    }
}
