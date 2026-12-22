//! Inverse kinematics for 3+2 positioning: which rotary angles point the tool
//! along a given direction relative to the part — i.e. what G53.1 will do.

use crate::machine::{KinematicType, Kinematics, MachineConfig, RotaryAxis, SolutionPreference};
use glam::{DMat3, DVec3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotarySolution {
    /// Commanded primary / secondary angles in degrees.
    pub primary: f64,
    pub secondary: f64,
}

/// Rotation about unit `w` by `theta` radians.
fn rot(w: DVec3, theta: f64) -> DMat3 {
    DMat3::from_axis_angle(w, theta)
}

/// Paden–Kahan subproblem 1: θ such that rot(w,θ)·p = q (p,q equal length after projection).
fn sp1(w: DVec3, p: DVec3, q: DVec3) -> Option<f64> {
    let pp = p - w * w.dot(p);
    let qp = q - w * w.dot(q);
    if pp.length() < 1e-9 || qp.length() < 1e-9 {
        return None; // p lies on the axis: any angle works
    }
    Some(w.dot(pp.cross(qp)).atan2(pp.dot(qp)))
}

/// Paden–Kahan subproblem 2: all (θ1, θ2) with rot(w1,θ1)·rot(w2,θ2)·p = q.
/// Free angles (singular configurations) are returned as 0.
fn sp2(w1: DVec3, w2: DVec3, p: DVec3, q: DVec3) -> Vec<(f64, f64)> {
    let a12 = w1.dot(w2);
    let den = a12 * a12 - 1.0;
    let alpha = (a12 * w2.dot(p) - w1.dot(q)) / den;
    let beta = (a12 * w1.dot(q) - w2.dot(p)) / den;
    let cr = w1.cross(w2);
    let g2 = (p.length_squared() - alpha * alpha - beta * beta - 2.0 * alpha * beta * a12) / cr.length_squared();
    if g2 < -1e-9 {
        return vec![];
    }
    let g = g2.max(0.0).sqrt();
    let gammas: Vec<f64> = if g < 1e-9 { vec![0.0] } else { vec![g, -g] };
    let mut out = Vec::new();
    for gamma in gammas {
        let c = alpha * w1 + beta * w2 + gamma * cr;
        let t2 = sp1(w2, p, c).unwrap_or(0.0);
        let t1 = sp1(w1, c, q).unwrap_or(0.0);
        out.push((t1, t2));
    }
    out
}

fn wrap180(a: f64) -> f64 {
    let mut x = (a + 180.0).rem_euclid(360.0) - 180.0;
    if x <= -180.0 + 1e-9 {
        x += 360.0;
    }
    if x.abs() < 1e-9 { 0.0 } else { x }
}

/// Angles congruent to `a` (mod 360) that lie within the axis limits.
fn candidates(ax: &RotaryAxis, a: f64) -> Vec<f64> {
    let base = wrap180(a);
    if ax.continuous {
        return vec![base];
    }
    [base - 360.0, base, base + 360.0]
        .into_iter()
        .filter(|v| *v >= ax.min - 1e-6 && *v <= ax.max + 1e-6)
        .collect()
}

impl Kinematics {
    fn w(&self) -> (DVec3, DVec3) {
        (DVec3::from(self.primary.axis).normalize(), DVec3::from(self.secondary.axis).normalize())
    }

    /// Tool direction relative to the part (WCS) for the given commanded angles.
    pub fn tool_dir(&self, s: RotarySolution) -> DVec3 {
        let (w1, w2) = self.w();
        let t0 = DVec3::from(self.tool_axis).normalize();
        let a = (self.primary.direction * s.primary).to_radians();
        let b = (self.secondary.direction * s.secondary).to_radians();
        match self.kind {
            // part: x_m = R1 R2 x_p ; tool fixed t0 → v = (R1 R2)^T t0
            KinematicType::TableTable => (rot(w1, a) * rot(w2, b)).transpose() * t0,
            KinematicType::HeadHead => rot(w1, a) * rot(w2, b) * t0,
            // head = primary, table = secondary: R_t v = R_h t0
            KinematicType::HeadTable => rot(w2, b).transpose() * rot(w1, a) * t0,
        }
    }

    /// How the machine looks at solution `s`: the rotation applied to the part
    /// (WCS → machine orientation) and the tool direction in machine coordinates.
    pub fn machine_pose(&self, s: RotarySolution) -> (DMat3, DVec3) {
        let (w1, w2) = self.w();
        let t0 = DVec3::from(self.tool_axis).normalize();
        let a = (self.primary.direction * s.primary).to_radians();
        let b = (self.secondary.direction * s.secondary).to_radians();
        match self.kind {
            KinematicType::TableTable => (rot(w1, a) * rot(w2, b), t0),
            KinematicType::HeadHead => (DMat3::IDENTITY, rot(w1, a) * rot(w2, b) * t0),
            KinematicType::HeadTable => (rot(w2, b), rot(w1, a) * t0),
        }
    }

    /// Every in-limit solution pointing the tool along `v` (WCS), unsorted.
    pub fn solve_all(&self, v: DVec3) -> Vec<RotarySolution> {
        let v = v.normalize();
        let (w1, w2) = self.w();
        let t0 = DVec3::from(self.tool_axis).normalize();
        let (p, q, neg1) = match self.kind {
            KinematicType::TableTable => (v, t0, false),
            KinematicType::HeadHead => (t0, v, false),
            KinematicType::HeadTable => (v, t0, true),
        };
        let raw = sp2(w1, w2, p, q);
        let mut out: Vec<RotarySolution> = Vec::new();
        for (t1, t2) in raw {
            let t1 = if neg1 { -t1 } else { t1 };
            let a = t1.to_degrees() * self.primary.direction;
            let b = t2.to_degrees() * self.secondary.direction;
            for pa in candidates(&self.primary, a) {
                for sb in candidates(&self.secondary, b) {
                    let s = RotarySolution { primary: pa, secondary: sb };
                    // verify (guards against sign-convention slips in singular cases)
                    if (self.tool_dir(s) - v).length() < 1e-6
                        && !out.iter().any(|o| (o.primary - pa).abs() < 1e-6 && (o.secondary - sb).abs() < 1e-6)
                    {
                        out.push(s);
                    }
                }
            }
        }
        out
    }

    /// The solution the control is expected to choose, or None if unreachable.
    pub fn solve(&self, v: DVec3) -> Option<RotarySolution> {
        let mut all = self.solve_all(v);
        let cost = |s: &RotarySolution| s.primary.abs() + s.secondary.abs() * 0.5;
        all.sort_by(|a, b| {
            let key = |s: &RotarySolution| match self.solution_preference {
                SolutionPreference::PrimaryNegative => (if s.primary <= 1e-9 { 0 } else { 1 }, cost(s)),
                SolutionPreference::PrimaryPositive => (if s.primary >= -1e-9 { 0 } else { 1 }, cost(s)),
                SolutionPreference::Shortest => (0, cost(s)),
            };
            let (ka, kb) = (key(a), key(b));
            ka.0.cmp(&kb.0).then(ka.1.partial_cmp(&kb.1).unwrap())
        });
        all.into_iter().next()
    }
}

/// Machine linear-axis position (X,Y,Z) needed to put the tool tip at WCS
/// point `p_wcs` with the rotaries at `s`, for the travel check.
pub fn machine_position(m: &MachineConfig, s: RotarySolution, p_wcs: DVec3, tool_length: f64) -> DVec3 {
    let k = &m.kinematics;
    let (w1, w2) = k.w();
    let t0 = DVec3::from(k.tool_axis).normalize();
    let a = (k.primary.direction * s.primary).to_radians();
    let b = (k.secondary.direction * s.secondary).to_radians();
    let c1 = DVec3::from(k.primary.pivot);
    let c2 = DVec3::from(k.secondary.pivot);
    let x0 = DVec3::from(m.travel_check.wcs_origin_machine) + p_wcs;
    let d = DVec3::from(k.head_pivot_offset);
    let rot_about = |c: DVec3, r: DMat3, x: DVec3| c + r * (x - c);
    match k.kind {
        KinematicType::TableTable => {
            let tip = rot_about(c1, rot(w1, a), rot_about(c2, rot(w2, b), x0));
            tip + t0 * tool_length
        }
        KinematicType::HeadHead => {
            let r = rot(w1, a) * rot(w2, b);
            x0 + r * (d + t0 * tool_length) - d
        }
        KinematicType::HeadTable => {
            let tip = rot_about(c2, rot(w2, b), x0);
            let r = rot(w1, a);
            tip + r * (d + t0 * tool_length) - d
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::MachineConfig;

    fn dirs() -> Vec<DVec3> {
        let mut v = vec![DVec3::Z, DVec3::X, -DVec3::X, DVec3::Y, -DVec3::Y];
        for i in 0..24 {
            let th = i as f64 * 15f64.to_radians();
            for el in [10.0f64, 35.0, 60.0, 85.0] {
                let e = el.to_radians();
                v.push(DVec3::new(th.cos() * e.cos(), th.sin() * e.cos(), e.sin()));
            }
        }
        v
    }

    #[test]
    fn all_kinds_roundtrip() {
        let base = MachineConfig::default_trunnion_ac_w();
        let mut kinds = vec![];
        let mut tt = base.kinematics.clone();
        tt.primary.min = -150.0;
        tt.primary.max = 150.0;
        kinds.push(tt.clone());
        let mut hh = tt.clone();
        hh.kind = KinematicType::HeadHead;
        hh.primary = RotaryAxis { name: "C".into(), axis: [0., 0., 1.], pivot: [0.; 3], direction: 1.0, min: -360.0, max: 360.0, continuous: true };
        hh.secondary = RotaryAxis { name: "B".into(), axis: [0., 1., 0.], pivot: [0.; 3], direction: 1.0, min: -120.0, max: 120.0, continuous: false };
        kinds.push(hh.clone());
        let mut ht = hh.clone();
        ht.kind = KinematicType::HeadTable;
        ht.primary = hh.secondary.clone();
        ht.secondary = RotaryAxis { name: "C".into(), axis: [0., 0., 1.], pivot: [0.; 3], direction: -1.0, min: -360.0, max: 360.0, continuous: true };
        kinds.push(ht);
        for k in kinds {
            for v in dirs() {
                let s = k.solve(v).unwrap_or_else(|| panic!("{:?} unreachable {v:?}", k.kind));
                assert!((k.tool_dir(s) - v.normalize()).length() < 1e-6, "{:?} {v:?} {s:?}", k.kind);
                // machine pose: the part's v maps onto the machine tool direction
                let (r, t) = k.machine_pose(s);
                assert!((r * v.normalize() - t).length() < 1e-6, "{:?} pose {v:?}", k.kind);
            }
        }
    }

    #[test]
    fn trunnion_known_angles() {
        let m = MachineConfig::default_trunnion_ac_w();
        let k = &m.kinematics;
        let s = k.solve(DVec3::Z).unwrap();
        assert!(s.primary.abs() < 1e-9 && s.secondary.abs() < 1e-9);
        // tool along +X of the part: table must tilt 90° and C must rotate.
        let s = k.solve(DVec3::X).unwrap();
        assert!((s.primary.abs() - 90.0).abs() < 1e-6, "{s:?}");
        // -Z (bottom) is out of reach for a ±120 / -120..+30 style trunnion only if limits forbid
        let sols = k.solve_all(-DVec3::Z);
        for s in sols {
            assert!(s.primary >= k.primary.min && s.primary <= k.primary.max);
        }
    }
}
