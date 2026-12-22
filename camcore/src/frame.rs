use glam::{DMat3, DVec3};
use serde::{Deserialize, Serialize};

/// Fanuc G68.2 P0 Euler angles (Z-X-Z, intrinsic): rotate I about Z, then J
/// about the new X, then K about the new Z. Degrees.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, Default)]
pub struct EulerZXZ {
    pub i: f64,
    pub j: f64,
    pub k: f64,
}

impl EulerZXZ {
    pub fn new(i: f64, j: f64, k: f64) -> Self {
        Self { i, j, k }
    }

    /// Rotation whose columns are the feature X, Y, Z axes expressed in WCS.
    pub fn to_matrix(self) -> DMat3 {
        DMat3::from_rotation_z(self.i.to_radians())
            * DMat3::from_rotation_x(self.j.to_radians())
            * DMat3::from_rotation_z(self.k.to_radians())
    }

    pub fn from_matrix(r: DMat3) -> Self {
        // r.col(c)[row]
        let m = |row: usize, col: usize| r.col(col)[row];
        let cj = m(2, 2).clamp(-1.0, 1.0);
        let j = cj.acos();
        let sj = j.sin();
        let (i, k) = if sj > 1e-9 {
            (m(0, 2).atan2(-m(1, 2)), m(2, 0).atan2(m(2, 1)))
        } else {
            (m(1, 0).atan2(m(0, 0)), 0.0)
        };
        EulerZXZ { i: clean(i.to_degrees()), j: clean(j.to_degrees()), k: clean(k.to_degrees()) }
    }

    /// Euler angles for a workplane whose tool axis (feature +Z) is `z`, with
    /// K=0 so that the feature X axis lies in the WCS XY plane.
    pub fn from_tool_axis(z: DVec3) -> Self {
        let z = z.normalize();
        let j = z.z.clamp(-1.0, 1.0).acos();
        let i = if j.sin() > 1e-9 { z.x.atan2(-z.y) } else { 0.0 };
        EulerZXZ { i: clean(i.to_degrees()), j: clean(j.to_degrees()), k: 0.0 }
    }
}

fn clean(a: f64) -> f64 {
    let r = (a * 1e6).round() / 1e6;
    if r == 0.0 { 0.0 } else { r } // no -0
}

/// Rigid frame: origin and axes in WCS.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub origin: DVec3,
    pub rot: DMat3,
}

impl Frame {
    pub fn new(origin: DVec3, euler: EulerZXZ) -> Self {
        Frame { origin, rot: euler.to_matrix() }
    }
    pub fn identity() -> Self {
        Frame { origin: DVec3::ZERO, rot: DMat3::IDENTITY }
    }
    pub fn tool_axis(&self) -> DVec3 {
        self.rot.z_axis
    }
    pub fn to_local(&self, p: DVec3) -> DVec3 {
        self.rot.transpose() * (p - self.origin)
    }
    pub fn to_world(&self, p: DVec3) -> DVec3 {
        self.origin + self.rot * p
    }
    pub fn dir_to_local(&self, d: DVec3) -> DVec3 {
        self.rot.transpose() * d
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn euler_roundtrip() {
        for &(i, j, k) in &[(0.0, 90.0, 0.0), (30.0, 45.0, -60.0), (-90.0, 120.0, 10.0), (45.0, 0.0, 0.0), (20.0, 180.0, 0.0)] {
            let e = EulerZXZ::new(i, j, k);
            let m = e.to_matrix();
            let e2 = EulerZXZ::from_matrix(m);
            let m2 = e2.to_matrix();
            assert!((m - m2).abs().to_cols_array().iter().all(|v| *v < 1e-6), "{e:?} -> {e2:?}");
        }
    }

    #[test]
    fn tool_axis_euler() {
        for z in [DVec3::X, -DVec3::X, DVec3::Y, -DVec3::Y, DVec3::Z, DVec3::new(1.0, 1.0, 1.0)] {
            let e = EulerZXZ::from_tool_axis(z);
            let m = e.to_matrix();
            assert!((m.z_axis - z.normalize()).length() < 1e-6, "{z:?} {e:?}");
            assert!(m.x_axis.z.abs() < 1e-9);
        }
        // Classic: tilt to face +X → I=90 J=90 (feature Z = +X)
        let e = EulerZXZ::from_tool_axis(DVec3::X);
        assert!((e.i - 90.0).abs() < 1e-9 && (e.j - 90.0).abs() < 1e-9);
    }
}
