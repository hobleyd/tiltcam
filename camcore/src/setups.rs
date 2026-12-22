//! Automatic tilted-workplane selection and face → setup assignment.

use crate::bvh::Bvh;
use crate::kinematics::RotarySolution;
use crate::machine::Kinematics;
use crate::mesh::Mesh;
use glam::DVec3;
use rayon::prelude::*;

#[derive(Clone, Debug)]
pub struct AutoSetupParams {
    /// A face is machinable from a direction if the angle between its normal
    /// and the tool axis is at most this (degrees).
    pub access_angle_deg: f64,
    /// Never tilt further than this from WCS +Z (e.g. to keep away from the fixture).
    pub max_tilt_deg: f64,
    pub max_setups: usize,
    /// Stop adding setups when the next one would add less than this fraction of area.
    pub min_gain: f64,
}

impl Default for AutoSetupParams {
    fn default() -> Self {
        AutoSetupParams { access_angle_deg: 80.0, max_tilt_deg: 100.0, max_setups: 6, min_gain: 0.01 }
    }
}

#[derive(Clone, Debug)]
pub struct AutoSetup {
    pub tool_axis: DVec3,
    pub solution: RotarySolution,
    /// Fraction of total surface area this setup newly covers.
    pub gain: f64,
}

/// Faces visible (unoccluded, within access angle) from direction `d`.
pub fn accessible(mesh: &Mesh, bvh: &Bvh, d: DVec3, access_angle_deg: f64) -> Vec<bool> {
    let cosmax = access_angle_deg.to_radians().cos();
    let (lo, hi) = mesh.bbox();
    let eps = (hi - lo).length() * 1e-6 + 1e-6;
    (0..mesh.tris.len())
        .into_par_iter()
        .map(|i| {
            let n = mesh.normals[i];
            if n.dot(d) < cosmax - 1e-9 {
                return false;
            }
            // Test a few points on the face; accessible if most are unoccluded.
            let t = &mesh.tris[i];
            let c = mesh.centroid(i);
            let samples = [c, (c * 2.0 + t[0]) / 3.0, (c * 2.0 + t[1]) / 3.0, (c * 2.0 + t[2]) / 3.0];
            let free = samples.iter().filter(|p| !bvh.any(**p + n * eps + d * eps, d, f64::INFINITY)).count();
            free >= 3
        })
        .collect()
}

fn candidate_dirs(mesh: &Mesh) -> Vec<DVec3> {
    let total = mesh.total_area();
    let mut order: Vec<usize> = (0..mesh.tris.len()).collect();
    order.sort_by(|a, b| mesh.areas[*b].partial_cmp(&mesh.areas[*a]).unwrap());
    let cos_tol = 4f64.to_radians().cos();
    let mut clusters: Vec<(DVec3, f64)> = Vec::new(); // (area-weighted normal sum, area)
    for i in order {
        let n = mesh.normals[i];
        let a = mesh.areas[i];
        if let Some(c) = clusters.iter_mut().find(|c| c.0.normalize().dot(n) >= cos_tol) {
            c.0 += n * a;
            c.1 += a;
        } else if clusters.len() < 4000 {
            clusters.push((n * a, a));
        }
    }
    let mut dirs = vec![DVec3::Z, DVec3::X, -DVec3::X, DVec3::Y, -DVec3::Y];
    let mut sig: Vec<(DVec3, f64)> = clusters
        .into_iter()
        .filter(|c| c.1 >= total * 0.003)
        .map(|c| (snap(c.0.normalize()), c.1))
        .collect();
    sig.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap());
    for (d, _) in sig {
        if !dirs.iter().any(|e| e.dot(d) > 0.9995) {
            dirs.push(d);
        }
    }
    dirs
}

/// Snap nearly-principal directions exactly (cleaner Euler angles).
fn snap(d: DVec3) -> DVec3 {
    let mut v = d;
    for k in 0..3 {
        if v[k].abs() < 1e-4 {
            v[k] = 0.0;
        }
    }
    v.normalize()
}

/// Greedy set-cover over candidate directions, weighted by area.
pub fn auto_setups(mesh: &Mesh, bvh: &Bvh, kin: &Kinematics, p: &AutoSetupParams) -> Vec<AutoSetup> {
    let total = mesh.total_area();
    let max_tilt_cos = p.max_tilt_deg.to_radians().cos();
    let cands: Vec<(DVec3, RotarySolution, Vec<bool>)> = candidate_dirs(mesh)
        .into_iter()
        .filter(|d| d.z >= max_tilt_cos - 1e-9)
        .filter_map(|d| kin.solve(d).map(|s| (d, s)))
        .map(|(d, s)| {
            let acc = accessible(mesh, bvh, d, p.access_angle_deg);
            (d, s, acc)
        })
        .collect();
    let mut covered = vec![false; mesh.tris.len()];
    let mut out = Vec::new();
    let mut used = vec![false; cands.len()];
    while out.len() < p.max_setups {
        let gains: Vec<f64> = cands
            .iter()
            .enumerate()
            .map(|(ci, (_, _, acc))| {
                if used[ci] {
                    return 0.0;
                }
                (0..covered.len()).filter(|&i| acc[i] && !covered[i]).map(|i| mesh.areas[i]).sum()
            })
            .collect();
        let top = gains.iter().cloned().fold(0.0, f64::max);
        // Machinist-friendly preference: TOP (+Z) first when it is worth half
        // of the best candidate; afterwards principal directions win when within
        // 80% of the best. Otherwise take the largest gain.
        let principal = |d: DVec3| d.abs().max_element() > 0.9999;
        let pick = if out.is_empty() && cands.first().is_some_and(|c| c.0.z > 0.9999) && gains[0] >= 0.5 * top && gains[0] > 0.0 {
            Some(0)
        } else {
            let bi = (0..cands.len()).filter(|&i| principal(cands[i].0) && gains[i] >= 0.8 * top && gains[i] > 0.0).max_by(|a, b| gains[*a].partial_cmp(&gains[*b]).unwrap());
            bi.or_else(|| (0..cands.len()).filter(|&i| gains[i] > 0.0).max_by(|a, b| gains[*a].partial_cmp(&gains[*b]).unwrap()))
        };
        let best = pick.map(|ci| (ci, gains[ci]));
        let Some((ci, gain)) = best else { break };
        if gain / total < p.min_gain {
            break;
        }
        used[ci] = true;
        for (c, a) in covered.iter_mut().zip(&cands[ci].2) {
            *c |= *a;
        }
        out.push(AutoSetup { tool_axis: cands[ci].0, solution: cands[ci].1, gain: gain / total });
    }
    out
}

/// For every face, the index of the setup that machines it (the most
/// face-on accessible direction), or None.
/// The face(s) the part sits on: facing down, on the lowest plane.
pub fn is_fixture_face(mesh: &Mesh, i: usize, zmin: f64) -> bool {
    let t = &mesh.tris[i];
    mesh.normals[i].z < -0.999 && t.iter().all(|p| (p.z - zmin).abs() < 1e-3)
}

pub fn assign_faces(mesh: &Mesh, bvh: &Bvh, axes: &[DVec3], access_angle_deg: f64) -> Vec<Option<usize>> {
    let acc: Vec<Vec<bool>> = axes.iter().map(|d| accessible(mesh, bvh, *d, access_angle_deg)).collect();
    let zmin = mesh.bbox().0.z;
    (0..mesh.tris.len())
        .map(|i| {
            if is_fixture_face(mesh, i, zmin) {
                return None;
            }
            let mut best: Option<(usize, f64)> = None;
            for (s, d) in axes.iter().enumerate() {
                if acc[s][i] {
                    let score = mesh.normals[i].dot(*d) + if s == 0 { 1e-6 } else { 0.0 };
                    if best.is_none_or(|b| score > b.1 + 1e-9) {
                        best = Some((s, score));
                    }
                }
            }
            best.map(|b| b.0)
        })
        .collect()
}
