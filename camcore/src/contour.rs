//! Marching squares: iso-lines of a grid field, joined into polylines.

use crate::heightmap::Grid;
use glam::DVec2;
use std::collections::HashMap;

#[derive(Clone, Debug)]
pub struct Polyline {
    pub pts: Vec<DVec2>,
    pub closed: bool,
}

/// Iso-lines where `f` crosses `level`. Non-finite values count as -1e30.
/// Each polyline keeps the "above" region on its left (CCW around islands).
pub fn contours(f: &[f64], g: Grid, level: f64) -> Vec<Polyline> {
    contours_refined(f, g, level, None)
}

/// Like [`contours`], but each crossing between a node above the level and a
/// node below it is located by `refine(above_pos, below_pos)` (e.g. bisection
/// against an exact function) instead of linear interpolation.
pub fn contours_refined(f: &[f64], g: Grid, level: f64, refine: Option<&(dyn Fn(DVec2, DVec2) -> DVec2 + Sync)>) -> Vec<Polyline> {
    let val = |i: usize, j: usize| {
        let v = f[g.idx(i, j)];
        if v.is_finite() { v } else { -1e30 }
    };
    // Edge ids: horizontal edge from (i,j)-(i+1,j): 2*(j*nx+i); vertical (i,j)-(i,j+1): 2*(j*nx+i)+1
    let hid = |i: usize, j: usize| 2 * (j * g.nx + i);
    let vid = |i: usize, j: usize| 2 * (j * g.nx + i) + 1;
    let interp = |i0: usize, j0: usize, i1: usize, j1: usize| -> DVec2 {
        let a = val(i0, j0);
        let b = val(i1, j1);
        if let Some(rf) = refine {
            let pa = DVec2::new(g.x(i0), g.y(j0));
            let pb = DVec2::new(g.x(i1), g.y(j1));
            return if a > level { rf(pa, pb) } else { rf(pb, pa) };
        }
        let mut t = if (b - a).abs() < 1e-300 { 0.5 } else { (level - a) / (b - a) };
        t = t.clamp(0.0, 1.0);
        DVec2::new(
            g.x(i0) + (g.x(i1) - g.x(i0)) * t,
            g.y(j0) + (g.y(j1) - g.y(j0)) * t,
        )
    };
    let mut pos: HashMap<usize, DVec2> = HashMap::new();
    let mut next: HashMap<usize, usize> = HashMap::new(); // directed segment from->to (edge ids)
    for j in 0..g.ny - 1 {
        for i in 0..g.nx - 1 {
            // corners: 0=(i,j) 1=(i+1,j) 2=(i+1,j+1) 3=(i,j+1)
            let c = [val(i, j), val(i + 1, j), val(i + 1, j + 1), val(i, j + 1)];
            let mut code = 0;
            for (k, v) in c.iter().enumerate() {
                if *v > level {
                    code |= 1 << k;
                }
            }
            if code == 0 || code == 15 {
                continue;
            }
            // edges: e0 bottom (0-1), e1 right (1-2), e2 top (3-2), e3 left (0-3)
            let e = [hid(i, j), vid(i + 1, j), hid(i, j + 1), vid(i, j)];
            let ep = |k: usize| match k {
                0 => interp(i, j, i + 1, j),
                1 => interp(i + 1, j, i + 1, j + 1),
                2 => interp(i, j + 1, i + 1, j + 1),
                _ => interp(i, j, i, j + 1),
            };
            // Segments oriented with "above" on the left.
            let segs: &[(usize, usize)] = match code {
                1 => &[(3, 0)],
                2 => &[(0, 1)],
                3 => &[(3, 1)],
                4 => &[(1, 2)],
                5 => {
                    let centre = (c[0] + c[1] + c[2] + c[3]) / 4.0;
                    if centre > level { &[(3, 2), (1, 0)] } else { &[(3, 0), (1, 2)] }
                }
                6 => &[(0, 2)],
                7 => &[(3, 2)],
                8 => &[(2, 3)],
                9 => &[(2, 0)],
                10 => {
                    let centre = (c[0] + c[1] + c[2] + c[3]) / 4.0;
                    if centre > level { &[(0, 3), (2, 1)] } else { &[(0, 1), (2, 3)] }
                }
                11 => &[(2, 1)],
                12 => &[(1, 3)],
                13 => &[(1, 0)],
                14 => &[(0, 3)],
                _ => &[],
            };
            for &(a, b) in segs {
                pos.entry(e[a]).or_insert_with(|| ep(a));
                pos.entry(e[b]).or_insert_with(|| ep(b));
                next.insert(e[a], e[b]);
            }
        }
    }
    // Chain segments. Start from heads (no predecessor) first, then loops.
    let mut has_pred: HashMap<usize, bool> = HashMap::new();
    for v in next.values() {
        has_pred.insert(*v, true);
    }
    let mut out = Vec::new();
    let mut starts: Vec<usize> = next.keys().filter(|k| !has_pred.contains_key(k)).cloned().collect();
    starts.sort_unstable();
    let mut rest: Vec<usize> = next.keys().cloned().collect();
    rest.sort_unstable();
    for (open, list) in [(true, starts), (false, rest)] {
        for s in list {
            if !next.contains_key(&s) {
                continue;
            }
            let mut pts = vec![pos[&s]];
            let mut cur = s;
            let mut closed = false;
            while let Some(n) = next.remove(&cur) {
                pts.push(pos[&n]);
                cur = n;
                if n == s {
                    closed = true;
                    break;
                }
            }
            if pts.len() >= 2 {
                out.push(Polyline { pts, closed: closed || (!open && cur == s) });
            }
        }
    }
    out
}

/// Douglas–Peucker simplification of a 3D polyline.
pub fn simplify3(pts: &[glam::DVec3], tol: f64) -> Vec<glam::DVec3> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let mut keep = vec![false; pts.len()];
    keep[0] = true;
    *keep.last_mut().unwrap() = true;
    let mut stack = vec![(0usize, pts.len() - 1)];
    while let Some((a, b)) = stack.pop() {
        if b <= a + 1 {
            continue;
        }
        let (pa, pb) = (pts[a], pts[b]);
        let d = pb - pa;
        let l2 = d.length_squared();
        let mut worst = 0.0;
        let mut wi = a;
        for (k, p) in pts.iter().enumerate().take(b).skip(a + 1) {
            let dist = if l2 < 1e-24 {
                (*p - pa).length()
            } else {
                let t = ((*p - pa).dot(d) / l2).clamp(0.0, 1.0);
                (*p - (pa + d * t)).length()
            };
            if dist > worst {
                worst = dist;
                wi = k;
            }
        }
        if worst > tol {
            keep[wi] = true;
            stack.push((a, wi));
            stack.push((wi, b));
        }
    }
    pts.iter().zip(keep).filter(|(_, k)| *k).map(|(p, _)| *p).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn circle_contour_closed() {
        let g = Grid::covering(-5.0, -5.0, 5.0, 5.0, 0.1);
        let mut f = vec![0.0; g.len()];
        for j in 0..g.ny {
            for i in 0..g.nx {
                f[g.idx(i, j)] = -(g.x(i).powi(2) + g.y(j).powi(2)).sqrt();
            }
        }
        let c = contours(&f, g, -3.0);
        assert_eq!(c.len(), 1);
        assert!(c[0].closed);
        for p in &c[0].pts {
            assert!((p.length() - 3.0).abs() < 0.02);
        }
    }
}
