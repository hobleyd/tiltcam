//! Drop-cutter: for every grid point, the lowest tool-tip height at which the
//! cutter touches but does not gouge the mesh (vertex/edge/facet tests).
//! Works in the feature frame, tool pointing down −Z.

use glam::DVec3;
use rayon::prelude::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CutterShape {
    Flat,
    Ball,
}

#[derive(Clone, Copy, Debug)]
pub struct Grid {
    pub x0: f64,
    pub y0: f64,
    pub dx: f64,
    pub nx: usize,
    pub ny: usize,
}

impl Grid {
    pub fn covering(lo_x: f64, lo_y: f64, hi_x: f64, hi_y: f64, dx: f64) -> Grid {
        let nx = (((hi_x - lo_x) / dx).ceil() as usize + 1).max(2);
        let ny = (((hi_y - lo_y) / dx).ceil() as usize + 1).max(2);
        Grid { x0: lo_x, y0: lo_y, dx, nx, ny }
    }
    #[inline]
    pub fn x(&self, i: usize) -> f64 {
        self.x0 + i as f64 * self.dx
    }
    #[inline]
    pub fn y(&self, j: usize) -> f64 {
        self.y0 + j as f64 * self.dx
    }
    #[inline]
    pub fn idx(&self, i: usize, j: usize) -> usize {
        j * self.nx + i
    }
    pub fn len(&self) -> usize {
        self.nx * self.ny
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// Nearest cell for a point, if inside.
    pub fn cell(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let i = ((x - self.x0) / self.dx).round();
        let j = ((y - self.y0) / self.dx).round();
        if i < 0.0 || j < 0.0 || i >= self.nx as f64 || j >= self.ny as f64 {
            None
        } else {
            Some((i as usize, j as usize))
        }
    }
}

/// Tool-tip heights over a grid. `NEG_INFINITY` = nothing below.
#[derive(Clone)]
pub struct HeightMap {
    pub grid: Grid,
    pub z: Vec<f64>,
    /// Triangle that determined each height (u32::MAX = none).
    pub tri: Vec<u32>,
}

impl HeightMap {
    pub fn at(&self, i: usize, j: usize) -> f64 {
        self.z[self.grid.idx(i, j)]
    }

    /// Bilinear-free nearest sample (for linking checks).
    pub fn sample(&self, x: f64, y: f64) -> f64 {
        match self.grid.cell(x, y) {
            Some((i, j)) => self.at(i, j),
            None => f64::NEG_INFINITY,
        }
    }

    /// Surface slope (degrees from horizontal) at each cell from central differences.
    pub fn slope_deg(&self) -> Vec<f64> {
        let g = self.grid;
        let mut out = vec![0.0; g.len()];
        for j in 0..g.ny {
            for i in 0..g.nx {
                let c = self.at(i, j);
                if !c.is_finite() {
                    out[g.idx(i, j)] = 90.0;
                    continue;
                }
                let s = |a: Option<f64>, b: Option<f64>, h: f64| -> f64 {
                    match (a.filter(|v| v.is_finite()), b.filter(|v| v.is_finite())) {
                        (Some(a), Some(b)) => (b - a) / (2.0 * h),
                        (Some(a), None) => (c - a) / h,
                        (None, Some(b)) => (b - c) / h,
                        _ => 0.0,
                    }
                };
                let get = |ii: isize, jj: isize| -> Option<f64> {
                    if ii < 0 || jj < 0 || ii >= g.nx as isize || jj >= g.ny as isize {
                        None
                    } else {
                        Some(self.at(ii as usize, jj as usize))
                    }
                };
                let (ii, jj) = (i as isize, j as isize);
                let gx = s(get(ii - 1, jj), get(ii + 1, jj), g.dx);
                let gy = s(get(ii, jj - 1), get(ii, jj + 1), g.dx);
                out[g.idx(i, j)] = (gx * gx + gy * gy).sqrt().atan().to_degrees();
            }
        }
        out
    }
}

#[inline]
fn inside_2d(t: &[DVec3; 3], x: f64, y: f64) -> bool {
    let d = |a: DVec3, b: DVec3| (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x);
    let d0 = d(t[0], t[1]);
    let d1 = d(t[1], t[2]);
    let d2 = d(t[2], t[0]);
    let eps = 1e-12;
    (d0 >= -eps && d1 >= -eps && d2 >= -eps) || (d0 <= eps && d1 <= eps && d2 <= eps)
}

#[inline]
fn plane_z(t: &[DVec3; 3], n: DVec3, x: f64, y: f64) -> f64 {
    t[0].z - (n.x * (x - t[0].x) + n.y * (y - t[0].y)) / n.z
}

/// Tool-tip height at (x,y) for one triangle (NEG_INFINITY if no contact).
#[inline]
pub fn cl_tri(shape: CutterShape, r: f64, t: &[DVec3; 3], n: DVec3, x: f64, y: f64) -> f64 {
    let mut best = f64::NEG_INFINITY;
    let r2 = r * r;
    match shape {
        CutterShape::Ball => {
            for p in t {
                let d2 = (p.x - x).powi(2) + (p.y - y).powi(2);
                if d2 <= r2 {
                    best = best.max(p.z + (r2 - d2).sqrt() - r);
                }
            }
            if n.z > 1e-9 {
                let cx = x - r * n.x;
                let cy = y - r * n.y;
                if inside_2d(t, cx, cy) {
                    best = best.max(plane_z(t, n, cx, cy) + r * n.z - r);
                }
            }
            for k in 0..3 {
                let a = t[k];
                let b = t[(k + 1) % 3];
                let (ex, ey, ez) = (b.x - a.x, b.y - a.y, b.z - a.z);
                let l2 = ex * ex + ey * ey;
                if l2 < 1e-18 {
                    continue;
                }
                let l = l2.sqrt();
                let (ux, uy) = (ex / l, ey / l);
                let s0 = (x - a.x) * ux + (y - a.y) * uy;
                let d = ((x - a.x) * uy - (y - a.y) * ux).abs();
                if d >= r {
                    continue;
                }
                let rp = (r2 - d * d).sqrt();
                let m = ez / l;
                let sq = (1.0 + m * m).sqrt();
                let s = s0 + rp * m / sq;
                if s < 0.0 || s > l {
                    continue;
                }
                best = best.max(a.z + m * s0 + rp * sq - r);
            }
        }
        CutterShape::Flat => {
            for k in 0..3 {
                let a = t[k];
                let b = t[(k + 1) % 3];
                let (ex, ey) = (b.x - a.x, b.y - a.y);
                let (fx, fy) = (a.x - x, a.y - y);
                let aa = ex * ex + ey * ey;
                let cc = fx * fx + fy * fy - r2;
                if aa < 1e-18 {
                    if cc <= 0.0 {
                        best = best.max(a.z.max(b.z));
                    }
                    continue;
                }
                let bb = 2.0 * (ex * fx + ey * fy);
                let disc = bb * bb - 4.0 * aa * cc;
                if disc < 0.0 {
                    continue;
                }
                let sd = disc.sqrt();
                let t0 = ((-bb - sd) / (2.0 * aa)).max(0.0);
                let t1 = ((-bb + sd) / (2.0 * aa)).min(1.0);
                if t0 > t1 {
                    continue;
                }
                let z0 = a.z + (b.z - a.z) * t0;
                let z1 = a.z + (b.z - a.z) * t1;
                best = best.max(z0.max(z1));
            }
            if n.z > 1e-9 {
                let nxy = (n.x * n.x + n.y * n.y).sqrt();
                let (cx, cy) = if nxy < 1e-12 { (x, y) } else { (x - r * n.x / nxy, y - r * n.y / nxy) };
                if inside_2d(t, cx, cy) {
                    best = best.max(plane_z(t, n, cx, cy));
                }
            }
        }
    }
    best
}

/// Drop the cutter over the whole grid. `tris`/`normals` must be in the frame.
pub fn drop_cutter(tris: &[[DVec3; 3]], normals: &[DVec3], grid: Grid, shape: CutterShape, radius: f64) -> HeightMap {
    let r = radius.max(1e-6);
    // Bucket triangles per row.
    let mut rows: Vec<Vec<u32>> = vec![Vec::new(); grid.ny];
    for (ti, t) in tris.iter().enumerate() {
        let lo = t[0].y.min(t[1].y).min(t[2].y) - r;
        let hi = t[0].y.max(t[1].y).max(t[2].y) + r;
        let j0 = (((lo - grid.y0) / grid.dx).ceil()).max(0.0) as usize;
        let j1f = ((hi - grid.y0) / grid.dx).floor();
        if j1f < 0.0 {
            continue;
        }
        let j1 = (j1f as usize).min(grid.ny - 1);
        for row in rows.iter_mut().take(j1 + 1).skip(j0) {
            row.push(ti as u32);
        }
    }
    // Highest triangles first: a triangle can never lift a cell above its own
    // top vertex, so once a cell is that high the triangle is skipped. Blocks of
    // cells carry their minimum so whole blocks are skipped at once.
    let tmax: Vec<f64> = tris.iter().map(|t| t[0].z.max(t[1].z).max(t[2].z)).collect();
    rows.par_iter_mut().for_each(|r| r.sort_unstable_by(|a, b| tmax[*b as usize].partial_cmp(&tmax[*a as usize]).unwrap()));
    const B: usize = 16;
    let mut z = vec![f64::NEG_INFINITY; grid.len()];
    let mut tri = vec![u32::MAX; grid.len()];
    z.par_chunks_mut(grid.nx)
        .zip(tri.par_chunks_mut(grid.nx))
        .enumerate()
        .for_each(|(j, (zrow, trow))| {
            let y = grid.y(j);
            let nb = grid.nx.div_ceil(B);
            let mut bmin = vec![f64::NEG_INFINITY; nb];
            for &ti in &rows[j] {
                let t = &tris[ti as usize];
                let tz = tmax[ti as usize];
                let n = normals[ti as usize];
                let lo = t[0].x.min(t[1].x).min(t[2].x) - r;
                let hi = t[0].x.max(t[1].x).max(t[2].x) + r;
                let i0 = (((lo - grid.x0) / grid.dx).ceil()).max(0.0) as usize;
                let i1f = ((hi - grid.x0) / grid.dx).floor();
                if i1f < 0.0 || i0 >= grid.nx {
                    continue;
                }
                let i1 = (i1f as usize).min(grid.nx - 1);
                let mut b = i0 / B;
                while b * B <= i1 {
                    let bs = (b * B).max(i0);
                    let be = ((b + 1) * B - 1).min(i1);
                    if bmin[b] < tz {
                        let mut changed = false;
                        for i in bs..=be {
                            if zrow[i] >= tz {
                                continue;
                            }
                            let v = cl_tri(shape, r, t, n, grid.x(i), y);
                            if v > zrow[i] {
                                zrow[i] = v;
                                trow[i] = ti;
                                changed = true;
                            }
                        }
                        if changed {
                            let full_e = ((b + 1) * B).min(grid.nx);
                            bmin[b] = zrow[b * B..full_e].iter().cloned().fold(f64::INFINITY, f64::min);
                        }
                    }
                    b += 1;
                }
            }
        });
    HeightMap { grid, z, tri }
}

/// Exact drop-cutter at arbitrary points (triangles bucketed on a coarse grid).
/// Used to verify / lift toolpaths between heightmap nodes.
pub struct ExactCl<'a> {
    tris: &'a [[DVec3; 3]],
    normals: &'a [DVec3],
    tmax: Vec<f64>,
    shape: CutterShape,
    r: f64,
    cell: f64,
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    buckets: Vec<Vec<u32>>,
}

impl<'a> ExactCl<'a> {
    pub fn new(tris: &'a [[DVec3; 3]], normals: &'a [DVec3], shape: CutterShape, r: f64) -> Self {
        let cell = (0.5 * r).clamp(0.5, 4.0);
        let mut lo = (f64::INFINITY, f64::INFINITY);
        let mut hi = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for t in tris {
            for p in t {
                lo = (lo.0.min(p.x), lo.1.min(p.y));
                hi = (hi.0.max(p.x), hi.1.max(p.y));
            }
        }
        if tris.is_empty() {
            lo = (0.0, 0.0);
            hi = (0.0, 0.0);
        }
        let x0 = lo.0 - r - cell;
        let y0 = lo.1 - r - cell;
        let nx = ((hi.0 + r + cell - x0) / cell) as usize + 1;
        let ny = ((hi.1 + r + cell - y0) / cell) as usize + 1;
        let mut buckets = vec![Vec::new(); nx * ny];
        for (ti, t) in tris.iter().enumerate() {
            let bx0 = t.iter().map(|p| p.x).fold(f64::INFINITY, f64::min) - r;
            let bx1 = t.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max) + r;
            let by0 = t.iter().map(|p| p.y).fold(f64::INFINITY, f64::min) - r;
            let by1 = t.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max) + r;
            let j1 = (((by1 - y0) / cell) as usize).min(ny - 1);
            let i1 = (((bx1 - x0) / cell) as usize).min(nx - 1);
            for j in ((by0 - y0) / cell) as usize..=j1 {
                for i in ((bx0 - x0) / cell) as usize..=i1 {
                    buckets[j * nx + i].push(ti as u32);
                }
            }
        }
        // Highest first, so queries can stop early (a triangle never lifts the
        // cutter above its own top vertex).
        let tmax: Vec<f64> = tris.iter().map(|t| t[0].z.max(t[1].z).max(t[2].z)).collect();
        buckets.par_iter_mut().for_each(|b| b.sort_unstable_by(|a, c| tmax[*c as usize].partial_cmp(&tmax[*a as usize]).unwrap()));
        ExactCl { tris, normals, tmax, shape, r, cell, x0, y0, nx, ny, buckets }
    }

    pub fn cl(&self, x: f64, y: f64) -> f64 {
        let i = ((x - self.x0) / self.cell).floor();
        let j = ((y - self.y0) / self.cell).floor();
        if i < 0.0 || j < 0.0 || i >= self.nx as f64 || j >= self.ny as f64 {
            return f64::NEG_INFINITY;
        }
        let mut best = f64::NEG_INFINITY;
        for &t in &self.buckets[j as usize * self.nx + i as usize] {
            if self.tmax[t as usize] <= best {
                break;
            }
            best = best.max(cl_tri(self.shape, self.r, &self.tris[t as usize], self.normals[t as usize], x, y));
        }
        best
    }
}

/// Max filter over a square window of half-width `rad` cells (separable).
pub fn max_filter(v: &[f64], nx: usize, ny: usize, rad: usize) -> Vec<f64> {
    if rad == 0 {
        return v.to_vec();
    }
    let mut tmp = vec![f64::NEG_INFINITY; v.len()];
    tmp.par_chunks_mut(nx).enumerate().for_each(|(j, row)| {
        let src = &v[j * nx..(j + 1) * nx];
        for (i, o) in row.iter_mut().enumerate() {
            let a = i.saturating_sub(rad);
            let b = (i + rad).min(nx - 1);
            *o = src[a..=b].iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        }
    });
    let mut out = vec![f64::NEG_INFINITY; v.len()];
    out.par_chunks_mut(nx).enumerate().for_each(|(j, row)| {
        let a = j.saturating_sub(rad);
        let b = (j + rad).min(ny - 1);
        for (i, o) in row.iter_mut().enumerate() {
            let mut m = f64::NEG_INFINITY;
            for jj in a..=b {
                m = m.max(tmp[jj * nx + i]);
            }
            *o = m;
        }
    });
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{primitives, Mesh};

    #[test]
    fn box_top_flat_and_ball() {
        let mut t = Vec::new();
        primitives::cuboid(DVec3::new(0., 0., 0.), DVec3::new(10., 10., 5.), &mut t);
        let m = Mesh::from_tris(t);
        let g = Grid::covering(-5.0, -5.0, 15.0, 15.0, 0.5);
        let flat = drop_cutter(&m.tris, &m.normals, g, CutterShape::Flat, 2.0);
        // over the top
        assert!((flat.sample(5.0, 5.0) - 5.0).abs() < 1e-9);
        // tool overlapping the edge by 1mm still sits on top
        assert!((flat.sample(11.0, 5.0) - 5.0).abs() < 1e-9);
        // clear of the box
        assert!(flat.sample(12.5, 5.0) == f64::NEG_INFINITY);
        let ball = drop_cutter(&m.tris, &m.normals, g, CutterShape::Ball, 2.0);
        assert!((ball.sample(5.0, 5.0) - 5.0).abs() < 1e-9);
        // ball centre 1mm past the edge: tip z = 5 + sqrt(4-1) - 2
        let expect = 5.0 + 3f64.sqrt() - 2.0;
        assert!((ball.sample(11.0, 5.0) - expect).abs() < 1e-9, "{}", ball.sample(11.0, 5.0));
    }

    /// The pruned drop-cutter must match brute force exactly.
    #[test]
    fn pruning_matches_brute_force() {
        let m = primitives::heightfield_block(30.0, 20.0, 1.0, |x, y| {
            10.0 + (x * 0.3).sin() * 3.0 + if (x - 15.0).powi(2) + (y - 10.0).powi(2) < 16.0 { -5.0 } else { 0.0 }
        });
        for (shape, r) in [(CutterShape::Flat, 3.0), (CutterShape::Ball, 2.5), (CutterShape::Flat, 0.4)] {
            let g = Grid::covering(-4.0, -4.0, 34.0, 24.0, 0.37);
            let hm = drop_cutter(&m.tris, &m.normals, g, shape, r);
            for j in 0..g.ny {
                for i in 0..g.nx {
                    let mut best = f64::NEG_INFINITY;
                    for (t, n) in m.tris.iter().zip(&m.normals) {
                        best = best.max(cl_tri(shape, r, t, *n, g.x(i), g.y(j)));
                    }
                    let got = hm.at(i, j);
                    assert!(got == best || (got - best).abs() < 1e-12, "{shape:?} ({i},{j}) {got} vs {best}");
                }
            }
        }
    }

    #[test]
    fn exact_matches_brute_force() {
        let m = primitives::heightfield_block(30.0, 20.0, 1.0, |x, y| 10.0 + (x * 0.3).sin() * 3.0 + (y * 0.2).cos());
        for (shape, r) in [(CutterShape::Flat, 3.0), (CutterShape::Ball, 2.5)] {
            let ex = ExactCl::new(&m.tris, &m.normals, shape, r);
            for k in 0..2000 {
                let x = -3.0 + (k as f64 * 0.6180339).fract() * 36.0;
                let y = -3.0 + (k as f64 * 0.4142135).fract() * 26.0;
                let brute = m.tris.iter().zip(&m.normals).map(|(t, n)| cl_tri(shape, r, t, *n, x, y)).fold(f64::NEG_INFINITY, f64::max);
                assert_eq!(ex.cl(x, y), brute, "{shape:?} at ({x},{y})");
            }
        }
    }

    #[test]
    fn sloped_facet_ball() {
        // plane z = x (45°), ball r=1: tip height at x is x + sqrt(2) - 1
        let t = vec![[DVec3::new(-10., -10., -10.), DVec3::new(10., -10., 10.), DVec3::new(10., 10., 10.)], [
            DVec3::new(-10., -10., -10.),
            DVec3::new(10., 10., 10.),
            DVec3::new(-10., 10., -10.),
        ]];
        let m = Mesh::from_tris(t);
        let g = Grid::covering(-2.0, -2.0, 2.0, 2.0, 0.5);
        let b = drop_cutter(&m.tris, &m.normals, g, CutterShape::Ball, 1.0);
        let z = b.sample(0.0, 0.0);
        assert!((z - (2f64.sqrt() - 1.0)).abs() < 1e-9, "{z}");
        let f = drop_cutter(&m.tris, &m.normals, g, CutterShape::Flat, 1.0);
        assert!((f.sample(0.0, 0.0) - 1.0).abs() < 1e-9);
    }
}
