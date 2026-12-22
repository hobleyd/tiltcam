//! Machining operations, all computed in the feature (tilted-plane) frame with
//! the tool pointing along −Z: 3-axis strategies run inside a 3+2 setup.

// Negated float comparisons are deliberate: NaN / -inf cells must fall on the safe side.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use crate::contour::{contours, contours_refined, simplify3};
use crate::frame::Frame;
use crate::heightmap::{drop_cutter, max_filter, CutterShape, ExactCl, Grid, HeightMap};
use crate::stock::VoxelStock;
use crate::toolpath::{Hole, PathBuilder, Toolpath};
use glam::{DVec2, DVec3};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolKind {
    FlatEndMill,
    BallEndMill,
    Drill,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Tool {
    pub number: u32,
    pub name: String,
    pub kind: ToolKind,
    pub diameter: f64,
    #[serde(default = "d_flute")]
    pub flute_length: f64,
    /// Tip to holder face. Together with `holder_diameter` the holder is
    /// modelled as an infinitely long cylinder above this height.
    #[serde(default = "d_stickout")]
    pub stickout: f64,
    /// 0 disables the holder collision model.
    #[serde(default)]
    pub holder_diameter: f64,
    /// Gauge length (travel check only).
    #[serde(default = "d_len")]
    pub length: f64,
    pub rpm: f64,
    /// Cutting feed, mm/min.
    pub feed: f64,
    /// Plunge / drilling feed, mm/min.
    pub plunge_feed: f64,
}

fn d_flute() -> f64 {
    25.0
}
fn d_stickout() -> f64 {
    40.0
}
fn d_len() -> f64 {
    100.0
}

impl Tool {
    pub fn shape(&self) -> CutterShape {
        match self.kind {
            ToolKind::BallEndMill => CutterShape::Ball,
            _ => CutterShape::Flat,
        }
    }
    pub fn kind_label(&self) -> &'static str {
        match self.kind {
            ToolKind::FlatEndMill => "FLAT ENDMILL",
            ToolKind::BallEndMill => "BALL ENDMILL",
            ToolKind::Drill => "DRILL",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OpKind {
    /// Clear stock above the highest point of the part in this plane.
    Face,
    /// Z-level adaptive-free pocketing of remaining stock (zig-zag + wall contour).
    Rough,
    /// Parallel finishing following the surface.
    RasterFinish,
    /// Constant-Z finishing for steep walls.
    WaterlineFinish,
    /// Detect holes aligned with the tool axis and drill them (G81/G83).
    Drill,
}

impl OpKind {
    pub const ALL: [OpKind; 5] = [OpKind::Face, OpKind::Rough, OpKind::RasterFinish, OpKind::WaterlineFinish, OpKind::Drill];
    pub fn label(&self) -> &'static str {
        match self {
            OpKind::Face => "Face",
            OpKind::Rough => "Rough (Z-level)",
            OpKind::RasterFinish => "Raster finish",
            OpKind::WaterlineFinish => "Waterline finish",
            OpKind::Drill => "Drill holes",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RasterDir {
    X,
    Y,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Operation {
    pub name: String,
    pub kind: OpKind,
    #[serde(default = "yes")]
    pub enabled: bool,
    /// Tool number (T-word).
    pub tool: u32,
    #[serde(default = "d_stepdown")]
    pub stepdown: f64,
    /// Stepover in mm.
    #[serde(default = "d_stepover")]
    pub stepover: f64,
    /// Stock to leave on the surface.
    #[serde(default)]
    pub allowance: f64,
    #[serde(default = "d_dir")]
    pub direction: RasterDir,
    /// Finishing slope window (degrees from the plane): raster typically
    /// 0..60, waterline 50..90.
    #[serde(default)]
    pub min_slope: f64,
    #[serde(default = "d_maxslope")]
    pub max_slope: f64,
    /// Lowest Z (feature frame) to machine. None = automatic.
    #[serde(default)]
    pub floor: Option<f64>,
    /// Highest Z to start from. None = top of remaining stock.
    #[serde(default)]
    pub top: Option<f64>,
    /// Only machine surfaces assigned to this setup (avoids re-cutting
    /// surfaces another setup reaches better).
    #[serde(default = "yes")]
    pub restrict_to_setup: bool,
    /// Rapid clearance above stock.
    #[serde(default = "d_clear")]
    pub clearance: f64,
    /// Drill peck depth (0 = no peck, G81).
    #[serde(default)]
    pub peck: f64,
    /// Drill holes whose diameter is within this of the tool diameter.
    #[serde(default = "d_holetol")]
    pub hole_tolerance: f64,
    #[serde(default = "yes")]
    pub coolant: bool,
}

fn yes() -> bool {
    true
}
fn d_stepdown() -> f64 {
    2.0
}
fn d_stepover() -> f64 {
    4.0
}
fn d_dir() -> RasterDir {
    RasterDir::X
}
fn d_maxslope() -> f64 {
    90.0
}
fn d_clear() -> f64 {
    5.0
}
fn d_holetol() -> f64 {
    0.3
}

impl Operation {
    pub fn new(kind: OpKind, tool: &Tool) -> Self {
        let d = tool.diameter;
        let mut op = Operation {
            name: kind.label().to_string(),
            kind,
            enabled: true,
            tool: tool.number,
            stepdown: (d * 0.25).max(0.5),
            stepover: d * 0.45,
            allowance: 0.0,
            direction: RasterDir::X,
            min_slope: 0.0,
            max_slope: 90.0,
            floor: None,
            top: None,
            restrict_to_setup: true,
            clearance: 5.0,
            peck: 0.0,
            hole_tolerance: 0.3,
            coolant: true,
        };
        match kind {
            OpKind::Face => {
                op.stepdown = 1.0;
                op.stepover = d * 0.6;
            }
            OpKind::Rough => op.allowance = 0.3,
            OpKind::RasterFinish => {
                op.stepover = (d * 0.08).max(0.1);
                op.max_slope = 60.0;
            }
            OpKind::WaterlineFinish => {
                op.stepdown = (d * 0.08).max(0.1);
                op.min_slope = 50.0;
            }
            OpKind::Drill => op.peck = d,
        }
        op
    }
}

/// Everything an operation needs about its setup.
pub struct OpContext<'a> {
    pub frame: Frame,
    /// CL maps shared between operations of this setup (same tool/allowance/grid).
    pub cl_cache: std::sync::Mutex<std::collections::HashMap<(u32, u64, bool), std::sync::Arc<HeightMap>>>,
    /// Mesh in the feature frame: the part's triangles first, then fixture
    /// triangles (collision only).
    pub tris: &'a [[DVec3; 3]],
    pub normals: &'a [DVec3],
    /// Number of part triangles at the start of `tris`.
    pub n_part: usize,
    /// Per triangle: assigned to this setup?
    pub assigned: &'a [bool],
    /// Stock box corners in WCS (for grid extents).
    pub stock_lo: DVec3,
    pub stock_hi: DVec3,
    pub resolution: f64,
}

impl OpContext<'_> {
    fn part_local_bounds(&self) -> (DVec3, DVec3) {
        let mut lo = DVec3::splat(f64::INFINITY);
        let mut hi = DVec3::splat(f64::NEG_INFINITY);
        for t in &self.tris[..self.n_part] {
            for p in t {
                lo = lo.min(*p);
                hi = hi.max(*p);
            }
        }
        (lo, hi)
    }

    fn stock_local_bounds(&self) -> (DVec3, DVec3) {
        let mut lo = DVec3::splat(f64::INFINITY);
        let mut hi = DVec3::splat(f64::NEG_INFINITY);
        for k in 0..8 {
            let c = DVec3::new(
                if k & 1 == 0 { self.stock_lo.x } else { self.stock_hi.x },
                if k & 2 == 0 { self.stock_lo.y } else { self.stock_hi.y },
                if k & 4 == 0 { self.stock_lo.z } else { self.stock_hi.z },
            );
            let l = self.frame.to_local(c);
            lo = lo.min(l);
            hi = hi.max(l);
        }
        (lo, hi)
    }

    fn grid(&self, r: f64, with_stock: bool) -> Grid {
        let (mut lo, mut hi) = self.part_local_bounds();
        if with_stock {
            let (sl, sh) = self.stock_local_bounds();
            lo = lo.min(sl);
            hi = hi.max(sh);
        }
        let m = r + 2.0 * self.resolution;
        Grid::covering(lo.x - m, lo.y - m, hi.x + m, hi.y + m, self.resolution)
    }

    /// Default floor: lowest point of this setup's surfaces, else part bottom.
    pub fn default_floor(&self) -> f64 {
        let mut z = f64::INFINITY;
        for (t, a) in self.tris[..self.n_part].iter().zip(self.assigned) {
            if *a {
                z = z.min(t[0].z.min(t[1].z).min(t[2].z));
            }
        }
        if z.is_finite() { z } else { self.part_local_bounds().0.z }
    }

    pub fn part_top(&self) -> f64 {
        self.part_local_bounds().1.z
    }

    /// CL map for a tool with allowance and holder clearance (cached).
    fn cl_map(&self, tool: &Tool, allowance: f64, with_stock: bool) -> std::sync::Arc<HeightMap> {
        let key = (tool.number, allowance.to_bits(), with_stock);
        if let Some(h) = self.cl_cache.lock().unwrap().get(&key) {
            return h.clone();
        }
        let grid = self.grid(tool.diameter * 0.5, with_stock);
        let r = tool.diameter * 0.5;
        let mut hm = drop_cutter(self.tris, self.normals, grid, tool.shape(), r + allowance);
        if allowance != 0.0 {
            for z in hm.z.iter_mut().filter(|z| z.is_finite()) {
                *z += allowance;
            }
        }
        if tool.holder_diameter > tool.diameter && tool.stickout > 0.0 {
            // Holder as a cylinder, computed on a coarser grid. Each fine cell uses
            // the nearest coarse node with the radius padded by the node spacing,
            // which is conservative (the padded disk contains the true one).
            let rh = tool.holder_diameter * 0.5 + allowance;
            let dxh = grid.dx.max(rh / 12.0);
            let gh = Grid::covering(grid.x0, grid.y0, grid.x(grid.nx - 1), grid.y(grid.ny - 1), dxh);
            let h = drop_cutter(self.tris, self.normals, gh, CutterShape::Flat, rh + dxh * 0.71);
            for j in 0..grid.ny {
                for i in 0..grid.nx {
                    let hz = h.sample(grid.x(i), grid.y(j));
                    let k = grid.idx(i, j);
                    let need = hz - tool.stickout;
                    if need > hm.z[k] {
                        hm.z[k] = need;
                    }
                }
            }
        }
        let hm = std::sync::Arc::new(hm);
        self.cl_cache.lock().unwrap().insert(key, hm.clone());
        hm
    }
}

pub struct OpOutput {
    pub toolpath: Toolpath,
    pub warnings: Vec<String>,
}

/// Horizontal tolerance for tangent contact (the shank touching a wall it
/// runs along). Exact checks use a cutter this much smaller.
pub const TANGENT_TOL: f64 = 0.01;

/// Bisect between a point where the cutter can't reach `z` (`above`) and one
/// where it can (`below`); returns a point on the safe side within 0.1 µm.
fn bisect_wall(ex: &ExactCl, z: f64, above: DVec2, below: DVec2) -> DVec2 {
    let ok = |p: DVec2| !(ex.cl(p.x, p.y) > z + 1e-9);
    if ok(above) || !ok(below) {
        return below; // grid and exact disagree (holder, quantisation): keep the grid's safe node
    }
    let (mut hi, mut lo) = (above, below);
    for _ in 0..24 {
        let m = (hi + lo) * 0.5;
        if ok(m) {
            lo = m;
        } else {
            hi = m;
        }
        if (hi - lo).length() < 1e-4 {
            break;
        }
    }
    lo
}

/// Adaptive refinement of one lifted segment: subdivide while any quarter
/// point dips below the exact contact height; at sub-micron length (a cliff in
/// the contact height, e.g. the shank passing over an edge) step over it —
/// rise first / descend last.
fn refine_seg(ex: &ExactCl, allow: f64, a: DVec3, b: DVec3, depth: u32, out: &mut Vec<DVec3>) {
    let need = |t: f64| {
        let p = a.lerp(b, t);
        let c = ex.cl(p.x, p.y) + allow;
        (c > p.z + 1e-4, c)
    };
    let (bad_q1, c1) = need(0.25);
    let (bad_m, cm) = need(0.5);
    let (bad_q3, c3) = need(0.75);
    if !(bad_q1 || bad_m || bad_q3) {
        return;
    }
    if depth == 0 || (b - a).truncate().length() < 1e-3 {
        let zt = a.z.max(b.z).max(c1).max(cm).max(c3);
        if a.z < zt {
            out.push(DVec3::new(a.x, a.y, zt));
        }
        if b.z < zt {
            out.push(DVec3::new(b.x, b.y, zt));
        }
        return;
    }
    let m = a.lerp(b, 0.5);
    let m = DVec3::new(m.x, m.y, m.z.max(cm));
    refine_seg(ex, allow, a, m, depth - 1, out);
    out.push(m);
    refine_seg(ex, allow, m, b, depth - 1, out);
}

/// Densify a path and lift it so the cutter never goes below the exact contact
/// height (+ allowance), with adaptive refinement, then re-simplify.
/// Guarantees no gouge between grid nodes (within the tangent tolerance).
fn lift_path(ex: &ExactCl, allowance: f64, pts: &[DVec3], step: f64, tol: f64) -> Vec<DVec3> {
    let mut dense = Vec::with_capacity(pts.len() * 2);
    for w in pts.windows(2) {
        let (a, b) = (w[0], w[1]);
        let n = (((b - a).truncate().length() / step).ceil() as usize).max(1);
        for k in 0..n {
            dense.push(a.lerp(b, k as f64 / n as f64));
        }
    }
    if let Some(l) = pts.last() {
        dense.push(*l);
    }
    for p in &mut dense {
        let c = ex.cl(p.x, p.y);
        if c.is_finite() && c + allowance > p.z {
            p.z = c + allowance;
        }
    }
    let mut out = Vec::with_capacity(dense.len());
    for (k, p) in dense.iter().enumerate() {
        if k > 0 {
            refine_seg(ex, allowance, dense[k - 1], *p, 12, &mut out);
        }
        out.push(*p);
    }
    let s = simplify3(&out, tol);
    // Simplification may cut a lifted corner by up to `tol`: bias upward.
    s.into_iter().map(|p| DVec3::new(p.x, p.y, p.z + if pts.len() > 1 { tol } else { 0.0 })).collect()
}

fn polyline_len(p: &[DVec3]) -> f64 {
    p.windows(2).map(|w| (w[1] - w[0]).length()).sum()
}

fn dist2(a: DVec3, b: DVec3) -> f64 {
    DVec2::new(a.x - b.x, a.y - b.y).length()
}

/// Order segments greedily by nearest start/end (allowing reversal).
fn order_segments(mut segs: Vec<Vec<DVec3>>, start: Option<DVec3>) -> Vec<Vec<DVec3>> {
    let mut out = Vec::with_capacity(segs.len());
    let mut cur = start;
    while !segs.is_empty() {
        let (mut bi, mut brev, mut bd) = (0, false, f64::INFINITY);
        if let Some(c) = cur {
            for (i, s) in segs.iter().enumerate() {
                let d0 = (s[0] - c).length_squared();
                let d1 = (s[s.len() - 1] - c).length_squared();
                if d0 < bd {
                    (bi, brev, bd) = (i, false, d0);
                }
                if d1 < bd {
                    (bi, brev, bd) = (i, true, d1);
                }
            }
        }
        let mut s = segs.swap_remove(bi);
        if brev {
            s.reverse();
        }
        cur = s.last().cloned();
        out.push(s);
    }
    out
}

/// Runs of `mask` along rows (or columns) every `step` cells.
fn raster_runs(g: Grid, step: usize, dir: RasterDir, mask: impl Fn(usize, usize) -> bool) -> Vec<Vec<(usize, usize)>> {
    let mut runs = Vec::new();
    let (outer, inner) = match dir {
        RasterDir::X => (g.ny, g.nx),
        RasterDir::Y => (g.nx, g.ny),
    };
    let cell = |o: usize, k: usize| match dir {
        RasterDir::X => (k, o),
        RasterDir::Y => (o, k),
    };
    let first = (outer % step) / 2;
    for (row_n, o) in (first..outer).step_by(step).enumerate() {
        let mut row_runs = Vec::new();
        let mut cur: Vec<(usize, usize)> = Vec::new();
        for k in 0..inner {
            let (i, j) = cell(o, k);
            if mask(i, j) {
                cur.push((i, j));
            } else if !cur.is_empty() {
                row_runs.push(std::mem::take(&mut cur));
            }
        }
        if !cur.is_empty() {
            row_runs.push(cur);
        }
        if row_n % 2 == 1 {
            row_runs.reverse();
            for r in &mut row_runs {
                r.reverse();
            }
        }
        runs.extend(row_runs);
    }
    runs
}

/// Split contour polylines into pieces where `keep` holds; lift to `z`.
fn masked_polylines(lines: Vec<crate::contour::Polyline>, z: f64, keep: impl Fn(f64, f64) -> bool, reverse: bool) -> Vec<Vec<DVec3>> {
    let mut out = Vec::new();
    for pl in lines {
        let mut pts = pl.pts;
        if reverse {
            pts.reverse();
        }
        // For closed loops, rotate so we start at a gap (if any).
        if pl.closed
            && let Some(gap) = pts.iter().position(|p| !keep(p.x, p.y)) {
                pts.rotate_left(gap);
                pts.push(pts[0]);
            }
        let mut cur: Vec<DVec3> = Vec::new();
        for p in pts {
            if keep(p.x, p.y) {
                cur.push(DVec3::new(p.x, p.y, z));
            } else if cur.len() >= 2 {
                out.push(std::mem::take(&mut cur));
            } else {
                cur.clear();
            }
        }
        if cur.len() >= 2 {
            out.push(cur);
        }
    }
    out
}

/// Z-level clearing of the remaining stock down to `floor` (used by Face and Rough).
fn clear_levels(
    ctx: &OpContext,
    op: &Operation,
    tool: &Tool,
    stock: &mut VoxelStock,
    floor: f64,
    contour_walls: bool,
) -> OpOutput {
    let mut warnings = Vec::new();
    let r = tool.diameter * 0.5;
    let cl = ctx.cl_map(tool, op.allowance, true);
    let g = cl.grid;
    let mut stock_top = stock.top_in_frame(&ctx.frame, g);
    // Rest material: once earlier operations have cut, the voxel stock is a
    // conservative over-estimate; ignore residue thinner than a few voxels.
    if stock.remaining_fraction() < 0.9999 {
        let rest_min = 3.0 * stock.h;
        for (st, c) in stock_top.iter_mut().zip(&cl.z) {
            if *st - c.max(floor) < rest_min {
                *st = f64::NEG_INFINITY;
            }
        }
    }
    let top = op.top.unwrap_or_else(|| stock_top.iter().cloned().fold(f64::NEG_INFINITY, f64::max));
    if !top.is_finite() {
        warnings.push(format!("{}: no stock left to machine in this plane", op.name));
        return OpOutput { toolpath: Toolpath::default(), warnings };
    }
    let clear_z = top + op.clearance;
    let rad = (r / g.dx).ceil() as usize;
    let stock_dil = max_filter(&stock_top, g.nx, g.ny, rad);
    let step = ((op.stepover / g.dx).round() as usize).max(1);
    let mut levels = Vec::new();
    let sd = op.stepdown.max(0.05);
    let mut z = top - sd;
    while z > floor + 1e-6 {
        levels.push(z);
        z -= sd;
    }
    if top > floor + 1e-6 {
        levels.push(floor);
    }
    // Extra levels at flat faces so material above them is not left behind.
    for (t, n) in ctx.tris[..ctx.n_part].iter().zip(&ctx.normals[..ctx.n_part]) {
        if n.z > 0.9995 {
            let z = (t[0].z + t[1].z + t[2].z) / 3.0 + op.allowance;
            if z > floor + 1e-6 && z < top - 0.05 {
                levels.push(z);
            }
        }
    }
    levels.sort_by(|a, b| b.partial_cmp(a).unwrap());
    levels.dedup_by(|a, b| (*a - *b).abs() < 0.05);
    let ex = ExactCl::new(ctx.tris, ctx.normals, tool.shape(), (r + op.allowance - TANGENT_TOL).max(0.01));
    let mut b = PathBuilder::new(clear_z);
    let safe_at = |x: f64, y: f64, z: f64| -> bool {
        match g.cell(x, y) {
            Some((i, j)) => !(cl.at(i, j) > z + 1e-9),
            None => false,
        }
    };
    let approach_z = |p: DVec3| -> f64 {
        match g.cell(p.x, p.y) {
            Some((i, j)) => {
                let s = stock_dil[g.idx(i, j)];
                if s.is_finite() { s.max(p.z) + op.clearance } else { p.z + op.clearance }
            }
            None => clear_z,
        }
    };
    // Cells whose height comes from the fixture (dilated by one cell): no wall
    // contours there, only part walls are followed.
    let mut near_fixture = vec![false; g.len()];
    for j in 0..g.ny {
        for i in 0..g.nx {
            let t = cl.tri[g.idx(i, j)];
            if t != u32::MAX && t as usize >= ctx.n_part {
                for jj in j.saturating_sub(1)..=(j + 1).min(g.ny - 1) {
                    for ii in i.saturating_sub(1)..=(i + 1).min(g.nx - 1) {
                        near_fixture[g.idx(ii, jj)] = true;
                    }
                }
            }
        }
    }
    // Wall contours for every level, computed in parallel.
    let walls_per_level: Vec<Vec<Vec<DVec3>>> = if contour_walls {
        levels
            .par_iter()
            .map(|&z| {
                let keep = |x: f64, y: f64| match g.cell(x, y) {
                    Some((i, j)) => stock_dil[g.idx(i, j)] > z + 1e-6 && !near_fixture[g.idx(i, j)],
                    None => false,
                };
                let refine = |a: DVec2, b: DVec2| bisect_wall(&ex, z - op.allowance + 1e-6, a, b);
                masked_polylines(contours_refined(&cl.z, g, z + 1e-6, Some(&refine)), z, keep, true)
                    .into_iter()
                    .map(|w| simplify3(&w, 0.01))
                    .collect()
            })
            .collect()
    } else {
        vec![Vec::new(); levels.len()]
    };
    for (li, &z) in levels.iter().enumerate() {
        let need = |i: usize, j: usize| stock_dil[g.idx(i, j)] > z + 1e-6;
        let region = |i: usize, j: usize| need(i, j) && !(cl.at(i, j) > z + 1e-9);
        let mut segs: Vec<Vec<DVec3>> = raster_runs(g, step, op.direction, region)
            .into_iter()
            .map(|run| {
                let a = run[0];
                let e = run[run.len() - 1];
                vec![DVec3::new(g.x(a.0), g.y(a.1), z), DVec3::new(g.x(e.0), g.y(e.1), z)]
            })
            .collect();
        segs.extend(walls_per_level[li].iter().cloned());
        segs.retain(|s| polyline_len(s) >= 2.0 * g.dx);
        let segs = order_segments(segs, b.current());
        for s in segs {
            let start = s[0];
            let linked = match b.current() {
                Some(c) if dist2(c, start) <= 2.0 * op.stepover + 2.0 * g.dx => {
                    let lz = c.z.min(start.z);
                    let n = ((dist2(c, start) / g.dx).ceil() as usize).max(1);
                    (0..=n).all(|k| {
                        let p = c.lerp(start, k as f64 / n as f64);
                        safe_at(p.x, p.y, lz)
                    })
                }
                _ => false,
            };
            if !linked {
                b.approach(start, approach_z(start));
            }
            for p in s {
                b.feed(p);
            }
        }
    }
    // Update the in-process stock: material at each cell is removed down to the
    // level reached by the nearest pass (+ one stepdown for scallops).
    if !levels.is_empty() {
        // Lowest level the cutter reached at each cell (levels are descending).
        let mut reach = vec![f64::INFINITY; g.len()];
        for k in 0..g.len() {
            let c = cl.z[k].max(floor) - 1e-9;
            if let Some(l) = levels.iter().rev().find(|l| **l >= c) {
                reach[k] = *l + 1e-6;
            }
        }
        let rad = ((op.stepover * 0.5) / g.dx).ceil() as usize + 1;
        let env = max_filter(&reach, g.nx, g.ny, rad);
        stock.remove_above(&ctx.frame, &HeightMap { grid: g, z: env, tri: vec![] });
    }
    OpOutput { toolpath: b.finish(), warnings }
}

/// Surface-following link between two finishing segments, if short and valid.
fn surface_link(cl: &HeightMap, a: DVec3, b: DVec3, max_len: f64) -> Option<Vec<DVec3>> {
    let d = dist2(a, b);
    if d > max_len {
        return None;
    }
    let g = cl.grid;
    let n = ((d / g.dx).ceil() as usize).max(1);
    let mut pts = Vec::with_capacity(n + 1);
    for k in 0..=n {
        let p = a.lerp(b, k as f64 / n as f64);
        let z = cl.sample(p.x, p.y);
        if !z.is_finite() {
            return None;
        }
        pts.push(DVec3::new(p.x, p.y, z.max(if k == 0 { a.z } else if k == n { b.z } else { z })));
    }
    Some(simplify3(&pts, 0.005))
}

fn finish_mask(ctx: &OpContext, op: &Operation, cl: &HeightMap, floor: f64) -> Vec<bool> {
    let slope = cl.slope_deg();
    (0..cl.z.len())
        .map(|k| {
            let z = cl.z[k];
            if !z.is_finite() || z < floor - 1e-6 {
                return false;
            }
            if slope[k] < op.min_slope - 1e-9 || slope[k] > op.max_slope + 1e-9 {
                return false;
            }
            if op.restrict_to_setup {
                let t = cl.tri[k];
                if t == u32::MAX || t as usize >= ctx.n_part || !ctx.assigned[t as usize] {
                    return false;
                }
            }
            true
        })
        .collect()
}

fn run_finish(ctx: &OpContext, op: &Operation, tool: &Tool, stock: &VoxelStock, waterline: bool) -> OpOutput {
    let mut warnings = Vec::new();
    let r = tool.diameter * 0.5;
    let cl = ctx.cl_map(tool, op.allowance, false);
    let g = cl.grid;
    let floor = op.floor.unwrap_or_else(|| ctx.default_floor()) + op.allowance;
    let mask = finish_mask(ctx, op, &cl, floor - op.allowance - r);
    let stock_top = stock.top_in_frame(&ctx.frame, g);
    let smax = stock_top.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    let cmax = cl.z.iter().cloned().filter(|z| z.is_finite()).fold(f64::NEG_INFINITY, f64::max);
    let clear_z = smax.max(cmax) + op.clearance;
    let rad = (r / g.dx).ceil() as usize;
    let stock_dil = max_filter(&stock_top, g.nx, g.ny, rad);
    let approach_z = |p: DVec3| -> f64 {
        match g.cell(p.x, p.y) {
            Some((i, j)) => {
                let s = stock_dil[g.idx(i, j)];
                if s.is_finite() { s.max(p.z) + op.clearance } else { p.z + op.clearance }
            }
            None => clear_z,
        }
    };
    let ex = ExactCl::new(ctx.tris, ctx.normals, tool.shape(), (r + op.allowance - TANGENT_TOL).max(0.01));
    let mut segs: Vec<Vec<DVec3>> = Vec::new();
    if !waterline {
        let step = ((op.stepover / g.dx).round() as usize).max(1);
        for run in raster_runs(g, step, op.direction, |i, j| mask[g.idx(i, j)]) {
            if run.len() < 2 {
                continue;
            }
            let pts: Vec<DVec3> = run.iter().map(|&(i, j)| DVec3::new(g.x(i), g.y(j), cl.at(i, j))).collect();
            segs.push(simplify3(&pts, 0.002));
        }
    } else {
        let zmax = (0..mask.len()).filter(|k| mask[*k]).map(|k| cl.z[k]).fold(f64::NEG_INFINITY, f64::max);
        if zmax.is_finite() {
            let sd = op.stepdown.max(0.02);
            let mut z = zmax - sd * 0.5;
            let keep = |x: f64, y: f64| match g.cell(x, y) {
                Some((i, j)) => mask[g.idx(i, j)],
                None => false,
            };
            let mut zs = Vec::new();
            while z >= floor - 1e-6 {
                zs.push(z);
                z -= sd;
            }
            let per_level: Vec<Vec<Vec<DVec3>>> = zs
                .par_iter()
                .map(|&z| {
                    let refine = |a: DVec2, b: DVec2| bisect_wall(&ex, z - op.allowance, a, b);
                    masked_polylines(contours_refined(&cl.z, g, z, Some(&refine)), z, keep, true)
                        .into_iter()
                        .map(|l| simplify3(&l, 0.002))
                        .collect()
                })
                .collect();
            segs.extend(per_level.into_iter().flatten());
        }
    }
    segs.retain(|s| polyline_len(s) >= 2.0 * g.dx);
    // Verify against the exact cutter (part + fixture) and lift where needed.
    let step = (g.dx * 0.5).min(0.1);
    segs = segs.par_iter().map(|s| lift_path(&ex, op.allowance, s, step, 0.002)).collect();
    if segs.is_empty() {
        warnings.push(format!("note: {}: nothing to machine in this setup (slope window / surface assignment)", op.name));
    }
    let link_len = if waterline { op.stepdown.max(r) * 3.0 } else { op.stepover * 3.0 + 2.0 * g.dx };
    let mut b = PathBuilder::new(clear_z);
    if waterline {
        // keep level order (top-down) so walls are finished progressively
        let mut cur = None;
        let mut ordered = Vec::new();
        let mut by_level: Vec<(f64, Vec<Vec<DVec3>>)> = Vec::new();
        for s in segs {
            let z = s[0].z;
            match by_level.last_mut() {
                Some((lz, v)) if (*lz - z).abs() < 1e-9 => v.push(s),
                _ => by_level.push((z, vec![s])),
            }
        }
        for (_, v) in by_level {
            let o = order_segments(v, cur);
            cur = o.last().and_then(|s| s.last().cloned());
            ordered.extend(o);
        }
        segs = ordered;
    } else {
        segs = order_segments(segs, None);
    }
    for s in segs {
        let start = s[0];
        let link = b.current().and_then(|c| surface_link(&cl, c, start, link_len));
        match link {
            Some(l) => {
                for p in lift_path(&ex, op.allowance, &l, step, 0.002) {
                    b.feed(p);
                }
            }
            None => b.approach(start, approach_z(start)),
        }
        for p in s {
            b.feed(p);
        }
    }
    OpOutput { toolpath: b.finish(), warnings }
}

/// A hole found in this setup, also in WCS (for de-duplication across setups).
#[derive(Clone, Copy, Debug)]
pub struct WorldHole {
    pub center: DVec3,
    pub axis: DVec3,
    pub diameter: f64,
}

/// A circular contour loop: centre, mean radius.
fn fit_circle(pl: &crate::contour::Polyline, dx: f64) -> Option<(DVec2, f64)> {
    if !pl.closed || pl.pts.len() < 12 {
        return None;
    }
    let n = pl.pts.len() - 1;
    let c: DVec2 = pl.pts[..n].iter().cloned().sum::<DVec2>() / n as f64;
    let rs: Vec<f64> = pl.pts[..n].iter().map(|p| (*p - c).length()).collect();
    let mean = rs.iter().sum::<f64>() / n as f64;
    if mean < dx * 3.0 {
        return None;
    }
    let sd = (rs.iter().map(|r| (r - mean).powi(2)).sum::<f64>() / n as f64).sqrt();
    // faceted STL circles + grid quantisation
    if sd > 0.03 * mean + 0.5 * dx {
        return None;
    }
    Some((c, mean))
}

/// Find round holes aligned with the tool axis using a thin probe heightmap.
/// A hole must appear as a circle with the same centre and radius at two
/// depths, which rejects holes whose axis is not the tool axis.
pub fn detect_holes(ctx: &OpContext) -> Vec<Hole> {
    let g = ctx.grid(0.0, false);
    let rp = g.dx * 0.75;
    let hm = drop_cutter(&ctx.tris[..ctx.n_part], &ctx.normals[..ctx.n_part], g, CutterShape::Flat, rp);
    let (lo, hi) = ctx.part_local_bounds();
    let step = (g.dx * 2.0).max(0.25);
    // circles per level
    let mut levels: Vec<(f64, Vec<(DVec2, f64)>)> = Vec::new();
    let mut z = hi.z - step * 0.5;
    while z > lo.z {
        let circles: Vec<(DVec2, f64)> = contours(&hm.z, g, z)
            .iter()
            .filter_map(|pl| fit_circle(pl, g.dx))
            .filter(|(c, _)| hm.sample(c.x, c.y) < z - 0.1) // a hole, not a boss
            .collect();
        levels.push((z, circles));
        z -= step;
    }
    // Track each circle down through the levels.
    let mut used: Vec<Vec<bool>> = levels.iter().map(|(_, c)| vec![false; c.len()]).collect();
    let mut holes: Vec<Hole> = Vec::new();
    for li in 0..levels.len() {
        for ci in 0..levels[li].1.len() {
            if used[li][ci] {
                continue;
            }
            used[li][ci] = true;
            let (c0, r0) = levels[li].1[ci];
            let mut chain = vec![(levels[li].0, c0, r0)];
            let (mut cc, mut cr) = (c0, r0);
            for lj in li + 1..levels.len() {
                let found = levels[lj]
                    .1
                    .iter()
                    .enumerate()
                    .find(|(k, (c2, r2))| !used[lj][*k] && (*c2 - cc).length() < 0.3 * cr && (r2 - cr).abs() < 0.2 * cr);
                match found {
                    Some((k, &(c2, r2))) => {
                        used[lj][k] = true;
                        chain.push((levels[lj].0, c2, r2));
                        (cc, cr) = (c2, r2);
                    }
                    None => break,
                }
            }
            if chain.len() < 3 {
                continue;
            }
            let (zf, cf, _) = chain[0];
            let (zl, cl_, _) = *chain.last().unwrap();
            let dz = zf - zl;
            if dz < 2.0 * step {
                continue;
            }
            // Axis must be the tool axis: the centre may not drift with depth.
            let drift = (cl_ - cf).length() / dz;
            if drift > 2f64.to_radians().tan() + 2.0 * g.dx / dz {
                continue;
            }
            let mut radii: Vec<f64> = chain.iter().map(|c| c.2).collect();
            radii.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let rmed = radii[radii.len() / 2];
            let c = chain.iter().map(|c| c.1).sum::<DVec2>() / chain.len() as f64;
            let dia = 2.0 * (rmed + rp);
            if holes.iter().any(|h| DVec2::new(h.x - c.x, h.y - c.y).length() < dia * 0.25) {
                continue;
            }
            let inside = hm.sample(c.x, c.y);
            let mut top = f64::NEG_INFINITY;
            for k in 0..24 {
                let a = k as f64 / 24.0 * std::f64::consts::TAU;
                let rr = dia * 0.5 + 3.0 * g.dx;
                top = top.max(hm.sample(c.x + rr * a.cos(), c.y + rr * a.sin()));
            }
            if !top.is_finite() {
                top = zf;
            }
            let through = !inside.is_finite();
            let bottom = if through { lo.z } else { inside };
            holes.push(Hole { x: c.x, y: c.y, top, bottom, diameter: dia, through });
        }
    }
    holes
}

fn run_drill(ctx: &OpContext, op: &Operation, tool: &Tool, drilled: &mut Vec<WorldHole>) -> OpOutput {
    let mut warnings = Vec::new();
    let axis = ctx.frame.tool_axis();
    let mut sel: Vec<Hole> = Vec::new();
    let mut skipped = 0;
    for mut h in detect_holes(ctx) {
        if (h.diameter - tool.diameter).abs() > op.hole_tolerance {
            continue;
        }
        let wc = ctx.frame.to_world(DVec3::new(h.x, h.y, 0.0));
        let dup = drilled.iter().any(|d| {
            d.axis.dot(axis).abs() > 0.999 && {
                let v = wc - d.center;
                (v - d.axis * v.dot(d.axis)).length() < h.diameter * 0.25
            }
        });
        if dup {
            skipped += 1;
            continue;
        }
        if let Some(f) = op.floor {
            h.bottom = h.bottom.max(f);
        }
        if h.through {
            h.bottom -= 0.3 * tool.diameter + 0.5; // break through with the drill point
        }
        sel.push(h);
    }
    if skipped > 0 {
        warnings.push(format!("note: {}: {skipped} hole(s) already drilled from another setup", op.name));
    }
    if sel.is_empty() {
        warnings.push(format!("note: {}: no D{:.2} +/-{:.2} holes along this tool axis", op.name, tool.diameter, op.hole_tolerance));
    }
    // order nearest-neighbour
    let mut ordered = Vec::new();
    let mut cur = DVec2::ZERO;
    while !sel.is_empty() {
        let (i, _) = sel
            .iter()
            .enumerate()
            .map(|(i, h)| (i, (DVec2::new(h.x, h.y) - cur).length()))
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
            .unwrap();
        let h = sel.swap_remove(i);
        cur = DVec2::new(h.x, h.y);
        ordered.push(h);
    }
    for h in &ordered {
        drilled.push(WorldHole { center: ctx.frame.to_world(DVec3::new(h.x, h.y, 0.0)), axis, diameter: h.diameter });
    }
    let top = ordered.iter().map(|h| h.top).fold(ctx.part_top(), f64::max);
    let tp = Toolpath { moves: vec![], holes: ordered, clearance_z: top + op.clearance, retract_gap: 2.0 };
    OpOutput { toolpath: tp, warnings }
}

/// Run one operation. `stock` is updated by clearing operations.
pub fn run(ctx: &OpContext, op: &Operation, tool: &Tool, stock: &mut VoxelStock, drilled: &mut Vec<WorldHole>) -> OpOutput {
    match op.kind {
        OpKind::Face => {
            let floor = op.floor.unwrap_or_else(|| ctx.part_top());
            clear_levels(ctx, op, tool, stock, floor, false)
        }
        OpKind::Rough => {
            let floor = op.floor.unwrap_or_else(|| ctx.default_floor());
            clear_levels(ctx, op, tool, stock, floor, true)
        }
        OpKind::RasterFinish => run_finish(ctx, op, tool, stock, false),
        OpKind::WaterlineFinish => run_finish(ctx, op, tool, stock, true),
        OpKind::Drill => run_drill(ctx, op, tool, drilled),
    }
}
