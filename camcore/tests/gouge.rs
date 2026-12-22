//! Safety net: no generated move may put the cutter into the part or fixture.

use camcore::heightmap::{cl_tri, CutterShape};
use camcore::machine::MachineConfig;
use camcore::mesh::primitives;
use camcore::project::{generate, Part, Project};
use camcore::toolpath::MoveKind;
use glam::DVec3;
use std::sync::atomic::AtomicBool;

/// Exact lowest tip height for a cutter at (x, y), brute force over bucketed triangles.
struct Exact {
    tris: Vec<[DVec3; 3]>,
    normals: Vec<DVec3>,
    cell: f64,
    lo: (f64, f64),
    n: (usize, usize),
    buckets: Vec<Vec<u32>>,
}

impl Exact {
    fn new(tris: Vec<[DVec3; 3]>, normals: Vec<DVec3>, r: f64) -> Self {
        let cell = 2.0;
        let mut lo = (f64::INFINITY, f64::INFINITY);
        let mut hi = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for t in &tris {
            for p in t {
                lo = (lo.0.min(p.x), lo.1.min(p.y));
                hi = (hi.0.max(p.x), hi.1.max(p.y));
            }
        }
        lo = (lo.0 - r - cell, lo.1 - r - cell);
        let n = (((hi.0 + r + cell - lo.0) / cell) as usize + 1, ((hi.1 + r + cell - lo.1) / cell) as usize + 1);
        let mut buckets = vec![Vec::new(); n.0 * n.1];
        for (ti, t) in tris.iter().enumerate() {
            let x0 = t.iter().map(|p| p.x).fold(f64::INFINITY, f64::min) - r;
            let x1 = t.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max) + r;
            let y0 = t.iter().map(|p| p.y).fold(f64::INFINITY, f64::min) - r;
            let y1 = t.iter().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max) + r;
            for j in ((y0 - lo.1) / cell) as usize..=((y1 - lo.1) / cell) as usize {
                for i in ((x0 - lo.0) / cell) as usize..=((x1 - lo.0) / cell) as usize {
                    buckets[j * n.0 + i].push(ti as u32);
                }
            }
        }
        Exact { tris, normals, cell, lo, n, buckets }
    }

    fn cl(&self, shape: CutterShape, r: f64, x: f64, y: f64) -> f64 {
        let i = ((x - self.lo.0) / self.cell) as isize;
        let j = ((y - self.lo.1) / self.cell) as isize;
        if i < 0 || j < 0 || i >= self.n.0 as isize || j >= self.n.1 as isize {
            return f64::NEG_INFINITY;
        }
        self.buckets[j as usize * self.n.0 + i as usize]
            .iter()
            .map(|&t| cl_tri(shape, r, &self.tris[t as usize], self.normals[t as usize], x, y))
            .fold(f64::NEG_INFINITY, f64::max)
    }
}

#[test]
fn demo_part_has_no_gouges() {
    let mesh = primitives::demo_part();
    let mut project = Project::default();
    project.settings.resolution = 0.25;
    let part = Part::new(&mesh, &project);
    let machine = MachineConfig::default_trunnion_ac_w();
    project.auto_setups(&machine, &part);
    let res = generate(&project, &machine, &part, &|_, _| {}, &AtomicBool::new(false)).unwrap();
    assert!(res.gcode.contains("G68.2"));
    let mut checked = 0usize;
    for r in &res.ops {
        let setup = &project.setups[r.setup];
        let op = &setup.operations[r.op];
        let frame = setup.frame();
        let shape = r.tool.shape();
        let rad = r.tool.diameter * 0.5;
        let tris: Vec<[DVec3; 3]> = part.mesh.tris.iter().chain(&part.fixture.tris).map(|t| t.map(|p| frame.to_local(p))).collect();
        let normals: Vec<DVec3> = part.mesh.normals.iter().chain(&part.fixture.normals).map(|n| frame.dir_to_local(*n)).collect();
        // Tangent contact (shank running along a wall) is allowed within
        // camcore::ops::TANGENT_TOL horizontally: check with a slightly smaller cutter.
        let rad = rad - camcore::ops::TANGENT_TOL * 1.01;
        let ex = Exact::new(tris, normals, rad);
        // Finishing is verified exactly; roughing straight passes are checked at grid nodes only.
        let tol = if matches!(op.kind, camcore::ops::OpKind::Rough | camcore::ops::OpKind::Face) { 0.05 } else { 0.005 };
        let mut worst = 0.0f64;
        let mut worst_at = DVec3::ZERO;
        let mut worst_idx = 0;
        for (wi, w) in r.toolpath.moves.windows(2).enumerate() {
            let (a, b) = (w[0].p, w[1].p);
            let n = (((b - a).length() / 0.5).ceil() as usize).max(1);
            for k in 0..=n {
                let p = a.lerp(b, k as f64 / n as f64);
                let c = ex.cl(shape, rad, p.x, p.y);
                let pen = c - p.z;
                // Rapids must be clear of the material entirely.
                let limit = if w[1].kind == MoveKind::Rapid { 0.0 } else { tol };
                if pen > limit && pen > worst {
                    worst = pen;
                    worst_at = p;
                    worst_idx = wi;
                }
                checked += 1;
            }
        }
        if worst > 0.0 {
            let m = &r.toolpath.moves;
            for k in worst_idx.saturating_sub(3)..(worst_idx + 4).min(m.len()) {
                let c = ex.cl(shape, rad, m[k].p.x, m[k].p.y);
                eprintln!("  move {k}: {:?} {:?} exact_cl {c:.3}", m[k].kind, m[k].p);
            }
        }
        assert!(
            worst == 0.0,
            "{} / {}: cutter {:.3} mm into material at {:?} (frame coords)",
            setup.name,
            op.name,
            worst,
            worst_at
        );
        for h in &r.toolpath.holes {
            assert!(h.bottom >= ex.cl(CutterShape::Flat, 0.01, h.x, h.y) - 0.6, "drill too deep at {h:?}");
        }
    }
    assert!(checked > 10_000);
}
