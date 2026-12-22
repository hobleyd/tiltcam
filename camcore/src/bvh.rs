//! Bounding-volume hierarchy over triangles for ray queries.

use glam::DVec3;

#[derive(Clone, Copy)]
struct Node {
    lo: DVec3,
    hi: DVec3,
    /// Leaf: start index into `order`, count > 0. Inner: left child = idx+1, right = start.
    start: u32,
    count: u32,
}

pub struct Bvh {
    nodes: Vec<Node>,
    order: Vec<u32>,
    tris: Vec<[DVec3; 3]>,
}

impl Bvh {
    pub fn new(tris: &[[DVec3; 3]]) -> Bvh {
        let mut b = Bvh { nodes: Vec::new(), order: (0..tris.len() as u32).collect(), tris: tris.to_vec() };
        let cents: Vec<DVec3> = tris.iter().map(|t| (t[0] + t[1] + t[2]) / 3.0).collect();
        if !tris.is_empty() {
            b.build(0, tris.len(), &cents);
        }
        b
    }

    fn bounds(&self, s: usize, e: usize) -> (DVec3, DVec3) {
        let mut lo = DVec3::splat(f64::INFINITY);
        let mut hi = DVec3::splat(f64::NEG_INFINITY);
        for &i in &self.order[s..e] {
            for p in &self.tris[i as usize] {
                lo = lo.min(*p);
                hi = hi.max(*p);
            }
        }
        (lo, hi)
    }

    fn build(&mut self, s: usize, e: usize, cents: &[DVec3]) -> usize {
        let (lo, hi) = self.bounds(s, e);
        let idx = self.nodes.len();
        self.nodes.push(Node { lo, hi, start: s as u32, count: (e - s) as u32 });
        if e - s <= 4 {
            return idx;
        }
        let ext = hi - lo;
        let axis = if ext.x >= ext.y && ext.x >= ext.z { 0 } else if ext.y >= ext.z { 1 } else { 2 };
        let mid = (s + e) / 2;
        self.order[s..e].select_nth_unstable_by(mid - s, |a, b| {
            cents[*a as usize][axis].partial_cmp(&cents[*b as usize][axis]).unwrap()
        });
        self.build(s, mid, cents);
        let right = self.build(mid, e, cents);
        self.nodes[idx].start = right as u32;
        self.nodes[idx].count = 0;
        idx
    }

    fn hit_box(n: &Node, o: DVec3, inv: DVec3, tmax: f64) -> bool {
        let t1 = (n.lo - o) * inv;
        let t2 = (n.hi - o) * inv;
        let tmin_v = t1.min(t2);
        let tmax_v = t1.max(t2);
        let t0 = tmin_v.max_element().max(0.0);
        let t1 = tmax_v.min_element().min(tmax);
        t0 <= t1
    }

    /// Möller–Trumbore; returns t > eps.
    fn hit_tri(t: &[DVec3; 3], o: DVec3, d: DVec3) -> Option<f64> {
        let e1 = t[1] - t[0];
        let e2 = t[2] - t[0];
        let p = d.cross(e2);
        let det = e1.dot(p);
        if det.abs() < 1e-14 {
            return None;
        }
        let inv = 1.0 / det;
        let s = o - t[0];
        let u = s.dot(p) * inv;
        if !(-1e-9..=1.0 + 1e-9).contains(&u) {
            return None;
        }
        let q = s.cross(e1);
        let v = d.dot(q) * inv;
        if v < -1e-9 || u + v > 1.0 + 1e-9 {
            return None;
        }
        let tt = e2.dot(q) * inv;
        if tt > 1e-7 { Some(tt) } else { None }
    }

    /// Closest hit along the ray: (t, triangle index).
    pub fn closest(&self, o: DVec3, d: DVec3) -> Option<(f64, usize)> {
        self.query(o, d, f64::INFINITY, false)
    }

    /// True if anything is hit within (0, tmax).
    pub fn any(&self, o: DVec3, d: DVec3, tmax: f64) -> bool {
        self.query(o, d, tmax, true).is_some()
    }

    fn query(&self, o: DVec3, d: DVec3, mut tmax: f64, any: bool) -> Option<(f64, usize)> {
        if self.nodes.is_empty() {
            return None;
        }
        let inv = DVec3::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
        let mut best = None;
        let mut stack = vec![0usize];
        while let Some(ni) = stack.pop() {
            let n = self.nodes[ni];
            if !Self::hit_box(&n, o, inv, tmax) {
                continue;
            }
            if n.count > 0 {
                for &ti in &self.order[n.start as usize..(n.start + n.count) as usize] {
                    if let Some(t) = Self::hit_tri(&self.tris[ti as usize], o, d)
                        && t < tmax {
                            tmax = t;
                            best = Some((t, ti as usize));
                            if any {
                                return best;
                            }
                        }
                }
            } else {
                stack.push(ni + 1);
                stack.push(n.start as usize);
            }
        }
        best
    }
}
