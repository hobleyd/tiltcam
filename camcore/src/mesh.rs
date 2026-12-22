use anyhow::{Context, Result};
use glam::DVec3;
use std::path::Path;

/// Triangle mesh with per-face unit normals (from winding) and areas.
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub tris: Vec<[DVec3; 3]>,
    pub normals: Vec<DVec3>,
    pub areas: Vec<f64>,
}

impl Mesh {
    pub fn from_tris(tris: Vec<[DVec3; 3]>) -> Mesh {
        let mut out = Mesh::default();
        for t in tris {
            let c = (t[1] - t[0]).cross(t[2] - t[0]);
            let len = c.length();
            if len < 1e-14 {
                continue; // degenerate
            }
            out.tris.push(t);
            out.normals.push(c / len);
            out.areas.push(0.5 * len);
        }
        out
    }

    /// Load a binary or ASCII STL. `scale` converts file units to mm.
    pub fn load_stl(path: &Path, scale: f64) -> Result<Mesh> {
        let mut f = std::fs::File::open(path)
            .with_context(|| format!("opening {}", path.display()))?;
        let m = stl_io::read_stl(&mut f).with_context(|| format!("reading STL {}", path.display()))?;
        let v: Vec<DVec3> = m
            .vertices
            .iter()
            .map(|p| DVec3::new(p.0[0] as f64, p.0[1] as f64, p.0[2] as f64) * scale)
            .collect();
        let tris = m
            .faces
            .iter()
            .map(|f| [v[f.vertices[0]], v[f.vertices[1]], v[f.vertices[2]]])
            .collect();
        let mesh = Mesh::from_tris(tris);
        anyhow::ensure!(!mesh.tris.is_empty(), "STL contains no valid triangles");
        Ok(mesh)
    }

    pub fn bbox(&self) -> (DVec3, DVec3) {
        let mut lo = DVec3::splat(f64::INFINITY);
        let mut hi = DVec3::splat(f64::NEG_INFINITY);
        for t in &self.tris {
            for p in t {
                lo = lo.min(*p);
                hi = hi.max(*p);
            }
        }
        (lo, hi)
    }

    pub fn total_area(&self) -> f64 {
        self.areas.iter().sum()
    }

    pub fn centroid(&self, i: usize) -> DVec3 {
        let t = &self.tris[i];
        (t[0] + t[1] + t[2]) / 3.0
    }

    pub fn translated(&self, d: DVec3) -> Mesh {
        Mesh {
            tris: self.tris.iter().map(|t| [t[0] + d, t[1] + d, t[2] + d]).collect(),
            normals: self.normals.clone(),
            areas: self.areas.clone(),
        }
    }

    /// Write a binary STL (used by tests / example generation).
    pub fn write_stl(&self, path: &Path) -> Result<()> {
        let tris: Vec<stl_io::Triangle> = self
            .tris
            .iter()
            .zip(&self.normals)
            .map(|(t, n)| stl_io::Triangle {
                normal: stl_io::Normal::new([n.x as f32, n.y as f32, n.z as f32]),
                vertices: t.map(|p| stl_io::Vertex::new([p.x as f32, p.y as f32, p.z as f32])),
            })
            .collect();
        let mut f = std::fs::File::create(path)?;
        stl_io::write_stl(&mut f, tris.iter())?;
        Ok(())
    }
}

/// Simple primitive builders, used for tests and the demo part.
pub mod primitives {
    use super::*;

    pub fn quad(a: DVec3, b: DVec3, c: DVec3, d: DVec3, out: &mut Vec<[DVec3; 3]>) {
        out.push([a, b, c]);
        out.push([a, c, d]);
    }

    /// Axis-aligned box with outward normals.
    pub fn cuboid(lo: DVec3, hi: DVec3, out: &mut Vec<[DVec3; 3]>) {
        let p = |x: bool, y: bool, z: bool| {
            DVec3::new(if x { hi.x } else { lo.x }, if y { hi.y } else { lo.y }, if z { hi.z } else { lo.z })
        };
        let (f, t) = (false, true);
        quad(p(f, f, t), p(t, f, t), p(t, t, t), p(f, t, t), out); // +Z
        quad(p(f, f, f), p(f, t, f), p(t, t, f), p(t, f, f), out); // -Z
        quad(p(t, f, f), p(t, t, f), p(t, t, t), p(t, f, t), out); // +X
        quad(p(f, f, f), p(f, f, t), p(f, t, t), p(f, t, f), out); // -X
        quad(p(f, t, f), p(f, t, t), p(t, t, t), p(t, t, f), out); // +Y
        quad(p(f, f, f), p(t, f, f), p(t, f, t), p(f, f, t), out); // -Y
    }

    /// Closed block whose top surface is the height field `f(x, y)` over
    /// [0,sx]×[0,sy], sampled every `step` mm; bottom at z = 0.
    pub fn heightfield_block(sx: f64, sy: f64, step: f64, f: impl Fn(f64, f64) -> f64) -> Mesh {
        let nx = (sx / step).round() as usize;
        let ny = (sy / step).round() as usize;
        let px = |i: usize| sx * i as f64 / nx as f64;
        let py = |j: usize| sy * j as f64 / ny as f64;
        let h: Vec<f64> = (0..=ny).flat_map(|j| (0..=nx).map(move |i| (i, j))).map(|(i, j)| f(px(i), py(j))).collect();
        let top = |i: usize, j: usize| DVec3::new(px(i), py(j), h[j * (nx + 1) + i]);
        let bot = |i: usize, j: usize| DVec3::new(px(i), py(j), 0.0);
        let mut t = Vec::new();
        for j in 0..ny {
            for i in 0..nx {
                quad(top(i, j), top(i + 1, j), top(i + 1, j + 1), top(i, j + 1), &mut t);
            }
        }
        quad(bot(0, 0), bot(0, ny), bot(nx, ny), bot(nx, 0), &mut t);
        for i in 0..nx {
            quad(bot(i, 0), bot(i + 1, 0), top(i + 1, 0), top(i, 0), &mut t); // -Y
            quad(bot(i + 1, ny), bot(i, ny), top(i, ny), top(i + 1, ny), &mut t); // +Y
        }
        for j in 0..ny {
            quad(bot(nx, j), bot(nx, j + 1), top(nx, j + 1), top(nx, j), &mut t); // +X
            quad(bot(0, j + 1), bot(0, j), top(0, j), top(0, j + 1), &mut t); // -X
        }
        Mesh::from_tris(t)
    }

    /// Demo part (80×60×40): rectangular pocket, Ø6.8 blind hole, 45° chamfer
    /// on the +X top edge and a 20° slope on the −Y side, vertical walls.
    pub fn demo_part() -> Mesh {
        heightfield_block(80.0, 60.0, 0.25, |x, y| {
            let mut z: f64 = 40.0;
            if x > 62.0 {
                z = z.min(40.0 - (x - 62.0)); // 45° chamfer
            }
            if y < 15.0 {
                z = z.min(40.0 - (15.0 - y) * 20f64.to_radians().tan()); // 20° slope
            }
            if (12.0..=34.0).contains(&x) && (28.0..=50.0).contains(&y) {
                z = z.min(30.0); // pocket, 10 deep
            }
            if ((x - 48.0).powi(2) + (y - 38.0).powi(2)).sqrt() <= 3.4 {
                z = z.min(25.0); // blind hole Ø6.8 x 15
            }
            z
        })
    }
}
