//! Voxel in-process stock, so later setups know what earlier roughing removed.
//! Removal is conservative: a voxel is only removed if it is certainly cut.

use crate::frame::Frame;
use crate::heightmap::{Grid, HeightMap};
use glam::DVec3;
use rayon::prelude::*;

#[derive(Clone)]
pub struct VoxelStock {
    pub lo: DVec3,
    pub h: f64,
    pub n: [usize; 3],
    pub filled: Vec<bool>,
}

impl VoxelStock {
    pub fn new_box(lo: DVec3, hi: DVec3, h: f64) -> Self {
        let ext = hi - lo;
        let n = [
            ((ext.x / h).ceil() as usize).max(1),
            ((ext.y / h).ceil() as usize).max(1),
            ((ext.z / h).ceil() as usize).max(1),
        ];
        VoxelStock { lo, h, n, filled: vec![true; n[0] * n[1] * n[2]] }
    }

    fn center(&self, idx: usize) -> DVec3 {
        let i = idx % self.n[0];
        let j = (idx / self.n[0]) % self.n[1];
        let k = idx / (self.n[0] * self.n[1]);
        self.lo + DVec3::new(i as f64 + 0.5, j as f64 + 0.5, k as f64 + 0.5) * self.h
    }

    /// Half the voxel diagonal: any point of a voxel is within this of its centre.
    fn half_diag(&self) -> f64 {
        self.h * 0.866_025_4
    }

    pub fn remaining_fraction(&self) -> f64 {
        self.filled.iter().filter(|f| **f).count() as f64 / self.filled.len() as f64
    }

    /// Conservative upper envelope of remaining stock seen from the frame:
    /// for each grid cell, the max local z of material within the cell's
    /// neighbourhood (NEG_INFINITY = no stock above that cell).
    pub fn top_in_frame(&self, frame: &Frame, grid: Grid) -> Vec<f64> {
        let hd = self.half_diag();
        let reach = (hd / grid.dx).ceil() as isize;
        let mut top = vec![f64::NEG_INFINITY; grid.len()];
        // Project voxel centres; splat over the cells the voxel can cover.
        let pts: Vec<DVec3> = (0..self.filled.len())
            .into_par_iter()
            .filter(|&i| self.filled[i])
            .map(|i| frame.to_local(self.center(i)))
            .collect();
        for p in pts {
            let ci = ((p.x - grid.x0) / grid.dx).round() as isize;
            let cj = ((p.y - grid.y0) / grid.dx).round() as isize;
            let z = p.z + hd;
            for dj in -reach..=reach {
                let j = cj + dj;
                if j < 0 || j >= grid.ny as isize {
                    continue;
                }
                for di in -reach..=reach {
                    let i = ci + di;
                    if i < 0 || i >= grid.nx as isize {
                        continue;
                    }
                    let k = j as usize * grid.nx + i as usize;
                    if z > top[k] {
                        top[k] = z;
                    }
                }
            }
        }
        top
    }

    /// Remove voxels lying entirely above `floor_env` (the lowest height the
    /// cutter reached at each cell, already including the scallop margin).
    pub fn remove_above(&mut self, frame: &Frame, floor_env: &HeightMap) {
        let hd = self.half_diag();
        let g = floor_env.grid;
        let reach = (hd / g.dx).ceil() as isize;
        let centers: Vec<(usize, DVec3)> = (0..self.filled.len())
            .into_par_iter()
            .filter(|&i| self.filled[i])
            .map(|i| (i, frame.to_local(self.center(i))))
            .collect();
        let remove: Vec<usize> = centers
            .par_iter()
            .filter_map(|(idx, p)| {
                let ci = ((p.x - g.x0) / g.dx).round() as isize;
                let cj = ((p.y - g.y0) / g.dx).round() as isize;
                // every cell the voxel's footprint touches must have been cut below it
                let mut env = f64::NEG_INFINITY;
                for dj in -reach..=reach {
                    for di in -reach..=reach {
                        let (i, j) = (ci + di, cj + dj);
                        if i < 0 || j < 0 || i >= g.nx as isize || j >= g.ny as isize {
                            return None; // outside the machined area
                        }
                        let v = floor_env.z[j as usize * g.nx + i as usize];
                        if v.is_nan() || v == f64::INFINITY {
                            return None; // not machined
                        }
                        env = env.max(v);
                    }
                }
                if p.z - hd > env { Some(*idx) } else { None }
            })
            .collect();
        for i in remove {
            self.filled[i] = false;
        }
    }
}
