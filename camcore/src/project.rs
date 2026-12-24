//! A CAM project: part, stock, tools, setups (tilted planes) and operations,
//! plus the generation pipeline.

use crate::bvh::Bvh;
use crate::frame::{EulerZXZ, Frame};
use crate::kinematics::{machine_position, RotarySolution};
use crate::machine::MachineConfig;
use crate::mesh::Mesh;
use crate::ops::{self, OpContext, OpKind, Operation, Tool, ToolKind, WorldHole};
use crate::post::{self, PostOp};
use crate::setups::{self, AutoSetupParams};
use crate::stock::VoxelStock;
use crate::toolpath::Toolpath;
use anyhow::{Context, Result};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WcsOrigin {
    StockTopCenter,
    StockBottomCenter,
    StockTopFrontLeft,
    StlOrigin,
}

impl WcsOrigin {
    pub const ALL: [WcsOrigin; 4] = [WcsOrigin::StockTopCenter, WcsOrigin::StockBottomCenter, WcsOrigin::StockTopFrontLeft, WcsOrigin::StlOrigin];
    pub fn label(&self) -> &'static str {
        match self {
            WcsOrigin::StockTopCenter => "Stock top centre",
            WcsOrigin::StockBottomCenter => "Stock bottom centre",
            WcsOrigin::StockTopFrontLeft => "Stock top front-left",
            WcsOrigin::StlOrigin => "STL origin",
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StockDef {
    pub margin_xy: f64,
    pub margin_top: f64,
    pub margin_bottom: f64,
}

/// The workholding under the part, modelled as a solid block the cutter and
/// holder must stay out of.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FixtureDef {
    #[serde(default = "yes")]
    pub enabled: bool,
    /// WCS Z of the fixture top. None = bottom of the stock.
    #[serde(default)]
    pub top_z: Option<f64>,
    /// How far the block extends beyond the stock in X/Y (negative = smaller,
    /// e.g. a pedestal narrower than the part).
    #[serde(default)]
    pub xy_margin: f64,
    #[serde(default = "d_fix_h")]
    pub height: f64,
}

fn d_fix_h() -> f64 {
    100.0
}

impl Default for FixtureDef {
    fn default() -> Self {
        FixtureDef { enabled: true, top_z: None, xy_margin: 0.0, height: 100.0 }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Settings {
    /// Heightmap resolution in mm (0 = automatic).
    #[serde(default)]
    pub resolution: f64,
    /// In-process stock voxel size in mm (0 = automatic).
    #[serde(default)]
    pub voxel: f64,
    #[serde(default = "d_access")]
    pub access_angle_deg: f64,
    #[serde(default = "d_tilt")]
    pub max_tilt_deg: f64,
    #[serde(default = "d_maxsetups")]
    pub max_setups: usize,
}

fn d_access() -> f64 {
    80.0
}
fn d_tilt() -> f64 {
    100.0
}
fn d_maxsetups() -> usize {
    6
}

impl Default for Settings {
    fn default() -> Self {
        Settings { resolution: 0.0, voxel: 0.0, access_angle_deg: 80.0, max_tilt_deg: 100.0, max_setups: 6 }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Setup {
    pub name: String,
    #[serde(default = "yes")]
    pub enabled: bool,
    /// G68.2 X Y Z: feature-plane origin in WCS.
    pub origin: [f64; 3],
    /// G68.2 I J K (Euler Z-X-Z, degrees).
    pub euler: EulerZXZ,
    pub operations: Vec<Operation>,
}

fn yes() -> bool {
    true
}

impl Setup {
    pub fn frame(&self) -> Frame {
        Frame::new(DVec3::from(self.origin), self.euler)
    }
}

/// Setups exported on their own (File > Export setups), to reuse on other
/// parts: the setups with their operations, the tools those operations use,
/// and the WCS origin choice the G68.2 origins are relative to.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SetupsFile {
    /// Format version, and a marker that this is a setups file.
    pub tiltcam_setups: u32,
    #[serde(default)]
    pub wcs_origin: Option<WcsOrigin>,
    #[serde(default)]
    pub tools: Vec<Tool>,
    pub setups: Vec<Setup>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Project {
    pub name: String,
    #[serde(default)]
    pub stl_path: Option<String>,
    /// STL units → mm (1.0 for mm files, 25.4 for inch files).
    #[serde(default = "d_scale")]
    pub stl_scale: f64,
    pub wcs_origin: WcsOrigin,
    pub stock: StockDef,
    #[serde(default)]
    pub settings: Settings,
    #[serde(default)]
    pub fixture: FixtureDef,
    pub tools: Vec<Tool>,
    pub setups: Vec<Setup>,
}

fn d_scale() -> f64 {
    1.0
}

impl Default for Project {
    fn default() -> Self {
        Project {
            name: "PART".into(),
            stl_path: None,
            stl_scale: 1.0,
            wcs_origin: WcsOrigin::StockTopCenter,
            stock: StockDef { margin_xy: 2.0, margin_top: 2.0, margin_bottom: 0.0 },
            settings: Settings::default(),
            fixture: FixtureDef::default(),
            tools: default_tools(),
            setups: vec![],
        }
    }
}

pub fn default_tools() -> Vec<Tool> {
    vec![
        Tool {
            number: 1,
            name: "10MM 3FL CARBIDE".into(),
            kind: ToolKind::FlatEndMill,
            diameter: 10.0,
            flute_length: 22.0,
            stickout: 35.0,
            holder_diameter: 32.0,
            length: 100.0,
            rpm: 8000.0,
            feed: 1600.0,
            plunge_feed: 300.0,
        },
        Tool {
            number: 2,
            name: "6MM BALL".into(),
            kind: ToolKind::BallEndMill,
            diameter: 6.0,
            flute_length: 12.0,
            stickout: 30.0,
            holder_diameter: 25.0,
            length: 100.0,
            rpm: 12000.0,
            feed: 2000.0,
            plunge_feed: 500.0,
        },
        Tool {
            number: 3,
            name: "6.8MM DRILL".into(),
            kind: ToolKind::Drill,
            diameter: 6.8,
            flute_length: 40.0,
            stickout: 60.0,
            holder_diameter: 0.0,
            length: 120.0,
            rpm: 2200.0,
            feed: 250.0,
            plunge_feed: 250.0,
        },
    ]
}

impl Project {
    pub fn load(path: &Path) -> Result<Project> {
        let s = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        toml::from_str(&s).with_context(|| format!("parsing {}", path.display()))
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        std::fs::write(path, toml::to_string_pretty(self)?)?;
        Ok(())
    }

    /// Write `which` setups (all if None) with their operations and the tools
    /// those use to a setups file.
    pub fn export_setups(&self, path: &Path, which: Option<&[usize]>) -> Result<usize> {
        let setups: Vec<Setup> = match which {
            Some(ix) => ix.iter().filter_map(|&i| self.setups.get(i).cloned()).collect(),
            None => self.setups.clone(),
        };
        let used: std::collections::BTreeSet<u32> = setups.iter().flat_map(|s| s.operations.iter().map(|o| o.tool)).collect();
        let file = SetupsFile {
            tiltcam_setups: 1,
            wcs_origin: Some(self.wcs_origin),
            tools: self.tools.iter().filter(|t| used.contains(&t.number)).cloned().collect(),
            setups,
        };
        std::fs::write(path, toml::to_string_pretty(&file)?).with_context(|| format!("writing {}", path.display()))?;
        Ok(file.setups.len())
    }

    /// Read a setups file into this project, replacing the setups or adding
    /// to them. Tools the project lacks are added; a tool number the project
    /// already defines differently keeps the project's tool. Returns notes
    /// worth showing (renames, tool conflicts, WCS mismatch).
    pub fn import_setups(&mut self, path: &Path, replace: bool) -> Result<(usize, Vec<String>)> {
        let text = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        // Accept an exported setups file, or a saved project (its setups, tools and WCS origin).
        let file: SetupsFile = match toml::from_str::<SetupsFile>(&text) {
            Ok(f) => f,
            Err(e) => match toml::from_str::<Project>(&text) {
                Ok(p) => SetupsFile { tiltcam_setups: 1, wcs_origin: Some(p.wcs_origin), tools: p.tools, setups: p.setups },
                Err(_) => return Err(anyhow::Error::new(e).context(format!("{} is neither a setups file nor a TiltCAM project", path.display()))),
            },
        };
        if file.setups.is_empty() {
            anyhow::bail!("{} contains no setups", path.display());
        }
        let mut notes = Vec::new();
        if let Some(w) = file.wcs_origin
            && w != self.wcs_origin
        {
            notes.push(format!(
                "The setups were made with the WCS origin at {}, this project uses {}: G68.2 origins are relative to it, so check them.",
                w.label(),
                self.wcs_origin.label()
            ));
        }
        let same = |a: &Tool, b: &Tool| toml::to_string(a).ok() == toml::to_string(b).ok();
        for t in &file.tools {
            match self.tools.iter().find(|p| p.number == t.number) {
                None => {
                    notes.push(format!("Added tool T{} ({}) to the tool library.", t.number, t.name));
                    self.tools.push(t.clone());
                }
                Some(p) if !same(p, t) => notes.push(format!(
                    "T{} differs: the file has \"{}\" (D{}), the project keeps \"{}\" (D{}). The imported operations will use the project's.",
                    t.number,
                    t.name,
                    crate::post::fnum(t.diameter, 3),
                    p.name,
                    crate::post::fnum(p.diameter, 3)
                )),
                _ => {}
            }
        }
        self.tools.sort_by_key(|t| t.number);
        for s in &file.setups {
            for o in &s.operations {
                if self.tool(o.tool).is_none() {
                    notes.push(format!("{}: {} uses T{}, which is in neither the file nor the tool library.", s.name, o.name, o.tool));
                }
            }
        }
        if replace {
            self.setups.clear();
        }
        let n = file.setups.len();
        for mut s in file.setups {
            if self.setups.iter().any(|e| e.name == s.name) {
                let base = s.name.clone();
                let mut k = 2;
                while self.setups.iter().any(|e| e.name == format!("{base} ({k})")) {
                    k += 1;
                }
                s.name = format!("{base} ({k})");
                notes.push(format!("Renamed imported setup {base} to {} (name already used).", s.name));
            }
            self.setups.push(s);
        }
        Ok((n, notes))
    }

    pub fn tool(&self, number: u32) -> Option<&Tool> {
        self.tools.iter().find(|t| t.number == number)
    }

    /// Default operations for an automatically created setup.
    pub fn default_ops(&self) -> Vec<Operation> {
        let mut v = Vec::new();
        let first = |k: ToolKind| self.tools.iter().find(|t| t.kind == k);
        if let Some(t) = first(ToolKind::FlatEndMill) {
            v.push(Operation::new(OpKind::Rough, t));
        }
        if let Some(t) = first(ToolKind::BallEndMill) {
            v.push(Operation::new(OpKind::RasterFinish, t));
            v.push(Operation::new(OpKind::WaterlineFinish, t));
        }
        if let Some(t) = first(ToolKind::Drill) {
            v.push(Operation::new(OpKind::Drill, t));
        }
        v
    }

    /// Replace setups with automatically chosen workplanes.
    pub fn auto_setups(&mut self, machine: &MachineConfig, part: &Part) -> Vec<String> {
        let params = AutoSetupParams {
            access_angle_deg: self.settings.access_angle_deg,
            max_tilt_deg: self.settings.max_tilt_deg,
            max_setups: self.settings.max_setups,
            min_gain: 0.01,
        };
        let found = setups::auto_setups(&part.mesh, &part.bvh, &machine.kinematics, &params);
        let mut notes = Vec::new();
        self.setups = found
            .iter()
            .enumerate()
            .map(|(i, a)| {
                let e = EulerZXZ::from_tool_axis(a.tool_axis);
                notes.push(format!(
                    "Setup {}: tool axis ({:.3}, {:.3}, {:.3}) covers {:.1}% of area, {}{:.3} {}{:.3}",
                    i + 1,
                    a.tool_axis.x,
                    a.tool_axis.y,
                    a.tool_axis.z,
                    a.gain * 100.0,
                    machine.kinematics.primary.name,
                    a.solution.primary,
                    machine.kinematics.secondary.name,
                    a.solution.secondary
                ));
                Setup { name: setup_name(a.tool_axis, i), enabled: true, origin: [0.0; 3], euler: e, operations: self.default_ops() }
            })
            .collect();
        notes
    }
}

pub fn setup_name(d: DVec3, i: usize) -> String {
    let named = [
        (DVec3::Z, "TOP"),
        (DVec3::X, "RIGHT +X"),
        (-DVec3::X, "LEFT -X"),
        (DVec3::Y, "BACK +Y"),
        (-DVec3::Y, "FRONT -Y"),
        (-DVec3::Z, "BOTTOM"),
    ];
    for (v, n) in named {
        if v.dot(d) > 0.9999 {
            return n.to_string();
        }
    }
    format!("PLANE {}", i + 1)
}

/// The part placed in WCS, with its stock.
pub struct Part {
    pub mesh: Mesh,
    pub bvh: Bvh,
    /// Fixture block (WCS), collision only.
    pub fixture: Mesh,
    pub stock_lo: DVec3,
    pub stock_hi: DVec3,
    /// Translation applied to the STL to bring it into WCS.
    pub stl_to_wcs: DVec3,
}

impl Part {
    pub fn new(mesh_stl: &Mesh, p: &Project) -> Part {
        let (lo, hi) = mesh_stl.bbox();
        let s = &p.stock;
        let slo = lo - DVec3::new(s.margin_xy, s.margin_xy, s.margin_bottom);
        let shi = hi + DVec3::new(s.margin_xy, s.margin_xy, s.margin_top);
        let c = (slo + shi) * 0.5;
        let origin = match p.wcs_origin {
            WcsOrigin::StockTopCenter => DVec3::new(c.x, c.y, shi.z),
            WcsOrigin::StockBottomCenter => DVec3::new(c.x, c.y, slo.z),
            WcsOrigin::StockTopFrontLeft => DVec3::new(slo.x, slo.y, shi.z),
            WcsOrigin::StlOrigin => DVec3::ZERO,
        };
        let shift = -origin;
        let mesh = mesh_stl.translated(shift);
        let bvh = Bvh::new(&mesh.tris);
        let (stock_lo, stock_hi) = (slo + shift, shi + shift);
        let fixture = if p.fixture.enabled {
            let f = &p.fixture;
            let top = f.top_z.unwrap_or(stock_lo.z);
            let m = DVec3::new(f.xy_margin, f.xy_margin, 0.0);
            let lo = DVec3::new(stock_lo.x, stock_lo.y, top - f.height.max(1.0)) - m;
            let hi = DVec3::new(stock_hi.x, stock_hi.y, top) + m;
            let mut t = Vec::new();
            crate::mesh::primitives::cuboid(lo, hi, &mut t);
            Mesh::from_tris(t)
        } else {
            Mesh::default()
        };
        Part { mesh, bvh, fixture, stock_lo, stock_hi, stl_to_wcs: shift }
    }

    pub fn auto_resolution(&self) -> f64 {
        let ext = (self.stock_hi - self.stock_lo).max_element();
        (ext / 450.0).clamp(0.08, 0.5)
    }

    pub fn auto_voxel(&self) -> f64 {
        let ext = (self.stock_hi - self.stock_lo).max_element();
        (ext / 160.0).clamp(0.2, 3.0)
    }
}

pub struct SetupResult {
    pub frame: Frame,
    pub solution: Option<RotarySolution>,
}

pub struct OpResult {
    pub setup: usize,
    pub op: usize,
    pub toolpath: Toolpath,
    pub tool: Tool,
}

pub struct GenResult {
    pub setups: Vec<SetupResult>,
    pub ops: Vec<OpResult>,
    /// Which setup machines each face (WCS mesh order).
    pub face_setup: Vec<Option<usize>>,
    pub gcode: String,
    pub warnings: Vec<String>,
    pub stock_remaining: f64,
}

pub fn generate(
    project: &Project,
    machine: &MachineConfig,
    part: &Part,
    progress: &(dyn Fn(f32, &str) + Sync),
    cancel: &AtomicBool,
) -> Result<GenResult> {
    let mut warnings = Vec::new();
    let res = if project.settings.resolution > 0.0 { project.settings.resolution } else { part.auto_resolution() };
    let vox = if project.settings.voxel > 0.0 { project.settings.voxel } else { part.auto_voxel() };
    let mut stock = VoxelStock::new_box(part.stock_lo, part.stock_hi, vox);

    let active: Vec<usize> = (0..project.setups.len()).filter(|&i| project.setups[i].enabled).collect();
    let mut setup_results = Vec::new();
    for s in &project.setups {
        let frame = s.frame();
        let sol = machine.kinematics.solve(frame.tool_axis());
        if s.enabled && sol.is_none() {
            warnings.push(format!(
                "{}: tool axis ({:.3},{:.3},{:.3}) is OUT OF REACH for {} - G53.1 would alarm",
                s.name,
                frame.tool_axis().x,
                frame.tool_axis().y,
                frame.tool_axis().z,
                machine.name
            ));
        }
        setup_results.push(SetupResult { frame, solution: sol });
    }

    progress(0.02, "Assigning surfaces to setups");
    let axes: Vec<DVec3> = active.iter().map(|&i| setup_results[i].frame.tool_axis()).collect();
    // Assignment allows walls at 90° (finished with the side of the cutter);
    // the most face-on setup wins.
    let assign_active = setups::assign_faces(&part.mesh, &part.bvh, &axes, 90.0);
    let face_setup: Vec<Option<usize>> = assign_active.iter().map(|a| a.map(|k| active[k])).collect();
    // Downward-facing faces (the bottom on the fixture) are excluded from the statistic.
    let zmin = part.mesh.bbox().0.z;
    let considered = |i: usize| !setups::is_fixture_face(&part.mesh, i, zmin);
    let total: f64 = (0..part.mesh.tris.len()).filter(|&i| considered(i)).map(|i| part.mesh.areas[i]).sum();
    let unassigned: f64 = (0..part.mesh.tris.len()).filter(|&i| considered(i) && face_setup[i].is_none()).map(|i| part.mesh.areas[i]).sum();
    let frac = unassigned / total.max(1e-9);
    if frac > 0.01 && !active.is_empty() {
        warnings.push(format!(
            "{:.1}% of the surface (excluding the fixture face) is not reachable from any enabled setup",
            frac * 100.0
        ));
    }

    let total_ops: usize = active.iter().map(|&i| project.setups[i].operations.iter().filter(|o| o.enabled).count()).sum();
    let mut done = 0usize;
    let mut results = Vec::new();
    let mut drilled: Vec<WorldHole> = Vec::new();
    for &si in &active {
        let s = &project.setups[si];
        let frame = setup_results[si].frame;
        let tris: Vec<[DVec3; 3]> = part.mesh.tris.iter().chain(&part.fixture.tris).map(|t| t.map(|p| frame.to_local(p))).collect();
        let normals: Vec<DVec3> = part.mesh.normals.iter().chain(&part.fixture.normals).map(|n| frame.dir_to_local(*n)).collect();
        let assigned: Vec<bool> = face_setup.iter().map(|a| *a == Some(si)).collect();
        let ctx = OpContext {
            frame,
            tris: &tris,
            normals: &normals,
            n_part: part.mesh.tris.len(),
            assigned: &assigned,
            stock_lo: part.stock_lo,
            stock_hi: part.stock_hi,
            resolution: res,
            cl_cache: Default::default(),
        };
        for (oi, op) in s.operations.iter().enumerate() {
            if !op.enabled {
                continue;
            }
            if cancel.load(Ordering::Relaxed) {
                anyhow::bail!("cancelled");
            }
            progress(0.05 + 0.9 * done as f32 / total_ops.max(1) as f32, &format!("{} · {}", s.name, op.name));
            let Some(tool) = project.tool(op.tool) else {
                warnings.push(format!("{} / {}: tool T{} not in tool list - skipped", s.name, op.name, op.tool));
                continue;
            };
            if op.kind == OpKind::Drill && tool.kind != ToolKind::Drill {
                warnings.push(format!("{} / {}: drilling with a non-drill tool T{}", s.name, op.name, tool.number));
            }
            let out = ops::run(&ctx, op, tool, &mut stock, &mut drilled);
            warnings.extend(out.warnings.into_iter().map(|w| format!("{}: {}", s.name, w)));
            if let (true, Some(sol)) = (machine.travel_check.enabled, setup_results[si].solution) {
                travel_check(machine, sol, &frame, &out.toolpath, tool, &s.name, &op.name, &mut warnings);
            }
            results.push(OpResult { setup: si, op: oi, toolpath: out.toolpath, tool: tool.clone() });
            done += 1;
        }
    }

    progress(0.97, "Posting G-code");
    let post_ops: Vec<PostOp> = results
        .iter()
        .map(|r| {
            let s = &project.setups[r.setup];
            PostOp {
                setup_name: &s.name,
                origin: DVec3::from(s.origin),
                euler: s.euler,
                solution: setup_results[r.setup].solution,
                op: &s.operations[r.op],
                tool: &r.tool,
                toolpath: &r.toolpath,
            }
        })
        .collect();
    let gcode = post::fanuc(machine, &project.name, &post_ops);
    progress(1.0, "Done");
    Ok(GenResult {
        setups: setup_results,
        ops: results,
        face_setup,
        gcode,
        warnings,
        stock_remaining: stock.remaining_fraction(),
    })
}

#[allow(clippy::too_many_arguments)]
fn travel_check(
    m: &MachineConfig,
    sol: RotarySolution,
    frame: &Frame,
    tp: &Toolpath,
    tool: &Tool,
    sname: &str,
    oname: &str,
    warnings: &mut Vec<String>,
) {
    let mut lo = DVec3::splat(f64::INFINITY);
    let mut hi = DVec3::splat(f64::NEG_INFINITY);
    let pts = tp.moves.iter().map(|m| m.p).chain(tp.holes.iter().flat_map(|h| [DVec3::new(h.x, h.y, h.bottom), DVec3::new(h.x, h.y, tp.clearance_z)]));
    for p in pts {
        let q = machine_position(m, sol, frame.to_world(p), tool.length);
        lo = lo.min(q);
        hi = hi.max(q);
    }
    for (k, ax) in m.linear.iter().take(3).enumerate() {
        if lo[k] < ax.min - 1e-6 || hi[k] > ax.max + 1e-6 {
            warnings.push(format!(
                "{sname} / {oname}: {} travel {:.1}..{:.1} exceeds limits {:.1}..{:.1}",
                ax.name, lo[k], hi[k], ax.min, ax.max
            ));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(name: &str) -> std::path::PathBuf {
        std::env::temp_dir().join(format!("tiltcam-{}-{name}", std::process::id()))
    }

    fn sample() -> Project {
        let mut p = Project::default();
        let ops = p.default_ops();
        p.setups.push(Setup { name: "TOP".into(), enabled: true, origin: [0.0; 3], euler: EulerZXZ::default(), operations: ops.clone() });
        p.setups.push(Setup { name: "TILT".into(), enabled: false, origin: [1.0, 2.0, 3.0], euler: EulerZXZ::new(90.0, 30.0, 0.0), operations: ops[..1].to_vec() });
        p
    }

    #[test]
    fn import_setups_from_project_file() {
        let src = sample();
        let path = tmp("project.toml");
        std::fs::write(&path, toml::to_string(&src).unwrap()).unwrap();
        let mut dst = Project { tools: vec![], ..Default::default() };
        let (n, _) = dst.import_setups(&path, true).unwrap();
        assert_eq!(n, src.setups.len());
        assert_eq!(dst.setups.len(), src.setups.len());
        assert_eq!(dst.tools.len(), src.tools.len());
    }

    #[test]
    fn setups_round_trip() {
        let src = sample();
        let path = tmp("setups.toml");
        assert_eq!(src.export_setups(&path, None).unwrap(), 2);

        // Into an empty project with no tools: everything comes across.
        let mut dst = Project { tools: vec![], ..Default::default() };
        let (n, notes) = dst.import_setups(&path, true).unwrap();
        assert_eq!(n, 2);
        assert_eq!(dst.setups.len(), 2);
        assert_eq!(dst.setups[1].origin, [1.0, 2.0, 3.0]);
        assert!(!dst.setups[1].enabled);
        assert!((dst.setups[1].euler.j - 30.0).abs() < 1e-12);
        assert_eq!(dst.tools.len(), 3, "{notes:?}");
        assert_eq!(dst.setups[0].operations.len(), src.setups[0].operations.len());

        // Adding again renames; a conflicting tool keeps the project's.
        dst.tools[0].diameter = 12.0;
        dst.wcs_origin = WcsOrigin::StockBottomCenter;
        let (_, notes) = dst.import_setups(&path, false).unwrap();
        assert_eq!(dst.setups.len(), 4);
        assert_eq!(dst.setups[2].name, "TOP (2)");
        assert_eq!(dst.tools[0].diameter, 12.0);
        let all = notes.join("|");
        assert!(all.contains("T1 differs") && all.contains("WCS origin") && all.contains("Renamed"), "{all}");

        // Exporting a selection carries only the tools it uses.
        src.export_setups(&path, Some(&[1])).unwrap();
        let f: SetupsFile = toml::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
        assert_eq!(f.setups.len(), 1);
        assert_eq!(f.tools.iter().map(|t| t.number).collect::<Vec<_>>(), vec![src.setups[1].operations[0].tool]);

        // Something that is neither a setups file nor a project is refused.
        std::fs::write(&path, "name = 1\n").unwrap();
        let e = Project::default().import_setups(&path, true).unwrap_err();
        assert!(format!("{e:#}").contains("neither a setups file nor a TiltCAM project"), "{e:#}");
        let _ = std::fs::remove_file(&path);
    }
}
