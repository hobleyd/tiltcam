//! Machine simulation: interpret a Fanuc G68.2 program the way the control
//! would, then cut a voxel model of the stock with the real tool shapes.
//!
//! It works from the G-code text, not from the toolpaths that produced it, so
//! what it checks is the program the machine will actually run, post included:
//! G68.2 frames, G53.1 tool-axis changes, G43 and the G81/G83 cycles.
//!
//! The stock is a voxel grid (stock box, plus the top of the fixture block).
//! Voxels whose centres lie inside the part by more than a small margin are
//! marked as part, so removing one is a gouge. A segment's swept volume is
//! tested exactly per voxel centre for flat cylinders, ball ends (capsules)
//! and drill points, and each tool is split into zones: the flutes cut, the
//! shank and holder only collide. Reported events: gouges, rapids into
//! material, feeding with the spindle stopped, shank/holder collisions, and
//! any contact with the fixture.

use crate::frame::{EulerZXZ, Frame};
use crate::kinematics::RotarySolution;
use crate::machine::MachineConfig;
use crate::mesh::Mesh;
use crate::ops::{Tool, ToolKind};
use glam::DVec3;
use std::collections::HashMap;

// ===================================================================
// Program
// ===================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SimMoveKind {
    Rapid,
    Feed,
}

/// One straight move of the tool tip, in WCS.
#[derive(Clone, Debug)]
pub struct SimMove {
    pub kind: SimMoveKind,
    pub a: DVec3,
    pub b: DVec3,
    /// Tool axis in WCS, unit, pointing from the tip up the tool.
    pub axis: DVec3,
    pub tool: Option<u32>,
    pub spindle: bool,
    /// mm/min actually used for timing.
    pub rate: f64,
    /// 0-based program line.
    pub line: usize,
    /// Index into `Program::planes` of the G68.2 plane in force.
    pub plane: Option<usize>,
    /// Seconds from program start.
    pub t0: f64,
    pub dur: f64,
}

impl SimMove {
    pub fn at(&self, f: f64) -> DVec3 {
        self.a + (self.b - self.a) * f
    }
}

/// A G68.2 plane and the rotary pose its G53.1 commands.
#[derive(Clone, Debug)]
pub struct Plane {
    pub line: usize,
    pub frame: Frame,
    /// The `(OP ...)` comment before it, if any.
    pub label: String,
    pub solution: Option<RotarySolution>,
    /// Text of the `(EXPECT ...)` comment after it, if any.
    pub expected: Option<String>,
}

/// Tool geometry the simulation needs.
#[derive(Clone, Copy, Debug)]
pub struct SimTool {
    pub number: u32,
    pub kind: ToolKind,
    pub diameter: f64,
    pub flute_length: f64,
    pub stickout: f64,
    pub holder_diameter: f64,
}

impl From<&Tool> for SimTool {
    fn from(t: &Tool) -> Self {
        SimTool {
            number: t.number,
            kind: t.kind,
            diameter: t.diameter,
            flute_length: t.flute_length,
            stickout: t.stickout,
            holder_diameter: t.holder_diameter,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Program {
    pub moves: Vec<SimMove>,
    pub planes: Vec<Plane>,
    /// Problems found while interpreting: (line, message).
    pub notes: Vec<(usize, String)>,
    pub total_time: f64,
    /// Tools described in the header comments (`(T1 D10. FLAT ENDMILL ...)`).
    pub header_tools: HashMap<u32, SimTool>,
    /// The program text, one entry per line.
    pub lines: Vec<String>,
}

impl Program {
    /// Index of the move running at `t` seconds.
    pub fn move_at(&self, t: f64) -> Option<usize> {
        if self.moves.is_empty() {
            return None;
        }
        let i = self.moves.partition_point(|m| m.t0 + m.dur <= t);
        Some(i.min(self.moves.len() - 1))
    }
}

/// Default rapid rate when the machine file gives none, mm/min.
pub const DEFAULT_RAPID: f64 = 15000.0;

fn parse_header_tool(c: &str) -> Option<SimTool> {
    // "T1 D10. FLAT ENDMILL - ..."
    let mut it = c.split_whitespace();
    let t = it.next()?.strip_prefix('T')?.parse::<u32>().ok()?;
    let d = it.next()?.strip_prefix('D')?.parse::<f64>().ok()?;
    let kind = match it.next()? {
        "FLAT" => ToolKind::FlatEndMill,
        "BALL" => ToolKind::BallEndMill,
        "DRILL" => ToolKind::Drill,
        _ => return None,
    };
    let flute = (d * 3.0).max(10.0);
    Some(SimTool { number: t, kind, diameter: d, flute_length: flute, stickout: flute + 10.0, holder_diameter: 0.0 })
}

struct Block {
    words: Vec<(char, f64)>,
    comments: Vec<String>,
}

fn parse_block(line: &str) -> Block {
    let mut words = Vec::new();
    let mut comments = Vec::new();
    let mut chars = line.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '(' {
            let mut s = String::new();
            for d in chars.by_ref() {
                if d == ')' {
                    break;
                }
                s.push(d);
            }
            comments.push(s.trim().to_string());
        } else if c == ';' {
            comments.push(chars.by_ref().collect::<String>().trim().to_string());
        } else if c.is_ascii_alphabetic() {
            let mut num = String::new();
            while let Some(&d) = chars.peek() {
                if d.is_ascii_digit() || d == '.' || d == '-' || d == '+' {
                    num.push(d);
                    chars.next();
                } else if d == ' ' && num.is_empty() {
                    chars.next();
                } else {
                    break;
                }
            }
            if let Ok(v) = num.parse::<f64>() {
                words.push((c.to_ascii_uppercase(), v));
            }
        }
    }
    Block { words, comments }
}

fn is_code(v: f64, code: f64) -> bool {
    (v - code).abs() < 1e-6
}

struct Cycle {
    kind: u32,
    r: f64,
    z: f64,
    q: f64,
    initial: f64,
}

/// Interpret a program. Positions are tool-tip positions in WCS (G54).
pub fn interpret(gcode: &str, machine: &MachineConfig, stock_lo: DVec3, stock_hi: DVec3, rapid_rate: f64) -> Program {
    let mut prog = Program { lines: gcode.lines().map(|l| l.to_string()).collect(), ..Default::default() };
    let corners: Vec<DVec3> = (0..8)
        .map(|i| DVec3::new(if i & 1 == 0 { stock_lo.x } else { stock_hi.x }, if i & 2 == 0 { stock_lo.y } else { stock_hi.y }, if i & 4 == 0 { stock_lo.z } else { stock_hi.z }))
        .collect();
    let centre = (stock_lo + stock_hi) * 0.5;
    // Machine Z home, as a height along the tool axis.
    let home_h = |axis: DVec3| corners.iter().map(|c| c.dot(axis)).fold(f64::NEG_INFINITY, f64::max) + 50.0;
    let at_home = |p: DVec3, axis: DVec3| p.dot(axis) >= home_h(axis) - 1e-6;
    let home_above = |p: DVec3, axis: DVec3| p + axis * (home_h(axis) - p.dot(axis));

    let mut abs = true;
    let mut motion: u32 = 0;
    let mut feed = 0.0f64;
    let mut spindle = false;
    let mut tool_sel: Option<u32> = None;
    let mut tool: Option<u32> = None;
    let mut g43: Option<u32> = None;
    let mut frame: Option<Frame> = None;
    let mut plane: Option<usize> = None;
    let mut axis = DVec3::Z;
    let mut pos = home_above(centre, axis);
    let mut cycle: Option<Cycle> = None;
    let mut g98 = true;
    let mut t = 0.0f64;
    let mut op_label = String::new();
    let mut noted_misaligned = false;
    let mut noted_unknown: Vec<String> = Vec::new();

    let note = |prog: &mut Program, line: usize, msg: String| {
        if prog.notes.len() < 500 {
            prog.notes.push((line, msg));
        }
    };

    for (ln, raw) in gcode.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with('%') || line.starts_with('/') {
            continue;
        }
        let b = parse_block(line);
        for c in &b.comments {
            if let Some(tl) = parse_header_tool(c) {
                prog.header_tools.entry(tl.number).or_insert(tl);
            }
            if c.starts_with("OP ") {
                op_label = c.clone();
            }
            if let Some(e) = c.strip_prefix("EXPECT ")
                && let Some(p) = plane
            {
                prog.planes[p].expected = Some(e.to_string());
            }
        }
        if b.words.first().is_some_and(|w| w.0 == 'O' || w.0 == 'N') && b.words.len() == 1 {
            continue;
        }
        let word = |c: char| b.words.iter().find(|w| w.0 == c).map(|w| w.1);
        let gs: Vec<f64> = b.words.iter().filter(|w| w.0 == 'G').map(|w| w.1).collect();
        let ms: Vec<f64> = b.words.iter().filter(|w| w.0 == 'M').map(|w| w.1).collect();
        let has_g = |c: f64| gs.iter().any(|&g| is_code(g, c));
        if let Some(f) = word('F') {
            feed = f;
        }
        if let Some(tn) = word('T') {
            tool_sel = Some(tn as u32);
        }
        let mut consumed_axes = false;
        let mut end = false;

        for &g in &gs {
            let gi = (g * 10.0).round() as i64;
            match gi {
                0 => motion = 0,
                10 => motion = 1,
                900 => abs = true,
                910 => abs = false,
                980 => g98 = true,
                990 => g98 = false,
                800 => {
                    cycle = None;
                    motion = 0;
                }
                810 | 830 => {
                    motion = (gi / 10) as u32;
                    let cur = frame.unwrap_or_else(Frame::identity).to_local(pos);
                    let prev = cycle.take();
                    cycle = Some(Cycle {
                        kind: motion,
                        r: word('R').or(prev.as_ref().map(|c| c.r)).unwrap_or(cur.z),
                        z: word('Z').or(prev.as_ref().map(|c| c.z)).unwrap_or(cur.z),
                        q: word('Q').or(prev.as_ref().map(|c| c.q)).unwrap_or(0.0),
                        initial: prev.map(|c| c.initial).unwrap_or(cur.z),
                    });
                }
                430 => {
                    let h = word('H').map(|h| h as u32);
                    if h != tool {
                        note(&mut prog, ln, format!("G43 H{} does not match the tool in the spindle (T{})", h.unwrap_or(0), tool.unwrap_or(0)));
                    }
                    g43 = h;
                }
                490 => g43 = None,
                690 => {
                    frame = None;
                    plane = None;
                }
                682 => {
                    let o = DVec3::new(word('X').unwrap_or(0.0), word('Y').unwrap_or(0.0), word('Z').unwrap_or(0.0));
                    let e = EulerZXZ::new(word('I').unwrap_or(0.0), word('J').unwrap_or(0.0), word('K').unwrap_or(0.0));
                    let f = Frame::new(o, e);
                    frame = Some(f);
                    prog.planes.push(Plane { line: ln, frame: f, label: op_label.clone(), solution: None, expected: None });
                    plane = Some(prog.planes.len() - 1);
                    consumed_axes = true;
                }
                531 => {
                    let Some(f) = frame else {
                        note(&mut prog, ln, "G53.1 without an active G68.2".into());
                        continue;
                    };
                    if !at_home(pos, axis) {
                        note(&mut prog, ln, "G53.1 with the tool not retracted to Z home: the rotaries swing with the tool near the part".into());
                    }
                    axis = f.tool_axis();
                    let sol = machine.kinematics.solve(axis);
                    if sol.is_none() {
                        note(&mut prog, ln, "G53.1: this tool axis is outside the rotary limits".into());
                    }
                    if let Some(p) = plane {
                        prog.planes[p].solution = sol;
                    }
                    pos = home_above(centre, axis);
                    noted_misaligned = false;
                }
                280 => {
                    consumed_axes = true;
                    if word('Z').is_some() {
                        pos = pos + axis * (home_h(axis) - pos.dot(axis)).max(0.0);
                    }
                    let rot_names = [machine.kinematics.primary.name.as_str(), machine.kinematics.secondary.name.as_str()];
                    let rot = b.words.iter().any(|w| rot_names.iter().any(|n| n.starts_with(w.0)));
                    if rot {
                        if !at_home(pos, axis) {
                            note(&mut prog, ln, "rotaries homed with the tool not retracted".into());
                        }
                        axis = DVec3::Z;
                        pos = home_above(centre, axis);
                    }
                }
                530 => {
                    consumed_axes = true;
                    if word('X').is_some() || word('Y').is_some() || word('Z').is_some() {
                        note(&mut prog, ln, "G53 machine-coordinate move not simulated".into());
                    }
                }
                170 | 180 | 190 | 210 | 400 | 540 | 940 => {}
                _ => {
                    let s = format!("G{}", crate::post::fnum(g, 3));
                    if !noted_unknown.contains(&s) {
                        note(&mut prog, ln, format!("{s} not simulated"));
                        noted_unknown.push(s);
                    }
                }
            }
        }
        for &m in &ms {
            match m.round() as i64 {
                3 | 4 => spindle = true,
                5 => spindle = false,
                6 => {
                    if !at_home(pos, axis) {
                        note(&mut prog, ln, "tool change with the tool not retracted to Z home".into());
                    }
                    tool = tool_sel;
                    spindle = false;
                }
                2 | 30 => end = true,
                0 | 1 | 7 | 8 | 9 => {}
                other => {
                    let s = format!("M{other}");
                    if !noted_unknown.contains(&s) {
                        note(&mut prog, ln, format!("{s} ignored"));
                        noted_unknown.push(s);
                    }
                }
            }
        }

        let has_axis = ['X', 'Y', 'Z'].iter().any(|&c| word(c).is_some());
        if has_axis && !consumed_axes && !has_g(28.0) {
            let f = frame.unwrap_or_else(Frame::identity);
            if frame.is_some() && (f.tool_axis() - axis).length() > 1e-6 && !noted_misaligned {
                note(&mut prog, ln, "moving in a G68.2 plane the tool isn't aligned with (missing G53.1?)".into());
                noted_misaligned = true;
            }
            let mut local = f.to_local(pos);
            let set = |c: char, v: &mut f64| {
                if let Some(w) = word(c) {
                    *v = if abs { w } else { *v + w };
                }
            };
            let mut push = |prog: &mut Program, pos: &mut DVec3, to: DVec3, kind: SimMoveKind, line: usize| {
                let len = (to - *pos).length();
                if len < 1e-9 {
                    return;
                }
                let rate = match kind {
                    SimMoveKind::Rapid => rapid_rate,
                    SimMoveKind::Feed => feed.max(1.0),
                };
                let dur = len / rate * 60.0;
                prog.moves.push(SimMove { kind, a: *pos, b: to, axis, tool, spindle, rate, line, plane, t0: t, dur });
                t += dur;
                *pos = to;
            };
            match (motion, cycle.as_ref()) {
                (81 | 83, Some(c)) => {
                    set('X', &mut local.x);
                    set('Y', &mut local.y);
                    let top = f.to_local(pos).z;
                    push(&mut prog, &mut pos, f.to_world(DVec3::new(local.x, local.y, top)), SimMoveKind::Rapid, ln);
                    let at = |z: f64| f.to_world(DVec3::new(local.x, local.y, z));
                    push(&mut prog, &mut pos, at(c.r), SimMoveKind::Rapid, ln);
                    if c.kind == 83 && c.q > 0.0 {
                        let mut d = c.r;
                        loop {
                            let next = (d - c.q).max(c.z);
                            if d < c.r {
                                push(&mut prog, &mut pos, at(d + 1.0), SimMoveKind::Rapid, ln);
                            }
                            push(&mut prog, &mut pos, at(next), SimMoveKind::Feed, ln);
                            push(&mut prog, &mut pos, at(c.r), SimMoveKind::Rapid, ln);
                            if next <= c.z + 1e-9 {
                                break;
                            }
                            d = next;
                        }
                    } else {
                        push(&mut prog, &mut pos, at(c.z), SimMoveKind::Feed, ln);
                        push(&mut prog, &mut pos, at(c.r), SimMoveKind::Rapid, ln);
                    }
                    if g98 {
                        push(&mut prog, &mut pos, at(c.initial.max(c.r)), SimMoveKind::Rapid, ln);
                    }
                }
                _ => {
                    set('X', &mut local.x);
                    set('Y', &mut local.y);
                    set('Z', &mut local.z);
                    let kind = if motion == 1 { SimMoveKind::Feed } else { SimMoveKind::Rapid };
                    if kind == SimMoveKind::Feed && g43.is_none() {
                        note(&mut prog, ln, "feed move without tool length compensation (G43)".into());
                    }
                    push(&mut prog, &mut pos, f.to_world(local), kind, ln);
                }
            }
        }
        if end {
            break;
        }
    }
    prog.total_time = t;
    prog
}

// ===================================================================
// Voxel stock
// ===================================================================

pub const EMPTY: u8 = 0;
pub const STOCK: u8 = 1;
pub const PART: u8 = 2;
pub const FIXTURE: u8 = 3;
/// `cut` value of a part voxel that was removed.
pub const GOUGE: u8 = 255;
pub const CHUNK: usize = 16;

/// Region swept by one zone of a tool, relative to the tip along the axis.
#[derive(Clone, Copy, Debug)]
pub enum Zone {
    /// Cylinder of radius `r` from `z0` to `z1` above the tip.
    Cyl { r: f64, z0: f64, z1: f64 },
    /// Sphere of radius `r` centred `zc` above the tip.
    Sphere { r: f64, zc: f64 },
    /// Drill: point of height `hc`, then a cylinder up to `z1`.
    Point { r: f64, hc: f64, z1: f64 },
}

impl Zone {
    fn radius(&self) -> f64 {
        match *self {
            Zone::Cyl { r, .. } | Zone::Sphere { r, .. } | Zone::Point { r, .. } => r,
        }
    }
    fn z_range(&self) -> (f64, f64) {
        match *self {
            Zone::Cyl { z0, z1, .. } => (z0, z1),
            Zone::Sphere { r, zc } => (zc - r, zc + r),
            Zone::Point { z1, .. } => (0.0, z1),
        }
    }
    /// The same zone grown by `d` in every direction (chunk culling).
    fn inflated(&self, d: f64) -> Zone {
        match *self {
            Zone::Cyl { r, z0, z1 } => Zone::Cyl { r: r + d, z0: z0 - d, z1: z1 + d },
            Zone::Sphere { r, zc } => Zone::Sphere { r: r + d, zc },
            Zone::Point { r, z1, .. } => Zone::Cyl { r: r + d, z0: -d, z1: z1 + d },
        }
    }
    /// Does the zone, swept by `dl` (local displacement), contain local point `q`?
    fn contains(&self, q: DVec3, dl: DVec3) -> bool {
        match *self {
            Zone::Cyl { r, z0, z1 } => swept_cyl(q, dl, r, z0, z1),
            Zone::Sphere { r, zc } => {
                let qc = q - DVec3::new(0.0, 0.0, zc);
                let dd = dl.length_squared();
                let t = if dd > 1e-18 { (qc.dot(dl) / dd).clamp(0.0, 1.0) } else { 0.0 };
                (qc - dl * t).length_squared() <= r * r
            }
            Zone::Point { r, hc, z1 } => {
                if dl.x * dl.x + dl.y * dl.y > 1e-12 {
                    return swept_cyl(q, dl, r, 0.0, z1);
                }
                let rho = (q.x * q.x + q.y * q.y).sqrt();
                if rho > r {
                    return false;
                }
                z_interval(q.z, dl.z, rho * hc / r.max(1e-9), z1, 0.0, 1.0)
            }
        }
    }
}

/// Exists t in [t0, t1] with z0 <= qz - t*dz <= z1?
fn z_interval(qz: f64, dz: f64, z0: f64, z1: f64, t0: f64, t1: f64) -> bool {
    if dz.abs() < 1e-12 {
        return qz >= z0 && qz <= z1 && t0 <= t1;
    }
    let (a, b) = ((qz - z1) / dz, (qz - z0) / dz);
    let (lo, hi) = if a < b { (a, b) } else { (b, a) };
    t0.max(lo) <= t1.min(hi)
}

/// Exact test: is `q` inside a cylinder (axis = local Z, radius r, z0..z1
/// above the tip) swept from the origin by `d`?
fn swept_cyl(q: DVec3, d: DVec3, r: f64, z0: f64, z1: f64) -> bool {
    let a = d.x * d.x + d.y * d.y;
    let b = q.x * d.x + q.y * d.y;
    let c = q.x * q.x + q.y * q.y - r * r;
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    if a < 1e-12 {
        if c > 0.0 {
            return false;
        }
    } else {
        let disc = b * b - a * c;
        if disc < 0.0 {
            return false;
        }
        let s = disc.sqrt();
        t0 = t0.max((b - s) / a);
        t1 = t1.min((b + s) / a);
        if t0 > t1 {
            return false;
        }
    }
    z_interval(q.z, d.z, z0, z1, t0, t1)
}

/// What one sweep touched, in voxels.
#[derive(Clone, Copy, Debug, Default)]
pub struct Touch {
    pub stock: u32,
    pub part: u32,
    pub fixture: u32,
}

#[derive(Clone)]
pub struct VoxelSim {
    pub lo: DVec3,
    pub h: f64,
    pub n: [usize; 3],
    class: Vec<u8>,
    /// 0 = still there; else who removed it (plane index + 1), or GOUGE.
    cut: Vec<u8>,
    nc: [usize; 3],
    chunk_solid: Vec<u32>,
    dirty: Vec<bool>,
    pub stock_voxels: usize,
    pub removed: usize,
    pub gouged: usize,
}

/// Voxel size for a grid of about `target` voxels over the box.
pub fn auto_voxel(lo: DVec3, hi: DVec3, target: f64) -> f64 {
    let e = (hi - lo).max(DVec3::splat(1.0));
    ((e.x * e.y * e.z) / target).cbrt().max(0.05)
}

impl VoxelSim {
    /// `fixture`: the fixture block's box, only its top 15 mm is modelled.
    pub fn new(stock_lo: DVec3, stock_hi: DVec3, fixture: Option<(DVec3, DVec3)>, part: &Mesh, h: f64) -> VoxelSim {
        let mut lo = stock_lo;
        let mut hi = stock_hi;
        let fixture = fixture.map(|(flo, fhi)| (DVec3::new(flo.x, flo.y, flo.z.max(fhi.z - 15.0)), fhi));
        if let Some((flo, fhi)) = fixture {
            lo = lo.min(flo);
            hi = hi.max(fhi);
        }
        let n = [0, 1, 2].map(|k| (((hi[k] - lo[k]) / h).ceil() as usize).max(1));
        let nc = n.map(|v| v.div_ceil(CHUNK));
        let total = n[0] * n[1] * n[2];
        let mut class = vec![EMPTY; total];
        let inside = |p: DVec3, a: DVec3, b: DVec3| p.x >= a.x && p.x <= b.x && p.y >= a.y && p.y <= b.y && p.z >= a.z && p.z <= b.z;
        let mut stock_voxels = 0;
        for k in 0..n[2] {
            for j in 0..n[1] {
                for i in 0..n[0] {
                    let c = lo + (DVec3::new(i as f64, j as f64, k as f64) + 0.5) * h;
                    let idx = i + n[0] * (j + n[1] * k);
                    if let Some((flo, fhi)) = fixture
                        && inside(c, flo, fhi)
                    {
                        class[idx] = FIXTURE;
                    } else if inside(c, stock_lo, stock_hi) {
                        class[idx] = STOCK;
                        stock_voxels += 1;
                    }
                }
            }
        }
        let mut v = VoxelSim {
            lo,
            h,
            n,
            class,
            cut: vec![0; total],
            nc,
            chunk_solid: vec![0; nc[0] * nc[1] * nc[2]],
            dirty: vec![true; nc[0] * nc[1] * nc[2]],
            stock_voxels,
            removed: 0,
            gouged: 0,
        };
        v.mark_part(part, (0.5 * h).max(0.05));
        for k in 0..n[2] {
            for j in 0..n[1] {
                for i in 0..n[0] {
                    if v.class[v.idx(i, j, k)] != EMPTY {
                        let c = v.chunk_of(i, j, k);
                        v.chunk_solid[c] += 1;
                    }
                }
            }
        }
        v
    }

    #[inline]
    fn idx(&self, i: usize, j: usize, k: usize) -> usize {
        i + self.n[0] * (j + self.n[1] * k)
    }
    #[inline]
    fn chunk_of(&self, i: usize, j: usize, k: usize) -> usize {
        i / CHUNK + self.nc[0] * (j / CHUNK + self.nc[1] * (k / CHUNK))
    }
    pub fn chunk_count(&self) -> usize {
        self.chunk_solid.len()
    }
    #[inline]
    fn present(&self, idx: usize) -> bool {
        self.class[idx] != EMPTY && self.cut[idx] == 0
    }

    /// Mark stock voxels lying inside the part by more than `margin` along
    /// all three axes (parity of crossings along axis-aligned columns).
    fn mark_part(&mut self, part: &Mesh, margin: f64) {
        let n = self.n;
        let h = self.h;
        let mut deep = vec![0u8; self.class.len()];
        for axis in 0..3 {
            let (u, v) = match axis {
                0 => (1, 2),
                1 => (0, 2),
                _ => (0, 1),
            };
            let (nu, nv) = (n[u], n[v]);
            let mut cols: Vec<Vec<f64>> = vec![Vec::new(); nu * nv];
            // A tiny irrational offset keeps column centres off shared edges.
            let ju = h * 1.37e-5;
            let jv = h * 2.71e-5;
            for t in &part.tris {
                let (pu, pv, pw) = (t.map(|p| p[u]), t.map(|p| p[v]), t.map(|p| p[axis]));
                let umin = pu.iter().cloned().fold(f64::INFINITY, f64::min);
                let umax = pu.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
                let vmin = pv.iter().cloned().fold(f64::INFINITY, f64::min);
                let vmax = pv.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
                let i0 = (((umin - self.lo[u]) / h - 0.5).ceil().max(0.0)) as usize;
                let i1 = (((umax - self.lo[u]) / h - 0.5).floor()).min(nu as f64 - 1.0);
                let j0 = (((vmin - self.lo[v]) / h - 0.5).ceil().max(0.0)) as usize;
                let j1 = (((vmax - self.lo[v]) / h - 0.5).floor()).min(nv as f64 - 1.0);
                if i1 < 0.0 || j1 < 0.0 {
                    continue;
                }
                let det = (pu[1] - pu[0]) * (pv[2] - pv[0]) - (pu[2] - pu[0]) * (pv[1] - pv[0]);
                if det.abs() < 1e-14 {
                    continue;
                }
                for j in j0..=j1 as usize {
                    let cv = self.lo[v] + (j as f64 + 0.5) * h + jv;
                    for i in i0..=i1 as usize {
                        let cu = self.lo[u] + (i as f64 + 0.5) * h + ju;
                        let l1 = ((cu - pu[0]) * (pv[2] - pv[0]) - (pu[2] - pu[0]) * (cv - pv[0])) / det;
                        let l2 = ((pu[1] - pu[0]) * (cv - pv[0]) - (cu - pu[0]) * (pv[1] - pv[0])) / det;
                        if l1 < 0.0 || l2 < 0.0 || l1 + l2 > 1.0 {
                            continue;
                        }
                        cols[i + nu * j].push(pw[0] + l1 * (pw[1] - pw[0]) + l2 * (pw[2] - pw[0]));
                    }
                }
            }
            for j in 0..nv {
                for i in 0..nu {
                    let c = &mut cols[i + nu * j];
                    if c.len() < 2 || c.len() % 2 == 1 {
                        continue;
                    }
                    c.sort_by(|a, b| a.partial_cmp(b).unwrap());
                    for w in 0..n[axis] {
                        let cw = self.lo[axis] + (w as f64 + 0.5) * h;
                        let inside = c.chunks(2).any(|p| cw > p[0] + margin && cw < p[1] - margin);
                        if inside {
                            let mut ijk = [0usize; 3];
                            ijk[u] = i;
                            ijk[v] = j;
                            ijk[axis] = w;
                            deep[self.idx(ijk[0], ijk[1], ijk[2])] |= 1 << axis;
                        }
                    }
                }
            }
        }
        for (c, d) in self.class.iter_mut().zip(&deep) {
            if *c == STOCK && *d == 7 {
                *c = PART;
            }
        }
    }

    fn mark_dirty(&mut self, i: usize, j: usize, k: usize) {
        let c = self.chunk_of(i, j, k);
        self.dirty[c] = true;
        for (d, v, nmax) in [(0, i, self.n[0]), (1, j, self.n[1]), (2, k, self.n[2])] {
            let m = v % CHUNK;
            let mut nb = [i, j, k];
            if m == 0 && v > 0 {
                nb[d] = v - 1;
                let c = self.chunk_of(nb[0], nb[1], nb[2]);
                self.dirty[c] = true;
            }
            if m == CHUNK - 1 && v + 1 < nmax {
                nb[d] = v + 1;
                let c = self.chunk_of(nb[0], nb[1], nb[2]);
                self.dirty[c] = true;
            }
        }
    }

    /// Sweep `zone` of a tool along tip p0 -> p1 with tool axis `axis`.
    /// Stock and part voxels it reaches are removed when `remove`, part ones
    /// as gouges; the fixture is never removed. Returns what was touched.
    pub fn sweep(&mut self, p0: DVec3, p1: DVec3, axis: DVec3, zone: Zone, remove: bool, who: u8) -> Touch {
        let mut touch = Touch::default();
        let a = axis.normalize();
        let u = a.any_orthonormal_vector();
        let v = a.cross(u);
        let to_local = |p: DVec3| DVec3::new(p.dot(u), p.dot(v), p.dot(a));
        let dl = to_local(p1 - p0);
        let r = zone.radius();
        let (z0, z1) = zone.z_range();
        let mut bl = DVec3::INFINITY;
        let mut bh = DVec3::NEG_INFINITY;
        for p in [p0, p1] {
            for z in [z0, z1] {
                let q = p + a * z;
                bl = bl.min(q);
                bh = bh.max(q);
            }
        }
        bl -= DVec3::splat(r);
        bh += DVec3::splat(r);
        let h = self.h;
        let range = |k: usize| -> Option<(usize, usize)> {
            let i0 = ((bl[k] - self.lo[k]) / h - 0.5).floor().max(0.0);
            let i1 = ((bh[k] - self.lo[k]) / h - 0.5).ceil().min(self.n[k] as f64 - 1.0);
            (i1 >= i0).then_some((i0 as usize, i1 as usize))
        };
        let (Some(ri), Some(rj), Some(rk)) = (range(0), range(1), range(2)) else { return touch };
        let half_diag = h * CHUNK as f64 * 0.5 * 3f64.sqrt();
        let coarse = zone.inflated(half_diag);
        for ck in rk.0 / CHUNK..=rk.1 / CHUNK {
            for cj in rj.0 / CHUNK..=rj.1 / CHUNK {
                for ci in ri.0 / CHUNK..=ri.1 / CHUNK {
                    let cidx = ci + self.nc[0] * (cj + self.nc[1] * ck);
                    if self.chunk_solid[cidx] == 0 {
                        continue;
                    }
                    let cc = self.lo + (DVec3::new(ci as f64, cj as f64, ck as f64) + 0.5) * (h * CHUNK as f64);
                    if !coarse.contains(to_local(cc - p0), dl) {
                        continue;
                    }
                    let (k0, k1) = ((ck * CHUNK).max(rk.0), ((ck + 1) * CHUNK - 1).min(rk.1));
                    let (j0, j1) = ((cj * CHUNK).max(rj.0), ((cj + 1) * CHUNK - 1).min(rj.1));
                    let (i0, i1) = ((ci * CHUNK).max(ri.0), ((ci + 1) * CHUNK - 1).min(ri.1));
                    for k in k0..=k1 {
                        for j in j0..=j1 {
                            for i in i0..=i1 {
                                let idx = self.idx(i, j, k);
                                if !self.present(idx) {
                                    continue;
                                }
                                let c = self.lo + (DVec3::new(i as f64, j as f64, k as f64) + 0.5) * h;
                                if !zone.contains(to_local(c - p0), dl) {
                                    continue;
                                }
                                match self.class[idx] {
                                    FIXTURE => touch.fixture += 1,
                                    cls => {
                                        if cls == PART {
                                            touch.part += 1;
                                        } else {
                                            touch.stock += 1;
                                        }
                                        if remove {
                                            if cls == PART {
                                                self.cut[idx] = GOUGE;
                                                self.gouged += 1;
                                            } else {
                                                self.cut[idx] = who.clamp(1, 254);
                                            }
                                            self.removed += 1;
                                            self.chunk_solid[cidx] -= 1;
                                            self.mark_dirty(i, j, k);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        touch
    }

    /// Chunks whose mesh changed since the last call.
    pub fn take_dirty(&mut self) -> Vec<usize> {
        let mut out = Vec::new();
        for (i, d) in self.dirty.iter_mut().enumerate() {
            if *d {
                out.push(i);
                *d = false;
            }
        }
        out
    }

    /// Fraction of the original stock removed.
    pub fn removed_fraction(&self) -> f64 {
        if self.stock_voxels == 0 { 0.0 } else { self.removed as f64 / self.stock_voxels as f64 }
    }

    /// Triangles for one chunk: per vertex pos(3) normal(3) colour(3), the
    /// renderer's mesh format. `palette[w - 1]` colours faces cut by plane w.
    pub fn chunk_mesh(&self, chunk: usize, palette: &[[f32; 3]], out: &mut Vec<f32>) {
        let ci = chunk % self.nc[0];
        let cj = (chunk / self.nc[0]) % self.nc[1];
        let ck = chunk / (self.nc[0] * self.nc[1]);
        let raw = [0.66f32, 0.62, 0.54];
        // Cut by a plane the palette doesn't cover.
        let other_col = [0.80f32, 0.82, 0.86];
        let fixture_col = [0.36f32, 0.38, 0.42];
        let gouge_col = [0.95f32, 0.12, 0.12];
        let h = self.h as f32;
        let dirs: [([i64; 3], [f32; 3]); 6] = [
            ([1, 0, 0], [1.0, 0.0, 0.0]),
            ([-1, 0, 0], [-1.0, 0.0, 0.0]),
            ([0, 1, 0], [0.0, 1.0, 0.0]),
            ([0, -1, 0], [0.0, -1.0, 0.0]),
            ([0, 0, 1], [0.0, 0.0, 1.0]),
            ([0, 0, -1], [0.0, 0.0, -1.0]),
        ];
        for k in ck * CHUNK..((ck + 1) * CHUNK).min(self.n[2]) {
            for j in cj * CHUNK..((cj + 1) * CHUNK).min(self.n[1]) {
                for i in ci * CHUNK..((ci + 1) * CHUNK).min(self.n[0]) {
                    let idx = self.idx(i, j, k);
                    if !self.present(idx) {
                        continue;
                    }
                    let cls = self.class[idx];
                    let base = self.lo.as_vec3() + glam::Vec3::new(i as f32, j as f32, k as f32) * h;
                    for (d, nrm) in &dirs {
                        let (ni, nj, nk) = (i as i64 + d[0], j as i64 + d[1], k as i64 + d[2]);
                        let outside = ni < 0 || nj < 0 || nk < 0 || ni >= self.n[0] as i64 || nj >= self.n[1] as i64 || nk >= self.n[2] as i64;
                        let col = if outside {
                            if cls == FIXTURE { fixture_col } else { raw }
                        } else {
                            let nidx = self.idx(ni as usize, nj as usize, nk as usize);
                            if self.present(nidx) {
                                continue;
                            }
                            match (cls, self.cut[nidx]) {
                                (FIXTURE, _) => fixture_col,
                                (_, GOUGE) => gouge_col,
                                (_, 0) => raw,
                                (_, w) => palette.get(w as usize - 1).copied().unwrap_or(other_col),
                            }
                        };
                        // Face quad on the side `d` of the voxel cube.
                        let axis = d.iter().position(|&x| x != 0).unwrap();
                        let pos_side = d[axis] > 0;
                        let (ua, va) = match axis {
                            0 => (1, 2),
                            1 => (2, 0),
                            _ => (0, 1),
                        };
                        let corner = |du: f32, dv: f32| {
                            let mut p = base;
                            p[axis] += if pos_side { h } else { 0.0 };
                            p[ua] += du * h;
                            p[va] += dv * h;
                            p
                        };
                        let q = [corner(0.0, 0.0), corner(1.0, 0.0), corner(1.0, 1.0), corner(0.0, 1.0)];
                        for vi in [0, 1, 2, 0, 2, 3] {
                            let p = q[vi];
                            out.extend_from_slice(&[p.x, p.y, p.z, nrm[0], nrm[1], nrm[2], col[0], col[1], col[2]]);
                        }
                    }
                }
            }
        }
    }
}

// ===================================================================
// Simulation driver
// ===================================================================

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EventKind {
    Gouge,
    /// A drill cutting into the part: the modelled hole is narrower than the
    /// drill (the drilling operation accepts holes within a tolerance).
    DrillOversize,
    RapidIntoMaterial,
    SpindleStopped,
    ShankCollision,
    HolderCollision,
    Fixture,
    UnknownTool,
}

impl EventKind {
    /// Worth stopping for, as opposed to a note.
    pub fn is_serious(self) -> bool {
        !matches!(self, EventKind::DrillOversize)
    }

    pub fn label(self) -> &'static str {
        match self {
            EventKind::Gouge => "gouge into the part",
            EventKind::DrillOversize => "drill wider than the modelled hole",
            EventKind::RapidIntoMaterial => "rapid move into material",
            EventKind::SpindleStopped => "cutting with the spindle stopped",
            EventKind::ShankCollision => "shank rubs material above the flutes",
            EventKind::HolderCollision => "holder hits material",
            EventKind::Fixture => "tool hits the fixture",
            EventKind::UnknownTool => "tool not in the tool library",
        }
    }
}

#[derive(Clone, Debug)]
pub struct SimEvent {
    pub kind: EventKind,
    pub line: usize,
    pub move_index: usize,
    pub time: f64,
    pub pos: DVec3,
    /// Voxels involved (summed over the line).
    pub count: u32,
}

pub struct Simulation {
    pub program: Program,
    pub vox: VoxelSim,
    initial: VoxelSim,
    pub tools: HashMap<u32, SimTool>,
    /// Next move to run, and how far into it the simulation has got.
    pub cursor: usize,
    pub frac: f64,
    pub time: f64,
    pub events: Vec<SimEvent>,
}

/// Length of the holder modelled above the stickout.
const HOLDER_LEN: f64 = 80.0;

fn tool_zones(t: &SimTool) -> (Vec<Zone>, Option<Zone>, Option<Zone>) {
    let r = t.diameter * 0.5;
    let stick = t.stickout.max(t.flute_length);
    let flute = t.flute_length.min(stick);
    let cutting = match t.kind {
        ToolKind::FlatEndMill => vec![Zone::Cyl { r, z0: 0.0, z1: flute }],
        ToolKind::BallEndMill => vec![Zone::Sphere { r, zc: r }, Zone::Cyl { r, z0: r, z1: flute.max(r) }],
        // 118 degree point.
        ToolKind::Drill => vec![Zone::Point { r, hc: r / 59f64.to_radians().tan(), z1: flute }],
    };
    let shank = (stick > flute + 1e-6).then_some(Zone::Cyl { r, z0: flute, z1: stick });
    let holder = (t.holder_diameter > 0.0).then_some(Zone::Cyl { r: t.holder_diameter * 0.5, z0: stick, z1: stick + HOLDER_LEN });
    (cutting, shank, holder)
}

impl Simulation {
    pub fn new(program: Program, vox: VoxelSim, tools: HashMap<u32, SimTool>) -> Simulation {
        let mut tools = tools;
        for (k, v) in &program.header_tools {
            tools.entry(*k).or_insert(*v);
        }
        Simulation { program, initial: vox.clone(), vox, tools, cursor: 0, frac: 0.0, time: 0.0, events: Vec::new() }
    }

    pub fn reset(&mut self) {
        self.vox = self.initial.clone();
        for d in self.vox.dirty.iter_mut() {
            *d = true;
        }
        self.cursor = 0;
        self.frac = 0.0;
        self.time = 0.0;
        self.events.clear();
    }

    /// Every move has run.
    pub fn finished(&self) -> bool {
        self.cursor >= self.program.moves.len()
    }

    /// Tool tip, axis and tool at the current time.
    pub fn tool_pose(&self) -> Option<(DVec3, DVec3, Option<&SimTool>)> {
        let m = self.program.moves.get(self.cursor).or(self.program.moves.last())?;
        let f = if self.cursor >= self.program.moves.len() { 1.0 } else { self.frac };
        Some((m.at(f), m.axis, m.tool.and_then(|t| self.tools.get(&t))))
    }

    /// The move under way (or the last one, once finished).
    pub fn current_move(&self) -> Option<&SimMove> {
        self.program.moves.get(self.cursor).or(self.program.moves.last())
    }

    fn event(&mut self, kind: EventKind, mi: usize, pos: DVec3, count: u32) {
        let m = &self.program.moves[mi];
        if let Some(e) = self.events.iter_mut().rev().take(8).find(|e| e.kind == kind && e.line == m.line) {
            e.count += count;
            return;
        }
        if self.events.len() < 5000 {
            self.events.push(SimEvent { kind, line: m.line, move_index: mi, time: m.t0, pos, count });
        }
    }

    fn run_part(&mut self, mi: usize, f0: f64, f1: f64) {
        let m = self.program.moves[mi].clone();
        let (p0, p1) = (m.at(f0), m.at(f1));
        let Some(tn) = m.tool else { return };
        let Some(tool) = self.tools.get(&tn).copied() else {
            if m.kind == SimMoveKind::Feed {
                self.event(EventKind::UnknownTool, mi, p0, 1);
            }
            return;
        };
        let who = m.plane.map(|p| (p + 1).min(250) as u8).unwrap_or(250);
        let (cutting, shank, holder) = tool_zones(&tool);
        let mut hit = Touch::default();
        for z in cutting {
            let t = self.vox.sweep(p0, p1, m.axis, z, true, who);
            hit.stock += t.stock;
            hit.part += t.part;
            hit.fixture += t.fixture;
        }
        if hit.part > 0 {
            let kind = if tool.kind == ToolKind::Drill && m.kind == SimMoveKind::Feed { EventKind::DrillOversize } else { EventKind::Gouge };
            self.event(kind, mi, p1, hit.part);
        }
        let material = hit.stock + hit.part;
        if material > 0 && m.kind == SimMoveKind::Rapid {
            self.event(EventKind::RapidIntoMaterial, mi, p1, material);
        } else if material > 0 && !m.spindle {
            self.event(EventKind::SpindleStopped, mi, p1, material);
        }
        if hit.fixture > 0 {
            self.event(EventKind::Fixture, mi, p1, hit.fixture);
        }
        for (zone, kind) in [(shank, EventKind::ShankCollision), (holder, EventKind::HolderCollision)] {
            if let Some(z) = zone {
                let t = self.vox.sweep(p0, p1, m.axis, z, true, who);
                if t.stock + t.part > 0 {
                    self.event(kind, mi, p1, t.stock + t.part);
                }
                if t.fixture > 0 {
                    self.event(EventKind::Fixture, mi, p1, t.fixture);
                }
            }
        }
    }

    /// Run until `target` seconds, spending at most `budget`. Returns true
    /// once `target` (or the end of the program) is reached.
    pub fn advance_to(&mut self, target: f64, budget: std::time::Duration) -> bool {
        let start = std::time::Instant::now();
        let target = target.min(self.program.total_time);
        while self.cursor < self.program.moves.len() && self.time < target - 1e-12 {
            if start.elapsed() > budget {
                return false;
            }
            let mi = self.cursor;
            let (t0, dur) = (self.program.moves[mi].t0, self.program.moves[mi].dur);
            let f = if dur <= 0.0 || target >= t0 + dur - 1e-9 { 1.0 } else { ((target - t0) / dur).clamp(0.0, 1.0) };
            if f > self.frac {
                self.run_part(mi, self.frac, f);
            }
            if f >= 1.0 {
                self.cursor += 1;
                self.frac = 0.0;
                self.time = t0 + dur;
            } else {
                self.frac = f;
                self.time = target;
            }
        }
        if self.cursor >= self.program.moves.len() {
            self.time = self.program.total_time;
        }
        true
    }

    /// Run the whole program.
    pub fn run_to_end(&mut self) {
        self.advance_to(f64::INFINITY, std::time::Duration::MAX);
    }
}

/// A simulation of `gcode` cutting `part`'s stock (and fixture), with tool
/// geometry from `tools` (or the program's header comments). `voxel` <= 0
/// picks a size for about 4 million voxels.
pub fn for_part(gcode: &str, machine: &MachineConfig, part: &crate::project::Part, tools: &[Tool], voxel: f64) -> Simulation {
    let prog = interpret(gcode, machine, part.stock_lo, part.stock_hi, DEFAULT_RAPID);
    let fixture = (!part.fixture.tris.is_empty()).then(|| part.fixture.bbox());
    let (mut lo, mut hi) = (part.stock_lo, part.stock_hi);
    if let Some((a, b)) = fixture {
        lo = lo.min(DVec3::new(a.x, a.y, a.z.max(b.z - 15.0)));
        hi = hi.max(b);
    }
    let h = if voxel > 0.0 { voxel } else { auto_voxel(lo, hi, 4.0e6) };
    let vox = VoxelSim::new(part.stock_lo, part.stock_hi, fixture, &part.mesh, h);
    Simulation::new(prog, vox, tools.iter().map(|t| (t.number, SimTool::from(t))).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::primitives;

    fn tool(kind: ToolKind, d: f64) -> SimTool {
        SimTool { number: 1, kind, diameter: d, flute_length: 20.0, stickout: 30.0, holder_diameter: 30.0 }
    }

    #[test]
    fn swept_cylinder_exact() {
        // Cylinder r=1 from z 0..5 swept along x from 0 to 10.
        let d = DVec3::new(10.0, 0.0, 0.0);
        assert!(swept_cyl(DVec3::new(5.0, 0.9, 1.0), d, 1.0, 0.0, 5.0));
        assert!(!swept_cyl(DVec3::new(5.0, 1.1, 1.0), d, 1.0, 0.0, 5.0));
        assert!(!swept_cyl(DVec3::new(5.0, 0.0, -0.1), d, 1.0, 0.0, 5.0));
        assert!(swept_cyl(DVec3::new(10.9, 0.0, 2.0), d, 1.0, 0.0, 5.0));
        assert!(!swept_cyl(DVec3::new(11.1, 0.0, 2.0), d, 1.0, 0.0, 5.0));
        // Ramp down: tip from z=0 to z=-4 while moving 10 in x.
        let d = DVec3::new(10.0, 0.0, -4.0);
        assert!(swept_cyl(DVec3::new(10.0, 0.0, -3.9), d, 1.0, 0.0, 5.0));
        assert!(!swept_cyl(DVec3::new(0.0, 0.0, -3.9), d, 1.0, 0.0, 5.0));
        // Ball end: sphere at zc=1, r=1 plunging 3 down.
        let s = Zone::Sphere { r: 1.0, zc: 1.0 };
        // Ends centred at z=-2, so the lowest point is -3.
        assert!(s.contains(DVec3::new(0.0, 0.0, -2.9), DVec3::new(0.0, 0.0, -3.0)));
        assert!(!s.contains(DVec3::new(0.0, 0.0, -3.1), DVec3::new(0.0, 0.0, -3.0)));
        assert!(!s.contains(DVec3::new(0.9, 0.0, -2.95), DVec3::new(0.0, 0.0, -3.0)));
        assert!(s.contains(DVec3::new(0.9, 0.0, -2.3), DVec3::new(0.0, 0.0, -3.0)));
        // Drill point: at the rim the point leaves material hc above the tip.
        let p = Zone::Point { r: 3.0, hc: 1.8, z1: 20.0 };
        assert!(p.contains(DVec3::new(0.0, 0.0, -4.9), DVec3::new(0.0, 0.0, -5.0)));
        assert!(!p.contains(DVec3::new(2.9, 0.0, -4.9), DVec3::new(0.0, 0.0, -5.0)));
        assert!(p.contains(DVec3::new(2.9, 0.0, -2.0), DVec3::new(0.0, 0.0, -5.0)));
    }

    fn block_part() -> Mesh {
        let mut t = Vec::new();
        primitives::cuboid(DVec3::new(-10.0, -10.0, -10.0), DVec3::new(10.0, 10.0, 0.0), &mut t);
        Mesh::from_tris(t)
    }

    #[test]
    fn part_classification_and_cuts() {
        let part = block_part();
        let mut v = VoxelSim::new(DVec3::new(-12.0, -12.0, -10.0), DVec3::new(12.0, 12.0, 2.0), None, &part, 0.5);
        // Facing the 2 mm skin above the part: no gouge.
        let t = v.sweep(DVec3::new(-20.0, 0.0, 0.0), DVec3::new(20.0, 0.0, 0.0), DVec3::Z, Zone::Cyl { r: 5.0, z0: 0.0, z1: 20.0 }, true, 1);
        assert!(t.stock > 0 && t.part == 0, "{t:?}");
        // Plunging 2 mm into the part: gouge.
        let t = v.sweep(DVec3::new(0.0, 0.0, 1.0), DVec3::new(0.0, 0.0, -2.0), DVec3::Z, Zone::Cyl { r: 2.0, z0: 0.0, z1: 20.0 }, true, 1);
        assert!(t.part > 0, "{t:?}");
        assert!(v.gouged > 0);
        // A tilted tool (axis +X) cutting the side wall outside the part: no gouge.
        let t = v.sweep(DVec3::new(11.0, -15.0, -5.0), DVec3::new(11.0, 15.0, -5.0), DVec3::X, Zone::Cyl { r: 3.0, z0: 0.0, z1: 20.0 }, true, 2);
        assert!(t.stock > 0 && t.part == 0, "{t:?}");
        let mut mesh = Vec::new();
        for c in v.take_dirty() {
            v.chunk_mesh(c, &[[0.0, 0.0, 1.0], [0.0, 1.0, 0.0]], &mut mesh);
        }
        assert!(!mesh.is_empty() && mesh.len() % 54 == 0);
    }

    fn sim_for(gcode: &str, t: SimTool) -> Simulation {
        let part = block_part();
        let (lo, hi) = (DVec3::new(-12.0, -12.0, -10.0), DVec3::new(12.0, 12.0, 2.0));
        let m = MachineConfig::default_trunnion_ac_w();
        let prog = interpret(gcode, &m, lo, hi, DEFAULT_RAPID);
        let fixture = Some((DVec3::new(-15.0, -15.0, -30.0), DVec3::new(15.0, 15.0, -10.0)));
        let vox = VoxelSim::new(lo, hi, fixture, &part, 0.5);
        let mut s = Simulation::new(prog, vox, HashMap::from([(1, t)]));
        s.run_to_end();
        s
    }

    const START: &str = "G21\nG90 G54\nT1 M06\nG68.2 X0. Y0. Z0. I0. J0. K0.\nG53.1\n";

    #[test]
    fn clean_facing_has_no_events() {
        let g = format!("{START}G00 X-20. Y0.\nS8000 M03\nG43 H1 Z5.\nG01 Z0.5 F500\nX20.\nG00 Z5.\nM05\nG69\nG91 G28 Z0.\nG90\nM30\n");
        let s = sim_for(&g, tool(ToolKind::FlatEndMill, 10.0));
        assert!(s.events.is_empty(), "{:?} notes {:?}", s.events, s.program.notes);
        assert!(s.vox.removed > 0);
        assert!(s.program.notes.is_empty(), "{:?}", s.program.notes);
    }

    #[test]
    fn detects_crashes() {
        let kinds_with = |g: &str, t: SimTool| {
            let s = sim_for(&format!("{START}{g}"), t);
            s.events.iter().map(|e| e.kind).collect::<Vec<_>>()
        };
        let kinds = |g: &str| {
            let s = sim_for(&format!("{START}{g}"), tool(ToolKind::FlatEndMill, 10.0));
            s.events.iter().map(|e| e.kind).collect::<Vec<_>>()
        };
        // Rapid straight into the stock.
        let k = kinds("G00 X-20. Y0.\nS8000 M03\nG43 H1 Z5.\nG00 Z1.\nX20.\n");
        assert!(k.contains(&EventKind::RapidIntoMaterial), "{k:?}");
        // Feeding with the spindle off.
        let k = kinds("G00 X-20. Y0.\nG43 H1 Z5.\nG01 Z1. F500\nX20.\n");
        assert!(k.contains(&EventKind::SpindleStopped), "{k:?}");
        // Cutting 3 mm into the part.
        let k = kinds("G00 X-20. Y0.\nS8000 M03\nG43 H1 Z5.\nG01 Z-3. F500\nX20.\n");
        assert!(k.contains(&EventKind::Gouge), "{k:?}");
        // Cutting sideways deeper than the flutes: shank and holder hit the wall.
        let short = SimTool { flute_length: 5.0, stickout: 8.0, ..tool(ToolKind::FlatEndMill, 10.0) };
        let k = kinds_with("G00 X-20. Y0.\nS8000 M03\nG43 H1 Z5.\nG01 Z-7. F500\nX20.\n", short);
        assert!(k.contains(&EventKind::ShankCollision) && k.contains(&EventKind::HolderCollision), "{k:?}");
        // Into the fixture below the stock.
        let k = kinds("G00 X-13. Y0.\nS8000 M03\nG43 H1 Z5.\nG01 Z-11. F500\n");
        assert!(k.contains(&EventKind::Fixture), "{k:?}");
    }

    #[test]
    fn drilling_cycle_and_tilted_plane() {
        // G83 down to the part's top face in 0.8 mm pecks, then a plane tilted 90 deg about X.
        let g = format!(
            "{START}G00 X0. Y0.\nS2000 M03\nG43 H1 Z5.\nG98 G83 X0. Y0. Z0. R2. Q0.8 F200\nG80\nM05\nG69\nG91 G28 Z0.\nG90\n\
             G68.2 X0. Y-12. Z-5. I0. J90. K0.\nG53.1\nG00 X0. Y0.\nS2000 M03\nG43 H1 Z5.\nG01 Z-1. F200\nG00 Z5.\nM30\n"
        );
        let s = sim_for(&g, tool(ToolKind::Drill, 6.0));
        assert!(s.events.is_empty(), "{:?} {:?}", s.events, s.program.notes);
        let feeds = s.program.moves.iter().filter(|m| m.kind == SimMoveKind::Feed).count();
        assert!(feeds >= 2, "pecks: {feeds}");
        assert_eq!(s.program.planes.len(), 2);
        let ax = s.program.moves.last().unwrap().axis;
        assert!((ax - DVec3::new(0.0, -1.0, 0.0)).length() < 1e-9, "{ax}");
        assert!(s.program.planes[1].solution.is_some());
    }

    #[test]
    fn notes_unsafe_program_structure() {
        let g = "G21\nG90 G54\nT1 M06\nG68.2 X0. Y0. Z0. I0. J45. K0.\nG00 X0. Y0. Z10.\nG53.1\nM30\n";
        let m = MachineConfig::default_trunnion_ac_w();
        let p = interpret(g, &m, DVec3::splat(-10.0), DVec3::splat(10.0), DEFAULT_RAPID);
        let all: String = p.notes.iter().map(|n| n.1.clone()).collect::<Vec<_>>().join("|");
        assert!(all.contains("missing G53.1"), "{all}");
        assert!(all.contains("not retracted"), "{all}");
    }
}
