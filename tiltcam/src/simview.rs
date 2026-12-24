//! Machine simulation mode: plays the G-code against a voxel stock in the 3D
//! view, with transport controls, the machine pose following each G53.1, and
//! a list of problems found (gouges, collisions, rapids into material).

use crate::view3d::push_line;
use crate::{App, SETUP_COLORS, Tab};
use camcore::sim::{self, SimMoveKind, SimTool, Simulation};
use camcore::ops::ToolKind;
use eframe::egui;
use egui::{Color32, RichText};
use glam::{DVec3, Mat4, Vec3};
use std::collections::HashSet;
use std::time::{Duration, Instant};

pub struct SimState {
    pub sim: Simulation,
    pub playing: bool,
    /// Simulated seconds per real second.
    pub speed: f64,
    /// Time the simulation is heading for.
    pub target: f64,
    last_tick: Option<Instant>,
    pub follow_pose: bool,
    pub follow_gcode: bool,
    /// Chunks whose mesh still has to be rebuilt.
    pending: HashSet<usize>,
    /// Colour of each plane's cuts (index = plane).
    palette: Vec<[f32; 3]>,
    /// Plane and cursor the path lines were last built for.
    lines_for: Option<(Option<usize>, usize)>,
    /// Where the program came from, for the title.
    pub source: String,
    /// The G-code line last scrolled to.
    pub scrolled_line: Option<usize>,
    pub stop_at_events: bool,
    seen_events: usize,
}

fn fmt_time(s: f64) -> String {
    let s = s.max(0.0).round() as u64;
    if s >= 3600 { format!("{}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60) } else { format!("{}:{:02}", s / 60, s % 60) }
}

impl SimState {
    fn current_plane(&self) -> Option<usize> {
        self.sim.current_move().and_then(|m| m.plane)
    }
}

/// Triangles for the tool at `tip` along `axis`: flutes, shank and holder.
fn tool_mesh(tip: DVec3, axis: DVec3, t: &SimTool, out: &mut Vec<f32>) {
    let a = axis.normalize();
    let u = a.any_orthonormal_vector();
    let v = a.cross(u);
    let seg = 28;
    let r = t.diameter * 0.5;
    let stick = t.stickout.max(t.flute_length);
    let flute = t.flute_length.min(stick);
    let ring = |z: f64, rad: f64, k: usize| -> (Vec3, Vec3) {
        let ang = k as f64 / seg as f64 * std::f64::consts::TAU;
        let d = u * ang.cos() + v * ang.sin();
        ((tip + a * z + d * rad).as_vec3(), d.as_vec3())
    };
    let mut tri = |p: [(Vec3, Vec3); 3], c: [f32; 3]| {
        for (pos, n) in p {
            out.extend_from_slice(&[pos.x, pos.y, pos.z, n.x, n.y, n.z, c[0], c[1], c[2]]);
        }
    };
    let tube = |z0: f64, r0: f64, z1: f64, r1: f64, c: [f32; 3], tri: &mut dyn FnMut([(Vec3, Vec3); 3], [f32; 3])| {
        for k in 0..seg {
            let (a0, a1, b0, b1) = (ring(z0, r0, k), ring(z0, r0, k + 1), ring(z1, r1, k), ring(z1, r1, k + 1));
            tri([a0, a1, b1], c);
            tri([a0, b1, b0], c);
        }
    };
    let gold = [0.86, 0.70, 0.32];
    let steel = [0.62, 0.64, 0.68];
    let holder = [0.30, 0.31, 0.35];
    match t.kind {
        ToolKind::FlatEndMill => {
            tube(0.0, r, flute, r, gold, &mut tri);
            // End face.
            for k in 0..seg {
                let n = (-a).as_vec3();
                let c = (tip.as_vec3(), n);
                let (p0, p1) = (ring(0.0, r, k), ring(0.0, r, k + 1));
                tri([c, (p0.0, n), (p1.0, n)], gold);
            }
        }
        ToolKind::BallEndMill => {
            let rings = 8;
            for i in 0..rings {
                let (t0, t1) = (i as f64 / rings as f64, (i + 1) as f64 / rings as f64);
                let (th0, th1) = (t0 * std::f64::consts::FRAC_PI_2, t1 * std::f64::consts::FRAC_PI_2);
                tube(r - r * th0.cos(), r * th0.sin(), r - r * th1.cos(), r * th1.sin(), gold, &mut tri);
            }
            tube(r, r, flute.max(r), r, gold, &mut tri);
        }
        ToolKind::Drill => {
            let hc = r / 59f64.to_radians().tan();
            tube(0.0, 0.0, hc, r, gold, &mut tri);
            tube(hc, r, flute, r, gold, &mut tri);
        }
    }
    if stick > flute {
        tube(flute, r, stick, r, steel, &mut tri);
    }
    let hr = if t.holder_diameter > 0.0 { t.holder_diameter * 0.5 } else { (r * 2.2).max(r + 6.0) };
    tube(stick, hr, stick + 40.0, hr, holder, &mut tri);
}

impl App {
    /// Start simulating `gcode` (the generated program, or a file).
    pub fn start_simulation(&mut self, gcode: &str, source: String) {
        let Some(part) = self.part.clone() else {
            self.warn("Load the part first: the simulation cuts its stock.");
            return;
        };
        let t = Instant::now();
        let mut s = sim::for_part(gcode, &self.machine, &part, &self.project.tools, 0.0);
        if s.program.moves.is_empty() {
            self.warn("Nothing to simulate: the program has no moves.");
            return;
        }
        // Cuts take their setup's colour; planes that match no setup get one
        // per distinct frame, in order.
        let mut groups: Vec<(DVec3, DVec3, DVec3)> = Vec::new();
        let mut palette = Vec::new();
        for p in &s.program.planes {
            let key = (p.frame.origin, p.frame.rot.x_axis, p.frame.rot.z_axis);
            let same = |a: &(DVec3, DVec3, DVec3), b: &(DVec3, DVec3, DVec3)| (a.0 - b.0).length() + (a.1 - b.1).length() + (a.2 - b.2).length() < 1e-6;
            let setup = self.project.setups.iter().position(|st| {
                let f = st.frame();
                same(&(f.origin, f.rot.x_axis, f.rot.z_axis), &key)
            });
            let gi = match groups.iter().position(|g| same(g, &key)) {
                Some(i) => i,
                None => {
                    groups.push(key);
                    groups.len() - 1
                }
            };
            palette.push(SETUP_COLORS[setup.unwrap_or(gi) % SETUP_COLORS.len()]);
        }
        let n_notes = s.program.notes.len();
        let total = s.program.total_time;
        s.vox.take_dirty();
        let pending: HashSet<usize> = (0..s.vox.chunk_count()).collect();
        self.info(format!(
            "Simulating {source}: {} moves, {} planes, {} program time, {:.2} mm voxels ({:.0} ms to set up){}",
            s.program.moves.len(),
            s.program.planes.len(),
            fmt_time(total),
            s.vox.h,
            t.elapsed().as_secs_f64() * 1000.0,
            if n_notes > 0 { format!("; {n_notes} interpreter note(s)") } else { String::new() }
        ));
        for (ln, msg) in s.program.notes.iter().take(20) {
            self.warn(format!("G-code line {}: {msg}", ln + 1));
        }
        self.renderer.lock().unwrap().clear_sim();
        self.simstate = Some(SimState {
            sim: s,
            playing: true,
            speed: (total / 60.0).clamp(1.0, 400.0),
            target: 0.0,
            last_tick: None,
            follow_pose: false,
            follow_gcode: true,
            pending,
            palette,
            lines_for: None,
            source,
            scrolled_line: None,
            stop_at_events: true,
            seen_events: 0,
        });
        self.tab = Tab::View;
        self.dirty_lines = true;
    }

    pub fn stop_simulation(&mut self) {
        if self.simstate.take().is_some() {
            let mut r = self.renderer.lock().unwrap();
            r.clear_sim();
            r.set_tool(Vec::new());
            self.dirty_lines = true;
        }
    }

    pub fn simulate_file(&mut self) {
        let Some(p) = self.file_dialog().add_filter("G-code", &["nc", "NC", "tap", "ngc", "txt", "gcode"]).pick_file() else { return };
        self.remember_dir(&p);
        match std::fs::read_to_string(&p) {
            Ok(text) => self.start_simulation(&text, p.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default()),
            Err(e) => self.warn(format!("Can't read {}: {e}", p.display())),
        }
    }

    /// Advance the simulation and push changed meshes to the renderer.
    pub fn sim_tick(&mut self, ctx: &egui::Context) {
        let Some(st) = &mut self.simstate else { return };
        let now = Instant::now();
        let dt = st.last_tick.map(|t| (now - t).as_secs_f64()).unwrap_or(0.0).min(0.25);
        st.last_tick = Some(now);
        let total = st.sim.program.total_time;
        if st.playing {
            st.target = (st.target + dt * st.speed).min(total);
        }
        if st.target < st.sim.time - 1e-9 {
            st.sim.reset();
            st.seen_events = 0;
        }
        let caught_up = st.sim.advance_to(st.target, Duration::from_millis(14));
        let mut stopped = None;
        if st.stop_at_events
            && st.playing
            && let Some(e) = st.sim.events[st.seen_events.min(st.sim.events.len())..].iter().find(|e| e.kind.is_serious())
        {
            st.playing = false;
            st.target = st.sim.time;
            stopped = Some(format!("Simulation stopped at line {}: {}", e.line + 1, e.kind.label()));
        }
        st.seen_events = st.sim.events.len();
        if let Some(msg) = stopped {
            self.warn(msg);
        }
        let Some(st) = &mut self.simstate else { return };
        if st.playing && st.sim.time >= total - 1e-9 {
            st.playing = false;
        }
        // Meshes: changed chunks, within a time budget per frame.
        st.pending.extend(st.sim.vox.take_dirty());
        let start = Instant::now();
        let mut uploads = Vec::new();
        let ids: Vec<usize> = st.pending.iter().copied().collect();
        for id in ids {
            if start.elapsed() > Duration::from_millis(10) {
                break;
            }
            let mut v = Vec::new();
            st.sim.vox.chunk_mesh(id, &st.palette, &mut v);
            uploads.push((id, v));
            st.pending.remove(&id);
        }
        let mut tool = Vec::new();
        if let Some((tip, axis, Some(t))) = st.sim.tool_pose() {
            tool_mesh(tip, axis, t, &mut tool);
        }
        let plane_cursor = (st.current_plane(), st.sim.cursor);
        let rebuild_lines = st.lines_for.map(|(p, c)| p != plane_cursor.0 || c.abs_diff(plane_cursor.1) > 0).unwrap_or(true);
        let busy = st.playing || !caught_up || !st.pending.is_empty();
        {
            let mut r = self.renderer.lock().unwrap();
            for (id, v) in uploads {
                r.set_sim_chunk(id, v);
            }
            r.set_tool(tool);
        }
        if rebuild_lines {
            self.dirty_lines = true;
        }
        if busy {
            ctx.request_repaint();
        }
    }

    /// Lines while simulating: the current plane's path, done part bright.
    pub fn sim_lines(&mut self) -> (Vec<f32>, Vec<f32>) {
        let mut lines = Vec::new();
        let Some(st) = &mut self.simstate else { return (lines, Vec::new()) };
        let plane = st.current_plane();
        st.lines_for = Some((plane, st.sim.cursor));
        let moves = &st.sim.program.moves;
        let cur = st.sim.cursor.min(moves.len().saturating_sub(1));
        // The run of moves around the cursor in the same plane.
        let mut a = cur;
        while a > 0 && moves[a - 1].plane == plane {
            a -= 1;
        }
        let mut b = cur;
        while b + 1 < moves.len() && moves[b + 1].plane == plane {
            b += 1;
        }
        for (i, m) in moves.iter().enumerate().take(b + 1).skip(a) {
            let done = i < st.sim.cursor;
            let col = match (m.kind, done) {
                (SimMoveKind::Rapid, true) => [0.55, 0.45, 0.25],
                (SimMoveKind::Rapid, false) => [0.30, 0.27, 0.22],
                (SimMoveKind::Feed, true) => [0.35, 0.95, 0.55],
                (SimMoveKind::Feed, false) => [0.32, 0.36, 0.42],
            };
            if i == st.sim.cursor {
                let p = m.at(st.sim.frac);
                push_line(&mut lines, m.a.as_vec3(), p.as_vec3(), [0.35, 0.95, 0.55]);
                push_line(&mut lines, p.as_vec3(), m.b.as_vec3(), col);
            } else {
                push_line(&mut lines, m.a.as_vec3(), m.b.as_vec3(), col);
            }
        }
        // Problems as red crosses.
        let mut overlay = Vec::new();
        for e in st.sim.events.iter().filter(|e| e.kind.is_serious()).take(400) {
            let p = e.pos.as_vec3();
            let s = 1.5;
            for d in [Vec3::X, Vec3::Y, Vec3::Z] {
                push_line(&mut overlay, p - d * s, p + d * s, [1.0, 0.2, 0.2]);
            }
        }
        (lines, overlay)
    }

    /// Model transform following the machine during simulation.
    pub fn sim_model(&self) -> Option<(Mat4, Option<Vec3>)> {
        let st = self.simstate.as_ref()?;
        if !st.follow_pose {
            return Some((Mat4::IDENTITY, None));
        }
        let m = st.sim.current_move()?;
        // The plane's G53.1 pose; after G69 the rotaries stay where they are.
        let sol = m.plane.and_then(|p| st.sim.program.planes[p].solution).or_else(|| self.machine.kinematics.solve(m.axis));
        let Some(sol) = sol else { return Some((Mat4::IDENTITY, None)) };
        let (r, _t) = self.machine.kinematics.machine_pose(sol);
        let m3 = glam::Mat3::from_cols(r.x_axis.as_vec3(), r.y_axis.as_vec3(), r.z_axis.as_vec3());
        Some((Mat4::from_mat3(m3), None))
    }

    /// Transport bar under the 3D view.
    pub fn sim_controls(&mut self, ui: &mut egui::Ui) {
        let Some(st) = &mut self.simstate else { return };
        let total = st.sim.program.total_time;
        let mut exit = false;
        ui.horizontal(|ui| {
            ui.label(RichText::new("SIMULATION").strong().color(Color32::from_rgb(120, 200, 255)));
            ui.label(RichText::new(&st.source).weak());
            if ui.button("|<").on_hover_text("Restart").clicked() {
                st.target = 0.0;
                st.playing = false;
            }
            let play = if st.playing { "Pause" } else if st.sim.finished() { "Replay" } else { "Play" };
            if ui.button(RichText::new(play).strong()).clicked() {
                if st.sim.finished() && !st.playing {
                    st.target = 0.0;
                }
                st.playing = !st.playing;
            }
            if ui.button(">|").on_hover_text("Step to the end of the current move").clicked() {
                st.playing = false;
                if let Some(m) = st.sim.program.moves.get(st.sim.cursor) {
                    st.target = m.t0 + m.dur;
                }
            }
            if ui.button("Next line").on_hover_text("Run to the next G-code line").clicked() {
                st.playing = false;
                let line = st.sim.current_move().map(|m| m.line).unwrap_or(0);
                if let Some(m) = st.sim.program.moves[st.sim.cursor.min(st.sim.program.moves.len() - 1)..].iter().find(|m| m.line > line) {
                    st.target = m.t0 + m.dur;
                } else {
                    st.target = total;
                }
            }
            if ui.button(">>|").on_hover_text("Run to the end").clicked() {
                st.target = total;
                st.playing = false;
            }
            ui.separator();
            ui.label("Speed");
            let mut lg = st.speed.log10();
            if ui.add(egui::Slider::new(&mut lg, 0.0..=3.3).show_value(false)).changed() {
                st.speed = 10f64.powf(lg);
            }
            ui.label(format!("x{:.0}", st.speed));
            ui.separator();
            ui.checkbox(&mut st.follow_pose, "Machine pose");
            ui.checkbox(&mut st.follow_gcode, "Follow G-code");
            ui.checkbox(&mut st.stop_at_events, "Stop at problems");
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button("Exit simulation").clicked() {
                    exit = true;
                }
            });
        });
        let mut t = st.target;
        ui.spacing_mut().slider_width = ui.available_width() - 130.0;
        if ui.add(egui::Slider::new(&mut t, 0.0..=total.max(1e-6)).show_value(false)).changed() {
            st.target = t;
            st.playing = false;
        }
        let pos_text = match st.sim.current_move() {
            Some(m) => {
                let plane = m.plane.map(|p| &st.sim.program.planes[p]);
                let local = plane.map(|p| p.frame.to_local(m.at(st.sim.frac))).unwrap_or(m.at(st.sim.frac));
                let tool = m.tool.and_then(|t| st.sim.tools.get(&t)).map(|t| format!("T{} D{}", t.number, camcore::post::fnum(t.diameter, 3))).unwrap_or("no tool".into());
                let angles = plane
                    .and_then(|p| p.solution)
                    .map(|s| format!("{}{:.3} {}{:.3}", self.machine.kinematics.primary.name, s.primary, self.machine.kinematics.secondary.name, s.secondary))
                    .unwrap_or_default();
                format!(
                    "{}  /  {}   line {}: {}   |   {}   {}   X{:.3} Y{:.3} Z{:.3}   {}   |   removed {:.1}% of stock",
                    fmt_time(st.sim.time),
                    fmt_time(total),
                    m.line + 1,
                    st.sim.program.lines.get(m.line).map(|s| s.trim()).unwrap_or(""),
                    tool,
                    angles,
                    local.x,
                    local.y,
                    local.z,
                    match m.kind {
                        SimMoveKind::Rapid => "rapid".to_string(),
                        SimMoveKind::Feed => format!("F{:.0}", m.rate),
                    },
                    st.sim.vox.removed_fraction() * 100.0
                )
            }
            None => String::new(),
        };
        ui.label(RichText::new(pos_text).monospace());
        if exit {
            self.stop_simulation();
        }
    }

    /// Problems list in the right panel.
    pub fn sim_report(&mut self, ui: &mut egui::Ui) {
        let Some(st) = &mut self.simstate else { return };
        let serious = st.sim.events.iter().filter(|e| e.kind.is_serious()).count();
        let notes = st.sim.events.len() - serious;
        let (txt, col) = if serious > 0 {
            (format!("{serious} problem(s) so far"), Color32::from_rgb(240, 90, 90))
        } else if st.sim.finished() {
            ("No collisions or gouges".to_string(), Color32::from_rgb(110, 210, 130))
        } else {
            ("No problems so far".to_string(), Color32::from_rgb(170, 200, 170))
        };
        ui.label(RichText::new("Simulation").strong());
        ui.label(RichText::new(txt).color(col).strong());
        if notes > 0 {
            ui.label(RichText::new(format!("{notes} note(s)")).weak().small());
        }
        let mut jump = None;
        egui::ScrollArea::vertical().id_salt("sim_events").max_height(200.0).show(ui, |ui| {
            for e in &st.sim.events {
                let col = if e.kind.is_serious() { Color32::from_rgb(240, 120, 110) } else { Color32::from_rgb(200, 180, 120) };
                let label = format!("line {}: {}", e.line + 1, e.kind.label());
                if ui.add(egui::Label::new(RichText::new(label).color(col).small()).sense(egui::Sense::click())).on_hover_text("Go to this moment").clicked() {
                    jump = Some(e.move_index);
                }
            }
        });
        if let Some(mi) = jump {
            let m = &st.sim.program.moves[mi];
            st.target = m.t0 + m.dur;
            st.playing = false;
        }
        ui.label(
            RichText::new("Colours: cut faces take their setup's colour; red is a gouge; tan is untouched stock; grey is the fixture.")
                .weak()
                .small(),
        );
    }

    /// For the G-code tab: the line to highlight, and whether to scroll to it.
    pub fn sim_gcode_line(&mut self) -> Option<(usize, bool)> {
        let st = self.simstate.as_mut()?;
        let line = st.sim.current_move()?.line;
        let scroll = st.follow_gcode && st.scrolled_line != Some(line);
        st.scrolled_line = Some(line);
        Some((line, scroll))
    }

    /// No simulation, or one that has caught up and drawn everything.
    pub fn sim_settled(&self) -> bool {
        self.simstate.as_ref().is_none_or(|s| s.sim.time >= s.target - 1e-9 && s.pending.is_empty() && !s.playing)
    }

    pub fn sim_source_is_result(&self) -> bool {
        self.simstate.as_ref().is_some_and(|s| s.source == "generated program")
    }
}
