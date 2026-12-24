//! TiltCAM desktop app: STL → 3+2 tilted-workplane toolpaths → Fanuc G68.2 G-code.

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod simview;
mod update;
mod view3d;

use camcore::frame::EulerZXZ;
use camcore::machine::MachineConfig;
use camcore::mesh::{primitives, Mesh};
use camcore::ops::{OpKind, Operation, RasterDir, Tool, ToolKind};
use camcore::project::{generate, setup_name, GenResult, Part, Project, Setup, WcsOrigin};
use eframe::egui;
use egui::{Color32, RichText};
use glam::{DVec3, Mat4, Vec3};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{channel, Receiver};
use std::sync::{Arc, Mutex};
use view3d::{push_box, push_line, Camera, PaintParams, Renderer};

fn main() -> eframe::Result {
    if let Some(flag) = std::env::args().skip(1).find(|a| a == "--check-update" || a == "--update") {
        std::process::exit(update::run_cli(flag == "--update"));
    }
    update::cleanup();
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([1500.0, 920.0]).with_min_inner_size([900.0, 600.0]).with_title(format!("TiltCAM {}", update::CURRENT_VERSION)),
        depth_buffer: 24,
        multisampling: 4,
        renderer: eframe::Renderer::Glow,
        ..Default::default()
    };
    let args = StartArgs::parse();
    eframe::run_native("TiltCAM", options, Box::new(move |cc| {
        let mut app = App::new(cc)?;
        app.start = args;
        Ok(Box::new(app))
    }))
}

/// Command line: `tiltcam [part.stl | project.toml] [--machine m.toml] [--demo] [--auto] [--generate] [--simulate <seconds|end>] [--screenshot out.png]`
#[derive(Default)]
struct StartArgs {
    open: Option<PathBuf>,
    machine: Option<PathBuf>,
    demo: bool,
    auto: bool,
    generate: bool,
    screenshot: Option<PathBuf>,
    tab_gcode: bool,
    machine_view: bool,
    /// Simulate the generated program up to this many seconds (inf = end).
    simulate: Option<f64>,
    done: bool,
}

impl StartArgs {
    fn parse() -> Self {
        let mut a = StartArgs::default();
        let mut it = std::env::args().skip(1);
        while let Some(s) = it.next() {
            match s.as_str() {
                "--demo" => a.demo = true,
                "--auto" => a.auto = true,
                "--generate" => a.generate = true,
                "--gcode" => a.tab_gcode = true,
                "--machine-view" => a.machine_view = true,
                "--machine" => a.machine = it.next().map(PathBuf::from),
                "--screenshot" => a.screenshot = it.next().map(PathBuf::from),
                "--simulate" => a.simulate = it.next().map(|v| v.parse::<f64>().unwrap_or(f64::INFINITY)),
                _ if !s.starts_with('-') => a.open = Some(PathBuf::from(s)),
                _ => {}
            }
        }
        a
    }
}

const SETUP_COLORS: [[f32; 3]; 8] = [
    [0.36, 0.62, 0.95],
    [0.95, 0.55, 0.25],
    [0.40, 0.80, 0.45],
    [0.85, 0.40, 0.75],
    [0.95, 0.85, 0.30],
    [0.35, 0.85, 0.85],
    [0.75, 0.55, 0.40],
    [0.60, 0.60, 0.95],
];
const PART_GREY: [f32; 3] = [0.72, 0.74, 0.78];
const UNASSIGNED: [f32; 3] = [0.85, 0.25, 0.25];

fn op_color(k: OpKind) -> [f32; 3] {
    match k {
        OpKind::Face => [0.95, 0.75, 0.30],
        OpKind::Rough => [1.0, 0.55, 0.12],
        OpKind::RasterFinish => [0.25, 0.90, 0.45],
        OpKind::WaterlineFinish => [0.35, 0.65, 1.0],
        OpKind::Drill => [1.0, 1.0, 0.2],
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Tab {
    View,
    GCode,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Scope {
    All,
    Setup,
    Op,
}

struct ViewOpts {
    part: bool,
    stock: bool,
    fixture: bool,
    toolpaths: bool,
    rapids: bool,
    frames: bool,
    color_by_setup: bool,
    machine_view: bool,
    lines_on_top: bool,
    scope: Scope,
}

enum Msg {
    Progress(f32, String),
    Done(Result<GenResult, String>),
}

struct Job {
    rx: Receiver<Msg>,
    cancel: Arc<AtomicBool>,
    progress: f32,
    status: String,
    started: std::time::Instant,
    /// Snapshot of the project the job runs on.
    project: Project,
}

struct App {
    machine: MachineConfig,
    machine_path: Option<PathBuf>,
    machine_text: String,
    machine_err: Option<String>,
    show_machine: bool,
    show_tools: bool,
    show_help: bool,

    project: Project,
    project_path: Option<PathBuf>,
    mesh_stl: Option<Mesh>,
    part: Option<Arc<Part>>,

    result: Option<GenResult>,
    /// Project the result was generated from (for display after edits).
    result_project: Option<Project>,
    stale: bool,
    gcode_lines: Vec<String>,

    sel_setup: Option<usize>,
    sel_op: Option<usize>,
    picked: Option<(DVec3, DVec3)>,

    camera: Camera,
    renderer: Arc<Mutex<Renderer>>,
    view: ViewOpts,
    tab: Tab,
    dirty_mesh: bool,
    dirty_lines: bool,

    job: Option<Job>,
    log: Vec<(bool, String)>,
    last_dir: Option<PathBuf>,
    start: StartArgs,
    frames: u64,

    upd: UpdateUi,
    /// Machine simulation, while one is open.
    simstate: Option<simview::SimState>,
    /// Look for a new release when the app starts.
    auto_update_check: bool,
    /// Release the user chose to skip; not offered again at startup.
    skipped_version: Option<String>,
}

/// Self-update state, driven by background threads that report on `rx`.
#[derive(Default)]
struct UpdateUi {
    state: UpdState,
    rx: Option<Receiver<UpdMsg>>,
}

#[derive(Default)]
enum UpdState {
    #[default]
    Idle,
    Checking { manual: bool },
    Available(update::Manifest),
    Installing { version: String, progress: Arc<update::Progress> },
    Message { title: String, text: String, url: Option<String> },
}

enum UpdMsg {
    Checked { manual: bool, result: Result<Option<update::Manifest>, String> },
    Installed { result: Result<update::Installed, String>, url: String },
}

impl App {
    fn new(cc: &eframe::CreationContext) -> Result<Self, Box<dyn std::error::Error + Send + Sync>> {
        let gl = cc.gl.as_ref().ok_or("TiltCAM needs the OpenGL (glow) backend")?;
        let renderer = Renderer::new(gl).map_err(|e| format!("shader error: {e}"))?;
        let mut machine = MachineConfig::default_trunnion_ac_w();
        let mut machine_text = camcore::machine::DEFAULT_MACHINE_TOML.to_string();
        let mut last_dir = None;
        let mut machine_path = None;
        let mut auto_update_check = true;
        let mut skipped_version = None;
        if let Some(st) = cc.storage {
            auto_update_check = eframe::get_value::<bool>(st, "auto_update_check").unwrap_or(true);
            skipped_version = eframe::get_value::<String>(st, "skipped_version");
            if let Some(t) = eframe::get_value::<String>(st, "machine_toml")
                && let Ok(m) = MachineConfig::from_toml(&t) {
                    machine = m;
                    machine_text = t;
                }
            last_dir = eframe::get_value::<PathBuf>(st, "last_dir");
            machine_path = eframe::get_value::<PathBuf>(st, "machine_path");
        }

        cc.egui_ctx.set_theme(egui::Theme::Dark);
        let mut style = (*cc.egui_ctx.global_style()).clone();
        style.spacing.item_spacing = egui::vec2(6.0, 5.0);
        cc.egui_ctx.set_global_style(style);
        Ok(App {
            machine,
            machine_path,
            machine_text,
            machine_err: None,
            show_machine: false,
            show_tools: false,
            show_help: false,
            project: Project::default(),
            project_path: None,
            mesh_stl: None,
            part: None,
            result: None,
            result_project: None,
            stale: false,
            gcode_lines: vec![],
            sel_setup: None,
            sel_op: None,
            picked: None,
            camera: Camera::default(),
            renderer: Arc::new(Mutex::new(renderer)),
            view: ViewOpts {
                part: true,
                stock: true,
                fixture: false,
                toolpaths: true,
                rapids: false,
                frames: true,
                color_by_setup: true,
                machine_view: false,
                lines_on_top: false,
                scope: Scope::Setup,
            },
            tab: Tab::View,
            dirty_mesh: true,
            dirty_lines: true,
            upd: UpdateUi::default(),
            simstate: None,
            auto_update_check,
            skipped_version,
            job: None,
            log: vec![(false, "Open an STL (File > Open STL…) or try File > Load demo part.".into())],
            last_dir,
            start: StartArgs::default(),
            frames: 0,
        })
    }

    fn info(&mut self, s: impl Into<String>) {
        self.log.push((false, s.into()));
    }
    fn warn(&mut self, s: impl Into<String>) {
        self.log.push((true, s.into()));
    }

    // ---------- model state ----------

    fn rebuild_part(&mut self) {
        self.part = self.mesh_stl.as_ref().map(|m| Arc::new(Part::new(m, &self.project)));
        self.invalidate();
        self.dirty_mesh = true;
    }

    fn invalidate(&mut self) {
        if self.sim_source_is_result() {
            self.stop_simulation();
        }
        if self.result.is_some() {
            self.stale = true;
        }
        self.dirty_lines = true;
    }

    fn set_mesh(&mut self, mesh: Mesh, name: &str) {
        self.info(format!("Loaded {name}: {} triangles", mesh.tris.len()));
        self.mesh_stl = Some(mesh);
        self.result = None;
        self.result_project = None;
        self.gcode_lines.clear();
        self.rebuild_part();
        if let Some(p) = &self.part {
            self.camera.fit(p.stock_lo.as_vec3(), p.stock_hi.as_vec3());
        }
    }

    fn load_stl(&mut self, path: &Path) {
        match Mesh::load_stl(path, self.project.stl_scale) {
            Ok(m) => {
                self.project.stl_path = Some(path.display().to_string());
                if self.project_path.is_none() {
                    self.project.name = path.file_stem().map(|s| s.to_string_lossy().to_uppercase()).unwrap_or_default();
                }
                self.set_mesh(m, &path.display().to_string());
            }
            Err(e) => self.warn(format!("{e:#}")),
        }
    }

    fn load_project(&mut self, path: &Path) {
        match Project::load(path) {
            Ok(p) => {
                self.project = p;
                self.project_path = Some(path.to_path_buf());
                self.sel_setup = if self.project.setups.is_empty() { None } else { Some(0) };
                self.sel_op = None;
                if let Some(stl) = self.project.stl_path.clone() {
                    let mut sp = PathBuf::from(&stl);
                    if sp.is_relative() {
                        sp = path.parent().unwrap_or(Path::new(".")).join(sp);
                    }
                    match Mesh::load_stl(&sp, self.project.stl_scale) {
                        Ok(m) => self.set_mesh(m, &sp.display().to_string()),
                        Err(e) => self.warn(format!("project STL: {e:#}")),
                    }
                }
                self.info(format!("Opened project {}", path.display()));
            }
            Err(e) => self.warn(format!("{e:#}")),
        }
    }

    fn save_project(&mut self, path: &Path) {
        let mut p = self.project.clone();
        // store the STL path relative to the project when possible
        if let (Some(stl), Some(dir)) = (&p.stl_path, path.parent())
            && let Ok(rel) = Path::new(stl).strip_prefix(dir) {
                p.stl_path = Some(rel.display().to_string());
            }
        match p.save(path) {
            Ok(()) => {
                self.project_path = Some(path.to_path_buf());
                self.info(format!("Saved project {}", path.display()));
            }
            Err(e) => self.warn(format!("{e:#}")),
        }
    }

    fn apply_machine_text(&mut self) {
        match MachineConfig::from_toml(&self.machine_text) {
            Ok(m) => {
                self.machine = m;
                self.machine_err = None;
                self.invalidate();
                self.info(format!("Machine: {}", self.machine.name));
            }
            Err(e) => self.machine_err = Some(format!("{e:#}")),
        }
    }

    fn auto_setups(&mut self) {
        let Some(part) = self.part.clone() else { return };
        let notes = self.project.auto_setups(&self.machine, &part);
        if notes.is_empty() {
            self.warn("No reachable workplanes found - check the machine's rotary limits.");
        }
        for n in notes {
            self.info(n);
        }
        self.sel_setup = if self.project.setups.is_empty() { None } else { Some(0) };
        self.sel_op = None;
        self.invalidate();
    }

    fn start_generate(&mut self) {
        let Some(part) = self.part.clone() else { return };
        if self.job.is_some() {
            return;
        }
        let (tx, rx) = channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let project = self.project.clone();
        let machine = self.machine.clone();
        let c2 = cancel.clone();
        let snapshot = project.clone();
        std::thread::spawn(move || {
            let tx2 = tx.clone();
            let progress = move |f: f32, s: &str| {
                let _ = tx2.send(Msg::Progress(f, s.to_string()));
            };
            let r = generate(&project, &machine, &part, &progress, &c2).map_err(|e| format!("{e:#}"));
            let _ = tx.send(Msg::Done(r));
        });
        self.job = Some(Job { rx, cancel, progress: 0.0, status: "Starting".into(), started: std::time::Instant::now(), project: snapshot });
    }

    fn poll_job(&mut self, ctx: &egui::Context) {
        let mut finished = None;
        if let Some(job) = &mut self.job {
            while let Ok(m) = job.rx.try_recv() {
                match m {
                    Msg::Progress(f, s) => {
                        job.progress = f;
                        job.status = s;
                    }
                    Msg::Done(r) => finished = Some(r),
                }
            }
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
        }
        if let Some(r) = finished {
            let job = self.job.take().unwrap();
            match r {
                Ok(res) => {
                    let secs = job.started.elapsed().as_secs_f64();
                    self.info(format!("Generated {} operations, {} lines of G-code in {secs:.1}s", res.ops.len(), res.gcode.lines().count()));
                    for w in &res.warnings {
                        let is_note = w.contains("note:");
                        self.log.push((!is_note, w.clone()));
                    }
                    self.gcode_lines = res.gcode.lines().map(|s| s.to_string()).collect();
                    if self.sim_source_is_result() {
                        self.stop_simulation();
                    }
                    self.result = Some(res);
                    self.result_project = Some(job.project);
                    self.stale = false;
                    self.dirty_mesh = true;
                    self.dirty_lines = true;
                }
                Err(e) => self.warn(format!("Generation failed: {e}")),
            }
        }
    }

    fn export_gcode(&mut self) {
        let Some(res) = &self.result else { return };
        let gcode = res.gcode.clone();
        let name = format!("{}.nc", if self.project.name.is_empty() { "program" } else { &self.project.name });
        if let Some(p) = self.file_dialog().add_filter("NC program", &["nc", "tap", "txt", "cnc"]).set_file_name(&name).save_file() {
            self.remember_dir(&p);
            match std::fs::write(&p, gcode) {
                Ok(()) => self.info(format!("Wrote {}", p.display())),
                Err(e) => self.warn(format!("{e}")),
            }
        }
    }

    /// Export all setups, or only `which`, to a setups file.
    fn export_setups(&mut self, which: Option<usize>) {
        if self.project.setups.is_empty() {
            return;
        }
        let stem = match which.and_then(|i| self.project.setups.get(i)) {
            Some(s) => format!("{}_{}", self.project.name, s.name),
            None => format!("{}_setups", self.project.name),
        };
        let stem: String = stem.chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' { c } else { '_' }).collect();
        let Some(p) = self.file_dialog().add_filter("TiltCAM setups", &["toml"]).set_file_name(format!("{stem}.toml")).save_file() else { return };
        self.remember_dir(&p);
        let sel = which.map(|i| vec![i]);
        match self.project.export_setups(&p, sel.as_deref()) {
            Ok(n) => self.info(format!("Exported {n} setup(s) with their operations and tools to {}", p.display())),
            Err(e) => self.warn(format!("{e:#}")),
        }
    }

    /// Import setups from a file, adding to or replacing the current ones.
    fn import_setups(&mut self, replace: bool) {
        let Some(p) = self.file_dialog().add_filter("TiltCAM setups", &["toml"]).pick_file() else { return };
        self.remember_dir(&p);
        let before = self.project.setups.len();
        match self.project.import_setups(&p, replace) {
            Ok((n, notes)) => {
                self.info(format!("Imported {n} setup(s) from {}{}", p.display(), if replace { ", replacing the previous ones" } else { "" }));
                for note in notes {
                    self.warn(note);
                }
                self.sel_setup = Some(if replace { 0 } else { before });
                self.sel_op = None;
                self.invalidate();
            }
            Err(e) => self.warn(format!("{e:#}")),
        }
    }

    fn setups_menu_items(&mut self, ui: &mut egui::Ui) {
        let has = !self.project.setups.is_empty();
        ui.menu_button("Export setups", |ui| {
            if ui.add_enabled(has, egui::Button::new("All setups…")).clicked() {
                ui.close();
                self.export_setups(None);
            }
            let sel = self.sel_setup.filter(|&i| i < self.project.setups.len());
            let label = match sel {
                Some(i) => format!("Selected setup ({})…", self.project.setups[i].name),
                None => "Selected setup…".to_string(),
            };
            if ui.add_enabled(sel.is_some(), egui::Button::new(label)).clicked() {
                ui.close();
                self.export_setups(sel);
            }
        });
        ui.menu_button("Import setups", |ui| {
            if ui.button("Add to current setups…").clicked() {
                ui.close();
                self.import_setups(false);
            }
            if ui.button("Replace current setups…").clicked() {
                ui.close();
                self.import_setups(true);
            }
        });
    }

    fn file_dialog(&self) -> rfd::FileDialog {
        let d = rfd::FileDialog::new();
        match &self.last_dir {
            Some(p) => d.set_directory(p),
            None => d,
        }
    }

    fn remember_dir(&mut self, p: &Path) {
        self.last_dir = p.parent().map(|d| d.to_path_buf());
    }

    // ---------- scene building ----------

    fn build_mesh(&self) -> Vec<f32> {
        let Some(part) = &self.part else { return vec![] };
        if !self.view.part {
            return vec![];
        }
        let face_setup = self.result.as_ref().filter(|_| self.view.color_by_setup && !self.stale).map(|r| &r.face_setup);
        let mut v = Vec::with_capacity(part.mesh.tris.len() * 27);
        for (i, t) in part.mesh.tris.iter().enumerate() {
            let n = part.mesh.normals[i];
            let c = match face_setup {
                Some(fs) if fs.len() == part.mesh.tris.len() => match fs[i] {
                    Some(s) => SETUP_COLORS[s % SETUP_COLORS.len()],
                    None if n.z < -0.999 => PART_GREY,
                    None => UNASSIGNED,
                },
                _ => PART_GREY,
            };
            for p in t {
                v.extend_from_slice(&[p.x as f32, p.y as f32, p.z as f32, n.x as f32, n.y as f32, n.z as f32, c[0], c[1], c[2]]);
            }
        }
        v
    }

    fn build_lines(&self) -> (Vec<f32>, Vec<f32>) {
        let mut lines = Vec::new();
        let mut overlay = Vec::new();
        let Some(part) = &self.part else { return (lines, overlay) };
        if self.view.stock {
            push_box(&mut lines, part.stock_lo.as_vec3(), part.stock_hi.as_vec3(), [0.45, 0.47, 0.52]);
        }
        if self.view.fixture && !part.fixture.tris.is_empty() {
            let (lo, hi) = part.fixture.bbox();
            push_box(&mut lines, lo.as_vec3(), hi.as_vec3(), [0.55, 0.35, 0.25]);
        }
        let size = (part.stock_hi - part.stock_lo).length() as f32;
        if self.view.frames {
            let l = size * 0.18;
            // WCS triad
            push_line(&mut overlay, Vec3::ZERO, Vec3::X * l * 0.6, [0.6, 0.3, 0.3]);
            push_line(&mut overlay, Vec3::ZERO, Vec3::Y * l * 0.6, [0.3, 0.6, 0.3]);
            push_line(&mut overlay, Vec3::ZERO, Vec3::Z * l * 0.6, [0.3, 0.3, 0.6]);
            for (i, s) in self.project.setups.iter().enumerate() {
                if !s.enabled {
                    continue;
                }
                let f = s.frame();
                let o = f.origin.as_vec3();
                let sel = self.sel_setup == Some(i);
                let k = if sel { 1.0 } else { 0.45 };
                let ll = if sel { l * 1.3 } else { l };
                push_line(&mut overlay, o, o + f.rot.x_axis.as_vec3() * ll, [1.0 * k, 0.25 * k, 0.25 * k]);
                push_line(&mut overlay, o, o + f.rot.y_axis.as_vec3() * ll, [0.25 * k, 1.0 * k, 0.25 * k]);
                let c = SETUP_COLORS[i % SETUP_COLORS.len()];
                push_line(&mut overlay, o, o + f.rot.z_axis.as_vec3() * ll * 1.6, [c[0] * k + 0.2, c[1] * k + 0.2, c[2] * k + 0.2]);
            }
        }
        if let Some((p, n)) = self.picked {
            let p = p.as_vec3();
            push_line(&mut overlay, p, p + n.as_vec3() * size * 0.12, [1.0, 1.0, 1.0]);
        }
        if let (true, Some(res), Some(rp)) = (self.view.toolpaths, &self.result, &self.result_project) {
            for r in &res.ops {
                match self.view.scope {
                    Scope::All => {}
                    Scope::Setup if Some(r.setup) != self.sel_setup => continue,
                    Scope::Op if Some(r.setup) != self.sel_setup || Some(r.op) != self.sel_op => continue,
                    _ => {}
                }
                let f = res.setups[r.setup].frame;
                let kind = rp.setups[r.setup].operations[r.op].kind;
                let c = op_color(kind);
                for w in r.toolpath.moves.windows(2) {
                    let rapid = w[1].kind == camcore::toolpath::MoveKind::Rapid;
                    if rapid && !self.view.rapids {
                        continue;
                    }
                    let col = if rapid { [0.9, 0.2, 0.2] } else { c };
                    push_line(&mut lines, f.to_world(w[0].p).as_vec3(), f.to_world(w[1].p).as_vec3(), col);
                }
                for h in &r.toolpath.holes {
                    let a = f.to_world(DVec3::new(h.x, h.y, h.top + r.toolpath.retract_gap));
                    let b = f.to_world(DVec3::new(h.x, h.y, h.bottom));
                    push_line(&mut lines, a.as_vec3(), b.as_vec3(), c);
                    // small cross at the mouth
                    let m = f.to_world(DVec3::new(h.x, h.y, h.top));
                    let rr = h.diameter * 0.5;
                    push_line(&mut lines, (m - f.rot.x_axis * rr).as_vec3(), (m + f.rot.x_axis * rr).as_vec3(), c);
                    push_line(&mut lines, (m - f.rot.y_axis * rr).as_vec3(), (m + f.rot.y_axis * rr).as_vec3(), c);
                }
            }
        }
        (lines, overlay)
    }

    /// Model transform: identity, or the machine pose of the selected setup.
    fn model_and_tool(&self) -> (Mat4, Option<Vec3>) {
        if let Some(mt) = self.sim_model() {
            return mt;
        }
        if !self.view.machine_view {
            return (Mat4::IDENTITY, None);
        }
        let Some(s) = self.sel_setup.and_then(|i| self.project.setups.get(i)) else { return (Mat4::IDENTITY, None) };
        let Some(sol) = self.machine.kinematics.solve(s.frame().tool_axis()) else { return (Mat4::IDENTITY, None) };
        let (r, t) = self.machine.kinematics.machine_pose(sol);
        let m = glam::Mat3::from_cols(r.x_axis.as_vec3(), r.y_axis.as_vec3(), r.z_axis.as_vec3());
        (Mat4::from_mat3(m), Some(t.as_vec3()))
    }

    // ---------- UI ----------

    fn menu_bar(&mut self, ui: &mut egui::Ui) {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("File", |ui| {
                if ui.button("Open STL…").clicked() {
                    ui.close();
                    if let Some(p) = self.file_dialog().add_filter("STL", &["stl", "STL"]).pick_file() {
                        self.remember_dir(&p);
                        self.load_stl(&p);
                    }
                }
                if ui.button("Load demo part").clicked() {
                    ui.close();
                    self.project = Project { name: "DEMO".into(), ..Default::default() };
                    self.project_path = None;
                    self.set_mesh(primitives::demo_part(), "demo part");
                }
                ui.separator();
                if ui.button("Open project…").clicked() {
                    ui.close();
                    if let Some(p) = self.file_dialog().add_filter("TiltCAM project", &["toml"]).pick_file() {
                        self.remember_dir(&p);
                        self.load_project(&p);
                    }
                }
                if ui.button("Save project").clicked() {
                    ui.close();
                    let target = self.project_path.clone().or_else(|| self.file_dialog().add_filter("TiltCAM project", &["toml"]).set_file_name(format!("{}.toml", self.project.name)).save_file());
                    if let Some(p) = target {
                        self.remember_dir(&p);
                        self.save_project(&p);
                    }
                }
                if ui.button("Save project as…").clicked() {
                    ui.close();
                    if let Some(p) = self.file_dialog().add_filter("TiltCAM project", &["toml"]).set_file_name(format!("{}.toml", self.project.name)).save_file() {
                        self.remember_dir(&p);
                        self.save_project(&p);
                    }
                }
                ui.separator();
                self.setups_menu_items(ui);
                ui.separator();
                if ui.add_enabled(self.result.is_some(), egui::Button::new("Export G-code…")).clicked() {
                    ui.close();
                    self.export_gcode();
                }
                if ui
                    .add_enabled(self.part.is_some(), egui::Button::new("Simulate G-code file…"))
                    .on_hover_text("Simulate any program for this machine against the loaded part's stock and fixture")
                    .clicked()
                {
                    ui.close();
                    self.simulate_file();
                }
            });
            ui.menu_button("Machine", |ui| {
                if ui.button("Edit machine…").clicked() {
                    ui.close();
                    self.show_machine = true;
                }
                if ui.button("Load machine file…").clicked() {
                    ui.close();
                    if let Some(p) = self.file_dialog().add_filter("Machine (TOML)", &["toml"]).pick_file() {
                        self.remember_dir(&p);
                        match std::fs::read_to_string(&p) {
                            Ok(t) => {
                                self.machine_text = t;
                                self.machine_path = Some(p);
                                self.apply_machine_text();
                                if let Some(e) = self.machine_err.clone() {
                                    self.warn(format!("Machine file: {e}"));
                                    self.show_machine = true;
                                }
                            }
                            Err(e) => self.warn(format!("{e}")),
                        }
                    }
                }
                if ui.button("Save machine file as…").clicked() {
                    ui.close();
                    if let Some(p) = self.file_dialog().add_filter("Machine (TOML)", &["toml"]).set_file_name("machine.toml").save_file() {
                        self.remember_dir(&p);
                        match std::fs::write(&p, &self.machine_text) {
                            Ok(()) => {
                                self.machine_path = Some(p.clone());
                                self.info(format!("Saved {}", p.display()));
                            }
                            Err(e) => self.warn(format!("{e}")),
                        }
                    }
                }
                if ui.button("Reset to built-in default").clicked() {
                    ui.close();
                    self.machine_text = camcore::machine::DEFAULT_MACHINE_TOML.to_string();
                    self.machine_path = None;
                    self.apply_machine_text();
                }
            });
            ui.menu_button("Tools", |ui| {
                if ui.button("Tool library…").clicked() {
                    ui.close();
                    self.show_tools = true;
                }
            });
            ui.menu_button("Help", |ui| {
                if ui.button("Quick guide").clicked() {
                    ui.close();
                    self.show_help = true;
                }
                ui.separator();
                if ui.button("Check for updates...").clicked() {
                    ui.close();
                    self.start_update_check(ui.ctx(), true);
                }
                ui.checkbox(&mut self.auto_update_check, "Check for updates at startup");
                ui.label(RichText::new(format!("TiltCAM {}", update::CURRENT_VERSION)).weak().small());
            });
        });
    }

    fn left_panel(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            self.part_section(ui);
            ui.add_space(4.0);
            self.machine_section(ui);
            ui.add_space(4.0);
            self.setups_section(ui);
            ui.add_space(4.0);
            self.ops_section(ui);
        });
    }

    fn part_section(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(RichText::new("Part & stock").strong()).default_open(true).show(ui, |ui| {
            match (&self.part, &self.project.stl_path) {
                (Some(p), path) => {
                    let name = path.as_deref().map(|s| Path::new(s).file_name().map(|f| f.to_string_lossy().to_string()).unwrap_or_default()).unwrap_or_else(|| "demo part".into());
                    ui.label(format!("{name} · {} triangles", p.mesh.tris.len()));
                    let (lo, hi) = p.mesh.bbox();
                    let e = hi - lo;
                    ui.label(RichText::new(format!("Size {:.2} × {:.2} × {:.2} mm", e.x, e.y, e.z)).weak());
                }
                _ => {
                    ui.label("No part loaded.");
                }
            }
            let mut changed = false;
            egui::Grid::new("part_grid").num_columns(2).show(ui, |ui| {
                ui.label("Program name");
                ui.text_edit_singleline(&mut self.project.name);
                ui.end_row();
                ui.label("STL units");
                let mut inch = self.project.stl_scale == 25.4;
                egui::ComboBox::from_id_salt("units").selected_text(if inch { "inch" } else { "mm" }).show_ui(ui, |ui| {
                    if ui.selectable_value(&mut inch, false, "mm").changed() || ui.selectable_value(&mut inch, true, "inch").changed() {
                        self.project.stl_scale = if inch { 25.4 } else { 1.0 };
                        if let Some(p) = self.project.stl_path.clone() {
                            self.load_stl(Path::new(&p));
                        }
                    }
                });
                ui.end_row();
                ui.label("WCS (G54) origin");
                egui::ComboBox::from_id_salt("wcs").selected_text(self.project.wcs_origin.label()).show_ui(ui, |ui| {
                    for w in WcsOrigin::ALL {
                        changed |= ui.selectable_value(&mut self.project.wcs_origin, w, w.label()).changed();
                    }
                });
                ui.end_row();
                ui.label("Stock margin XY");
                changed |= ui.add(egui::DragValue::new(&mut self.project.stock.margin_xy).speed(0.1).range(0.0..=100.0).suffix(" mm")).changed();
                ui.end_row();
                ui.label("Stock margin top");
                changed |= ui.add(egui::DragValue::new(&mut self.project.stock.margin_top).speed(0.1).range(0.0..=100.0).suffix(" mm")).changed();
                ui.end_row();
                ui.label("Stock margin bottom");
                changed |= ui.add(egui::DragValue::new(&mut self.project.stock.margin_bottom).speed(0.1).range(0.0..=100.0).suffix(" mm")).changed();
                ui.end_row();
                ui.label("Fixture block").on_hover_text("Solid block under the stock that cutter and holder must avoid (vise / pedestal).");
                changed |= ui.checkbox(&mut self.project.fixture.enabled, "keep cutter out").changed();
                ui.end_row();
                if self.project.fixture.enabled {
                    ui.label("Fixture XY margin").on_hover_text("Extends the block beyond the stock footprint (negative = narrower pedestal).");
                    changed |= ui.add(egui::DragValue::new(&mut self.project.fixture.xy_margin).speed(0.1).range(-200.0..=200.0).suffix(" mm")).changed();
                    ui.end_row();
                    ui.label("Fixture top Z");
                    let mut auto = self.project.fixture.top_z.is_none();
                    ui.horizontal(|ui| {
                        if ui.checkbox(&mut auto, "stock bottom").changed() {
                            self.project.fixture.top_z = if auto { None } else { Some(self.part.as_ref().map(|p| p.stock_lo.z).unwrap_or(0.0)) };
                            changed = true;
                        }
                        if let Some(z) = &mut self.project.fixture.top_z {
                            changed |= ui.add(egui::DragValue::new(z).speed(0.1).suffix(" mm")).changed();
                        }
                    });
                    ui.end_row();
                }
                ui.label("Resolution").on_hover_text("Heightmap grid spacing. 0 = automatic. Smaller is more accurate and slower.");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut self.project.settings.resolution).speed(0.005).range(0.0..=2.0).suffix(" mm"));
                    if self.project.settings.resolution == 0.0
                        && let Some(p) = &self.part {
                            ui.label(RichText::new(format!("auto {:.3}", p.auto_resolution())).weak());
                        }
                });
                ui.end_row();
            });
            if changed {
                self.rebuild_part();
            }
        });
    }

    fn machine_section(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(RichText::new("Machine").strong()).default_open(true).show(ui, |ui| {
            let k = &self.machine.kinematics;
            ui.label(RichText::new(&self.machine.name).color(ui.visuals().strong_text_color()));
            let kind = match k.kind {
                camcore::machine::KinematicType::TableTable => "table/table",
                camcore::machine::KinematicType::HeadHead => "head/head",
                camcore::machine::KinematicType::HeadTable => "head/table",
            };
            ui.label(format!(
                "{kind}: {} {:.0}…{:.0}°, {} {}",
                k.primary.name,
                k.primary.min,
                k.primary.max,
                k.secondary.name,
                if k.secondary.continuous { "continuous".to_string() } else { format!("{:.0}…{:.0}°", k.secondary.min, k.secondary.max) }
            ));
            if let Some(x) = &self.machine.extra_linear {
                ui.label(format!(
                    "6th axis {} {}",
                    x.name,
                    match x.program_position {
                        Some(p) => format!("held at {p:.3}"),
                        None => "not commanded".into(),
                    }
                ));
            }
            if let Some(p) = &self.machine_path {
                ui.label(RichText::new(p.display().to_string()).weak().small());
            }
            ui.horizontal(|ui| {
                if ui.button("Edit…").clicked() {
                    self.show_machine = true;
                }
                if ui.button("Load…").clicked()
                    && let Some(p) = self.file_dialog().add_filter("Machine (TOML)", &["toml"]).pick_file() {
                        self.remember_dir(&p);
                        if let Ok(t) = std::fs::read_to_string(&p) {
                            self.machine_text = t;
                            self.machine_path = Some(p);
                            self.apply_machine_text();
                            if self.machine_err.is_some() {
                                self.show_machine = true;
                            }
                        }
                    }
            });
        });
    }

    fn setups_section(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new(RichText::new("Setups (tilted workplanes)").strong()).default_open(true).show(ui, |ui| {
            ui.horizontal(|ui| {
                if ui.add_enabled(self.part.is_some(), egui::Button::new("Auto-pick")).on_hover_text("Choose workplanes from the part geometry and the machine's reach, with default operations").clicked() {
                    self.auto_setups();
                }
                ui.menu_button("Import/Export", |ui| {
                    self.setups_menu_items(ui);
                })
                .response
                .on_hover_text("Save setups (with their operations and tools) to reuse on other parts, or load them");
                if ui.button("+ Add").clicked() {
                    let ops = self.project.default_ops();
                    self.project.setups.push(Setup { name: format!("PLANE {}", self.project.setups.len() + 1), enabled: true, origin: [0.0; 3], euler: EulerZXZ::default(), operations: ops });
                    self.sel_setup = Some(self.project.setups.len() - 1);
                    self.sel_op = None;
                    self.invalidate();
                }
                if let Some((_, n)) = self.picked
                    && ui.button("+ From picked face").on_hover_text("New setup with the tool axis normal to the picked face").clicked() {
                        let ops = self.project.default_ops();
                        let i = self.project.setups.len();
                        self.project.setups.push(Setup { name: setup_name(n, i), enabled: true, origin: [0.0; 3], euler: EulerZXZ::from_tool_axis(n), operations: ops });
                        self.sel_setup = Some(i);
                        self.sel_op = None;
                        self.invalidate();
                    }
            });
            let mut action: Option<(usize, i32)> = None; // (index, -1 up / +1 down / 0 delete / 2 duplicate)
            let pn = self.machine.kinematics.primary.name.clone();
            let sn = self.machine.kinematics.secondary.name.clone();
            for (i, s) in self.project.setups.iter_mut().enumerate() {
                let sol = self.machine.kinematics.solve(s.frame().tool_axis());
                ui.horizontal(|ui| {
                    let c = SETUP_COLORS[i % SETUP_COLORS.len()];
                    let (r, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
                    ui.painter().rect_filled(r, 2.0, Color32::from_rgb((c[0] * 255.0) as u8, (c[1] * 255.0) as u8, (c[2] * 255.0) as u8));
                    if ui.checkbox(&mut s.enabled, "").changed() {
                        self.stale |= self.result.is_some();
                        self.dirty_lines = true;
                    }
                    let label = match sol {
                        Some(v) => format!("{}  {pn}{:.1} {sn}{:.1}", s.name, v.primary, v.secondary),
                        None => format!("{}  UNREACHABLE", s.name),
                    };
                    let txt = if sol.is_none() { RichText::new(label).color(Color32::from_rgb(240, 90, 90)) } else { RichText::new(label) };
                    if ui.selectable_label(self.sel_setup == Some(i), txt).clicked() {
                        self.sel_setup = Some(i);
                        self.sel_op = None;
                        self.dirty_lines = true;
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("x").on_hover_text("Delete").clicked() {
                            action = Some((i, 0));
                        }
                        if ui.small_button("dup").on_hover_text("Duplicate").clicked() {
                            action = Some((i, 2));
                        }
                        if ui.small_button("v").clicked() {
                            action = Some((i, 1));
                        }
                        if ui.small_button("^").clicked() {
                            action = Some((i, -1));
                        }
                    });
                });
            }
            if let Some((i, a)) = action {
                let n = self.project.setups.len();
                match a {
                    0 => {
                        self.project.setups.remove(i);
                        self.sel_setup = if self.project.setups.is_empty() { None } else { Some(i.min(self.project.setups.len() - 1)) };
                        self.sel_op = None;
                    }
                    2 => {
                        let mut s = self.project.setups[i].clone();
                        s.name.push_str(" COPY");
                        self.project.setups.insert(i + 1, s);
                        self.sel_setup = Some(i + 1);
                    }
                    -1 if i > 0 => {
                        self.project.setups.swap(i, i - 1);
                        self.sel_setup = Some(i - 1);
                    }
                    1 if i + 1 < n => {
                        self.project.setups.swap(i, i + 1);
                        self.sel_setup = Some(i + 1);
                    }
                    _ => {}
                }
                self.invalidate();
            }
            if let Some(i) = self.sel_setup.filter(|i| *i < self.project.setups.len()) {
                ui.separator();
                self.setup_editor(ui, i);
            }
        });
    }

    fn setup_editor(&mut self, ui: &mut egui::Ui, i: usize) {
        let mut changed = false;
        let picked = self.picked;
        let mut look = None;
        {
            let s = &mut self.project.setups[i];
            egui::Grid::new("setup_grid").num_columns(2).show(ui, |ui| {
                ui.label("Name");
                changed |= ui.text_edit_singleline(&mut s.name).changed();
                ui.end_row();
                ui.label("G68.2 origin X Y Z").on_hover_text("Feature-plane origin in WCS (G54) coordinates");
                ui.horizontal(|ui| {
                    for v in &mut s.origin {
                        changed |= ui.add(egui::DragValue::new(v).speed(0.1).max_decimals(3)).changed();
                    }
                });
                ui.end_row();
                ui.label("G68.2 I J K").on_hover_text("Euler angles Z-X-Z (Fanuc P0): I about Z, J about new X, K about new Z");
                ui.horizontal(|ui| {
                    changed |= ui.add(egui::DragValue::new(&mut s.euler.i).speed(0.5).range(-360.0..=360.0).max_decimals(3).suffix("°")).changed();
                    changed |= ui.add(egui::DragValue::new(&mut s.euler.j).speed(0.5).range(-180.0..=180.0).max_decimals(3).suffix("°")).changed();
                    changed |= ui.add(egui::DragValue::new(&mut s.euler.k).speed(0.5).range(-360.0..=360.0).max_decimals(3).suffix("°")).changed();
                });
                ui.end_row();
                let z = s.frame().tool_axis();
                ui.label("Tool axis");
                ui.label(format!("({:.4}, {:.4}, {:.4})", z.x, z.y, z.z));
                ui.end_row();
            });
            ui.horizontal_wrapped(|ui| {
                ui.label("Preset:");
                for (lbl, d) in [("Top", DVec3::Z), ("+X", DVec3::X), ("−X", -DVec3::X), ("+Y", DVec3::Y), ("−Y", -DVec3::Y)] {
                    if ui.small_button(lbl).clicked() {
                        s.euler = EulerZXZ::from_tool_axis(d);
                        if s.name.starts_with("PLANE") || ["TOP", "RIGHT +X", "LEFT -X", "BACK +Y", "FRONT -Y"].contains(&s.name.as_str()) {
                            s.name = setup_name(d, i);
                        }
                        changed = true;
                    }
                }
            });
            ui.horizontal_wrapped(|ui| {
                if let Some((p, n)) = picked {
                    if ui.small_button("Axis normal to picked face").clicked() {
                        s.euler = EulerZXZ::from_tool_axis(n);
                        changed = true;
                    }
                    if ui.small_button("Origin = picked point").clicked() {
                        s.origin = [p.x, p.y, p.z].map(|v| (v * 1000.0).round() / 1000.0);
                        changed = true;
                    }
                }
                if ui.small_button("View along axis").clicked() {
                    look = Some(s.frame().tool_axis());
                }
            });
        }
        let s = &self.project.setups[i];
        let z = s.frame().tool_axis();
        let k = &self.machine.kinematics;
        let all = k.solve_all(z);
        match k.solve(z) {
            Some(v) => {
                ui.label(RichText::new(format!("G53.1 -> {}{:.3}  {}{:.3}", k.primary.name, v.primary, k.secondary.name, v.secondary)).color(Color32::from_rgb(120, 210, 140)));
                if all.len() > 1 {
                    let others: Vec<String> = all.iter().filter(|a| **a != v).map(|a| format!("{}{:.1} {}{:.1}", k.primary.name, a.primary, k.secondary.name, a.secondary)).collect();
                    ui.label(RichText::new(format!("other solutions: {}", others.join(", "))).weak().small());
                }
            }
            None => {
                ui.label(RichText::new("Out of reach for this machine - G53.1 would alarm.").color(Color32::from_rgb(240, 90, 90)));
            }
        }
        if let Some(d) = look {
            self.camera.look_along(d.as_vec3());
        }
        if changed {
            self.invalidate();
        }
    }

    fn ops_section(&mut self, ui: &mut egui::Ui) {
        let Some(si) = self.sel_setup.filter(|i| *i < self.project.setups.len()) else { return };
        let title = format!("Operations · {}", self.project.setups[si].name);
        egui::CollapsingHeader::new(RichText::new(title).strong()).id_salt("ops").default_open(true).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.menu_button("+ Add operation", |ui| {
                    for k in OpKind::ALL {
                        if ui.button(k.label()).clicked() {
                            let want = match k {
                                OpKind::Face | OpKind::Rough => ToolKind::FlatEndMill,
                                OpKind::RasterFinish | OpKind::WaterlineFinish => ToolKind::BallEndMill,
                                OpKind::Drill => ToolKind::Drill,
                            };
                            let tool = self.project.tools.iter().find(|t| t.kind == want).or(self.project.tools.first()).cloned();
                            if let Some(t) = tool {
                                self.project.setups[si].operations.push(Operation::new(k, &t));
                                self.sel_op = Some(self.project.setups[si].operations.len() - 1);
                                self.invalidate();
                            }
                            ui.close();
                        }
                    }
                });
            });
            let mut action: Option<(usize, i32)> = None;
            let stats: Vec<Option<String>> = (0..self.project.setups[si].operations.len())
                .map(|oi| {
                    let r = self.result.as_ref()?.ops.iter().find(|r| r.setup == si && r.op == oi)?;
                    let (cut, _) = r.toolpath.lengths();
                    let t = r.toolpath.time_min(r.tool.feed, r.tool.plunge_feed, 15000.0);
                    Some(if r.toolpath.holes.is_empty() { format!("{:.0} mm · {:.1} min", cut, t) } else { format!("{} holes", r.toolpath.holes.len()) })
                })
                .collect();
            for (oi, op) in self.project.setups[si].operations.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    let c = op_color(op.kind);
                    let (r, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
                    ui.painter().rect_filled(r, 2.0, Color32::from_rgb((c[0] * 255.0) as u8, (c[1] * 255.0) as u8, (c[2] * 255.0) as u8));
                    if ui.checkbox(&mut op.enabled, "").changed() {
                        self.stale |= self.result.is_some();
                    }
                    let mut label = format!("{} · T{}", op.name, op.tool);
                    if let Some(s) = &stats[oi] {
                        label.push_str(&format!("  ({s})"));
                    }
                    if ui.selectable_label(self.sel_op == Some(oi), label).clicked() {
                        self.sel_op = Some(oi);
                        self.dirty_lines = true;
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("x").clicked() {
                            action = Some((oi, 0));
                        }
                        if ui.small_button("v").clicked() {
                            action = Some((oi, 1));
                        }
                        if ui.small_button("^").clicked() {
                            action = Some((oi, -1));
                        }
                    });
                });
            }
            if let Some((oi, a)) = action {
                let ops = &mut self.project.setups[si].operations;
                match a {
                    0 => {
                        ops.remove(oi);
                        self.sel_op = None;
                    }
                    -1 if oi > 0 => {
                        ops.swap(oi, oi - 1);
                        self.sel_op = Some(oi - 1);
                    }
                    1 if oi + 1 < ops.len() => {
                        ops.swap(oi, oi + 1);
                        self.sel_op = Some(oi + 1);
                    }
                    _ => {}
                }
                self.invalidate();
            }
            if let Some(oi) = self.sel_op.filter(|o| *o < self.project.setups[si].operations.len()) {
                ui.separator();
                let tools = self.project.tools.clone();
                if op_editor(ui, &mut self.project.setups[si].operations[oi], &tools) {
                    self.invalidate();
                }
            }
        });
    }

    fn right_panel(&mut self, ui: &mut egui::Ui) {
        ui.add_space(4.0);
        let can = self.part.is_some() && !self.project.setups.is_empty();
        if let Some(job) = &self.job {
            ui.add(egui::ProgressBar::new(job.progress).text(job.status.clone()).animate(true));
            if ui.button("Cancel").clicked() {
                job.cancel.store(true, Ordering::Relaxed);
            }
        } else {
            let label = if self.stale { "Regenerate toolpaths" } else { "Generate toolpaths" };
            let btn = egui::Button::new(RichText::new(label).strong().size(15.0)).min_size(egui::vec2(ui.available_width(), 30.0));
            if ui.add_enabled(can, btn).clicked() {
                self.start_generate();
            }
            if self.stale {
                ui.label(RichText::new("Settings changed since the last generation.").color(Color32::from_rgb(230, 180, 80)).small());
            }
        }
        if ui.add_enabled(self.result.is_some() && self.job.is_none(), egui::Button::new("Export G-code…").min_size(egui::vec2(ui.available_width(), 24.0))).clicked() {
            self.export_gcode();
        }
        if self.simstate.is_some() {
            if ui.add(egui::Button::new("Exit simulation").min_size(egui::vec2(ui.available_width(), 24.0))).clicked() {
                self.stop_simulation();
            }
        } else if ui
            .add_enabled(self.result.is_some() && self.job.is_none(), egui::Button::new(RichText::new("Simulate").strong()).min_size(egui::vec2(ui.available_width(), 24.0)))
            .on_hover_text("Play the generated G-code on the machine: material removal, gouges, collisions, rapids into stock, fixture hits.")
            .clicked()
            && let Some(r) = &self.result
        {
            let g = r.gcode.clone();
            self.start_simulation(&g, "generated program".into());
        }
        if self.simstate.is_some() {
            ui.separator();
            self.sim_report(ui);
        }
        if let Some(r) = &self.result {
            let mut t = 0.0;
            let mut cut = 0.0;
            for o in &r.ops {
                t += o.toolpath.time_min(o.tool.feed, o.tool.plunge_feed, 15000.0);
                cut += o.toolpath.lengths().0;
            }
            ui.label(RichText::new(format!("{} ops · {:.1} m cutting · ≈{:.0} min · {} lines", r.ops.len(), cut / 1000.0, t, self.gcode_lines.len())).weak());
        }
        ui.separator();
        ui.label(RichText::new("View").strong());
        let v = &mut self.view;
        let mut d_mesh = false;
        let mut d_lines = false;
        ui.horizontal_wrapped(|ui| {
            d_mesh |= ui.checkbox(&mut v.part, "Part").changed();
            d_mesh |= ui.checkbox(&mut v.color_by_setup, "Colour by setup").changed();
            d_lines |= ui.checkbox(&mut v.stock, "Stock").changed();
            d_lines |= ui.checkbox(&mut v.fixture, "Fixture").changed();
            d_lines |= ui.checkbox(&mut v.frames, "Frames").changed();
            d_lines |= ui.checkbox(&mut v.toolpaths, "Toolpaths").changed();
            d_lines |= ui.checkbox(&mut v.rapids, "Rapids").changed();
            ui.checkbox(&mut v.lines_on_top, "Paths on top");
        });
        ui.horizontal(|ui| {
            ui.label("Show");
            d_lines |= ui.selectable_value(&mut v.scope, Scope::All, "all").changed();
            d_lines |= ui.selectable_value(&mut v.scope, Scope::Setup, "setup").changed();
            d_lines |= ui.selectable_value(&mut v.scope, Scope::Op, "operation").changed();
        });
        ui.checkbox(&mut v.machine_view, "Machine view (pose at selected setup)").on_hover_text("Shows the part as the rotaries will hold it for the selected setup; the white line is the spindle. Compare with the real machine to verify rotary directions.");
        ui.horizontal(|ui| {
            for (l, d) in [("Iso", Vec3::new(1.0, -1.2, 0.9)), ("Top", Vec3::Z), ("Front", -Vec3::Y), ("Right", Vec3::X), ("Back", Vec3::Y), ("Left", -Vec3::X)] {
                if ui.small_button(l).clicked() {
                    self.camera.look_along(d);
                }
            }
            if ui.small_button("Fit").clicked()
                && let Some(p) = &self.part {
                    self.camera.fit(p.stock_lo.as_vec3(), p.stock_hi.as_vec3());
                }
        });
        if d_mesh {
            self.dirty_mesh = true;
        }
        if d_lines {
            self.dirty_lines = true;
        }
        if let Some((p, n)) = self.picked {
            ui.label(RichText::new(format!("Picked ({:.3}, {:.3}, {:.3})  n=({:.3}, {:.3}, {:.3})", p.x, p.y, p.z, n.x, n.y, n.z)).small());
        } else {
            ui.label(RichText::new("Double-click the part to pick a face.").weak().small());
        }
        ui.separator();
        ui.horizontal(|ui| {
            ui.label(RichText::new("Messages").strong());
            if ui.small_button("Clear").clicked() {
                self.log.clear();
            }
        });
        egui::ScrollArea::vertical().stick_to_bottom(true).auto_shrink([false, false]).show(ui, |ui| {
            for (warn, m) in &self.log {
                let t = if *warn { RichText::new(m).color(Color32::from_rgb(240, 170, 80)) } else { RichText::new(m).weak() };
                ui.label(t.small());
            }
        });
    }

    fn view3d(&mut self, ui: &mut egui::Ui) {
        if self.dirty_mesh {
            let m = self.build_mesh();
            self.renderer.lock().unwrap().set_mesh(m);
            self.dirty_mesh = false;
        }
        if self.dirty_lines {
            let (l, o) = if self.simstate.is_some() { self.sim_lines() } else { self.build_lines() };
            let mut r = self.renderer.lock().unwrap();
            r.set_lines(l);
            r.set_overlay(o);
            self.dirty_lines = false;
        }
        let (rect, resp) = ui.allocate_exact_size(ui.available_size(), egui::Sense::click_and_drag());
        // camera interaction
        if resp.dragged_by(egui::PointerButton::Primary) && !ui.input(|i| i.modifiers.shift) {
            let d = resp.drag_delta();
            self.camera.yaw -= d.x * 0.008;
            self.camera.pitch = (self.camera.pitch + d.y * 0.008).clamp(-1.5705, 1.5705);
        }
        if resp.dragged_by(egui::PointerButton::Secondary) || resp.dragged_by(egui::PointerButton::Middle) || (resp.dragged_by(egui::PointerButton::Primary) && ui.input(|i| i.modifiers.shift)) {
            let d = resp.drag_delta();
            let v = self.camera.view();
            let right = Vec3::new(v.x_axis.x, v.y_axis.x, v.z_axis.x);
            let up = Vec3::new(v.x_axis.y, v.y_axis.y, v.z_axis.y);
            let s = self.camera.dist * 0.0018;
            self.camera.target += (-right * d.x + up * d.y) * s;
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                self.camera.dist = (self.camera.dist * (1.0 - scroll * 0.0015)).clamp(1.0, 1e5);
            }
        }
        let aspect = rect.width() / rect.height().max(1.0);
        let (model, tool) = self.model_and_tool();
        if resp.double_clicked()
            && let (Some(pos), Some(part)) = (resp.interact_pointer_pos(), &self.part) {
                let ndc_x = (pos.x - rect.left()) / rect.width() * 2.0 - 1.0;
                let ndc_y = 1.0 - (pos.y - rect.top()) / rect.height() * 2.0;
                let (o, d) = self.camera.ray(ndc_x, ndc_y, aspect);
                let inv = model.inverse();
                let o = inv.transform_point3(o).as_dvec3();
                let d = inv.transform_vector3(d).as_dvec3().normalize();
                self.picked = part.bvh.closest(o, d).map(|(t, ti)| (o + d * t, part.mesh.normals[ti]));
                self.dirty_lines = true;
            }
        let view = self.camera.view();
        let proj = self.camera.proj(aspect);
        let mvp = proj * view * model;
        let fwd = (self.camera.target - self.camera.eye()).normalize();
        let params = PaintParams { mvp, model, light: -fwd, lines_on_top: self.view.lines_on_top, background: [0.11, 0.12, 0.14], show_mesh: self.simstate.is_none() };
        let renderer = self.renderer.clone();
        let cb = egui::PaintCallback {
            rect,
            callback: Arc::new(eframe::egui_glow::CallbackFn::new(move |_info, painter| {
                renderer.lock().unwrap().paint(painter.gl(), params);
            })),
        };
        ui.painter().add(cb);
        // spindle line in machine view, axis gizmo
        let painter = ui.painter_at(rect);
        let to_screen = |p: Vec3| -> Option<egui::Pos2> {
            let c = proj * view * p.extend(1.0);
            if c.w <= 0.0 {
                return None;
            }
            let n = c.truncate() / c.w;
            Some(egui::pos2(rect.left() + (n.x + 1.0) * 0.5 * rect.width(), rect.top() + (1.0 - n.y) * 0.5 * rect.height()))
        };
        if let (Some(t), Some(part), None) = (tool, &self.part, &self.simstate) {
            let len = (part.stock_hi - part.stock_lo).length() as f32;
            if let (Some(a), Some(b)) = (to_screen(t * len * 0.05), to_screen(t * len * 0.9)) {
                painter.line_segment([a, b], egui::Stroke::new(3.0, Color32::WHITE));
                painter.text(b, egui::Align2::LEFT_BOTTOM, "spindle", egui::FontId::proportional(12.0), Color32::WHITE);
            }
        }
        // orientation gizmo (bottom-left)
        let c0 = egui::pos2(rect.left() + 45.0, rect.bottom() - 45.0);
        let rot = view * model;
        for (axis, col, name) in [(Vec3::X, Color32::from_rgb(230, 80, 80), "X"), (Vec3::Y, Color32::from_rgb(80, 210, 80), "Y"), (Vec3::Z, Color32::from_rgb(90, 140, 255), "Z")] {
            let d = rot.transform_vector3(axis);
            let e = c0 + egui::vec2(d.x, -d.y) * 30.0;
            painter.line_segment([c0, e], egui::Stroke::new(2.0, col));
            painter.text(e, egui::Align2::CENTER_CENTER, name, egui::FontId::proportional(12.0), col);
        }
        if self.part.is_none() {
            painter.text(rect.center(), egui::Align2::CENTER_CENTER, "File > Open STL…   or   File > Load demo part", egui::FontId::proportional(18.0), Color32::from_gray(150));
        }
        painter.text(
            rect.right_bottom() + egui::vec2(-8.0, -6.0),
            egui::Align2::RIGHT_BOTTOM,
            "drag: orbit · right/shift-drag: pan · wheel: zoom · double-click: pick face",
            egui::FontId::proportional(11.0),
            Color32::from_gray(120),
        );
    }

    fn gcode_view(&mut self, ui: &mut egui::Ui) {
        // While simulating, show the simulated program with the running line.
        let sim_line = self.sim_gcode_line();
        if let (Some(st), Some((line, scroll))) = (&self.simstate, sim_line) {
            let lines = &st.sim.program.lines;
            let font = egui::TextStyle::Monospace.resolve(ui.style());
            let row_h = ui.fonts_mut(|f| f.row_height(&font)) + ui.spacing().item_spacing.y;
            let mut area = egui::ScrollArea::both().auto_shrink([false, false]);
            if scroll {
                area = area.vertical_scroll_offset((line as f32 * row_h - ui.available_height() * 0.4).max(0.0));
            }
            area.show_rows(ui, row_h - ui.spacing().item_spacing.y, lines.len(), |ui, range| {
                for i in range {
                    let text = RichText::new(format!("{:>6}  {}", i + 1, lines[i])).monospace();
                    if i == line {
                        ui.label(text.background_color(Color32::from_rgb(40, 70, 110)).color(Color32::WHITE));
                    } else {
                        ui.label(text);
                    }
                }
            });
            return;
        }
        if self.gcode_lines.is_empty() {
            ui.centered_and_justified(|ui| ui.label("Generate toolpaths to see the program."));
            return;
        }
        let font = egui::TextStyle::Monospace.resolve(ui.style());
        let row_h = ui.fonts_mut(|f| f.row_height(&font));
        egui::ScrollArea::both().auto_shrink([false, false]).show_rows(ui, row_h, self.gcode_lines.len(), |ui, range| {
            for i in range {
                let line = &self.gcode_lines[i];
                let col = if line.starts_with('(') {
                    Color32::from_rgb(120, 170, 120)
                } else if line.starts_with("G68.2") || line.starts_with("G53.1") || line.starts_with("G69") {
                    Color32::from_rgb(240, 190, 90)
                } else if line.starts_with('T') || line.contains("M06") {
                    Color32::from_rgb(120, 180, 250)
                } else {
                    ui.visuals().text_color()
                };
                ui.label(RichText::new(format!("{:>6}  {line}", i + 1)).monospace().color(col));
            }
        });
    }

    fn windows(&mut self, ctx: &egui::Context) {
        if self.show_machine {
            let mut open = true;
            let mut apply = false;
            let mut revert = false;
            egui::Window::new("Machine definition (TOML)").open(&mut open).default_size([640.0, 640.0]).show(ctx, |ui| {
                ui.label(RichText::new("Kinematics, rotary directions/limits, solution preference and post settings. Apply to validate and use.").weak());
                ui.horizontal(|ui| {
                    apply = ui.button("Apply").clicked();
                    revert = ui.button("Revert").clicked();
                });
                if let Some(e) = &self.machine_err {
                    ui.label(RichText::new(e).color(Color32::from_rgb(240, 90, 90)));
                }
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.add(egui::TextEdit::multiline(&mut self.machine_text).code_editor().desired_width(f32::INFINITY).desired_rows(36));
                });
            });
            if apply {
                self.apply_machine_text();
            }
            if revert {
                self.machine_text = self.machine.to_toml();
                self.machine_err = None;
            }
            self.show_machine = open;
        }
        if self.show_tools {
            let mut open = true;
            let mut changed = false;
            egui::Window::new("Tool library").open(&mut open).default_size([900.0, 300.0]).show(ctx, |ui| {
                changed = tool_table(ui, &mut self.project.tools);
            });
            if changed {
                self.invalidate();
            }
            self.show_tools = open;
        }
        if self.show_help {
            let mut open = true;
            egui::Window::new("Quick guide").open(&mut open).default_size([560.0, 480.0]).show(ctx, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.label(HELP);
                });
            });
            self.show_help = open;
        }
    }
}

impl App {
    /// One-shot actions from the command line (also used for automated screenshots).
    fn startup_actions(&mut self, ctx: &egui::Context) {
        if self.frames == 1 {
            let automated = self.start.screenshot.is_some() || std::env::var_os("TILTCAM_NO_UPDATE_CHECK").is_some();
            if self.auto_update_check && !automated {
                self.start_update_check(ctx, false);
            }
            if let Some(m) = self.start.machine.take()
                && let Ok(t) = std::fs::read_to_string(&m) {
                    self.machine_text = t;
                    self.machine_path = Some(m);
                    self.apply_machine_text();
                }
            if let Some(p) = self.start.open.take() {
                if p.extension().is_some_and(|e| e.eq_ignore_ascii_case("toml")) {
                    self.load_project(&p);
                } else {
                    self.load_stl(&p);
                }
            } else if self.start.demo {
                self.project = Project { name: "DEMO".into(), ..Default::default() };
                self.set_mesh(primitives::demo_part(), "demo part");
            }
            if self.start.auto && self.part.is_some() {
                self.auto_setups();
            }
            if self.start.generate {
                self.start_generate();
            }
            if self.start.tab_gcode {
                self.tab = Tab::GCode;
            }
            if self.start.machine_view && !self.project.setups.is_empty() {
                self.view.machine_view = true;
                self.sel_setup = Some(self.project.setups.len().min(2) - 1);
                self.dirty_lines = true;
            }
        }
        if let Some(t) = self.start.simulate
            && self.job.is_none()
            && self.simstate.is_none()
            && let Some(r) = &self.result
        {
            self.start.simulate = None;
            let g = r.gcode.clone();
            self.start_simulation(&g, "generated program".into());
            if let Some(st) = &mut self.simstate {
                st.playing = false;
                st.target = t.min(st.sim.program.total_time);
                st.follow_pose = self.start.machine_view;
            }
        }
        // Screenshot once idle (generation and simulation finished), then quit.
        if let Some(path) = self.start.screenshot.clone() {
            if !self.start.done && self.job.is_none() && self.frames > 5 && self.start.simulate.is_none() && self.sim_settled() {
                self.start.done = true;
                let c2 = ctx.clone();
                ctx.request_screenshot(move |img| {
                    if let Err(e) = write_png(&path, &img) {
                        eprintln!("screenshot: {e}");
                    }
                    c2.send_viewport_cmd(egui::ViewportCommand::Close);
                    c2.request_repaint();
                });
            }
            ctx.request_repaint();
        }
    }
}

fn write_png(path: &Path, img: &egui::ColorImage) -> anyhow::Result<()> {
    let f = std::fs::File::create(path)?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(f), img.resolution()[0] as u32, img.resolution()[1] as u32);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    let mut w = enc.write_header()?;
    let bytes: Vec<u8> = img.pixels().iter().flat_map(|p| p.to_array()).collect();
    w.write_image_data(&bytes)?;
    Ok(())
}

const HELP: &str = "\
1. Machine > Edit machine… - set the kinematics (table/table, head/head, head/table), rotary axis letters, directions, limits, the 6th (linear) axis, and post options. VERIFY the rotary directions: select a tilted setup, tick 'Machine view' and compare the pose with the real machine after G68.2/G53.1 in single-block.

2. File > Open STL… - the part is placed so the chosen WCS origin (default: stock top centre) is G54 X0 Y0 Z0. Set stock margins and the fixture block (keeps the cutter out of the vise).

3. Setups - 'Auto-pick' chooses tilted workplanes from the geometry (largest accessible area first, TOP preferred) that the machine can reach, and adds default operations. Add or edit setups by hand: presets, Euler I/J/K (the G68.2 words), or double-click a face and use 'Axis normal to picked face'.

4. Operations per setup - Face, Rough (Z-level), Raster finish, Waterline finish, Drill (detects holes aligned with the tool axis). 'Only this setup's surfaces' keeps each surface finished from its most face-on setup.

5. Generate, inspect (colour by setup, toolpaths, G-code tab), then Export G-code.

Output per operation: G68.2 X Y Z I J K, G53.1, G43 H, 3-axis moves in the tilted plane, G69. Rapids in G68.2 must be linear on the control. Always dry-run / simulate before cutting.";

fn opt_f64(ui: &mut egui::Ui, label: &str, v: &mut Option<f64>, default: f64, hint: &str) -> bool {
    let mut changed = false;
    ui.label(label).on_hover_text(hint);
    ui.horizontal(|ui| {
        let mut auto = v.is_none();
        if ui.checkbox(&mut auto, "auto").changed() {
            *v = if auto { None } else { Some(default) };
            changed = true;
        }
        if let Some(x) = v {
            changed |= ui.add(egui::DragValue::new(x).speed(0.1).max_decimals(3).suffix(" mm")).changed();
        }
    });
    ui.end_row();
    changed
}

fn op_editor(ui: &mut egui::Ui, op: &mut Operation, tools: &[Tool]) -> bool {
    let mut c = false;
    fn mm(v: &mut f64, lo: f64, hi: f64) -> egui::DragValue<'_> {
        egui::DragValue::new(v).speed(0.01).range(lo..=hi).max_decimals(3).suffix(" mm")
    }
    egui::Grid::new("op_grid").num_columns(2).show(ui, |ui| {
        ui.label("Name");
        c |= ui.text_edit_singleline(&mut op.name).changed();
        ui.end_row();
        ui.label("Type");
        egui::ComboBox::from_id_salt("opkind").selected_text(op.kind.label()).show_ui(ui, |ui| {
            for k in OpKind::ALL {
                c |= ui.selectable_value(&mut op.kind, k, k.label()).changed();
            }
        });
        ui.end_row();
        ui.label("Tool");
        let cur = tools.iter().find(|t| t.number == op.tool).map(|t| format!("T{} D{} {}", t.number, t.diameter, t.name)).unwrap_or(format!("T{} (missing!)", op.tool));
        egui::ComboBox::from_id_salt("optool").selected_text(cur).width(220.0).show_ui(ui, |ui| {
            for t in tools {
                c |= ui.selectable_value(&mut op.tool, t.number, format!("T{} D{} {}", t.number, t.diameter, t.name)).changed();
            }
        });
        ui.end_row();
        match op.kind {
            OpKind::Face | OpKind::Rough => {
                ui.label("Stepdown");
                c |= ui.add(mm(&mut op.stepdown, 0.05, 50.0)).changed();
                ui.end_row();
                ui.label("Stepover");
                c |= ui.add(mm(&mut op.stepover, 0.05, 100.0)).changed();
                ui.end_row();
                if op.kind == OpKind::Rough {
                    ui.label("Stock to leave");
                    c |= ui.add(mm(&mut op.allowance, -1.0, 10.0)).changed();
                    ui.end_row();
                }
                ui.label("Direction");
                ui.horizontal(|ui| {
                    c |= ui.selectable_value(&mut op.direction, RasterDir::X, "along X").changed();
                    c |= ui.selectable_value(&mut op.direction, RasterDir::Y, "along Y").changed();
                });
                ui.end_row();
                c |= opt_f64(ui, "Floor Z", &mut op.floor, 0.0, "Lowest Z in the tilted plane. Auto: Face = part top, Rough = lowest surface of this setup");
                c |= opt_f64(ui, "Top Z", &mut op.top, 0.0, "Start height. Auto: top of remaining stock");
            }
            OpKind::RasterFinish | OpKind::WaterlineFinish => {
                if op.kind == OpKind::RasterFinish {
                    ui.label("Stepover");
                    c |= ui.add(mm(&mut op.stepover, 0.01, 50.0)).changed();
                    ui.end_row();
                    ui.label("Direction");
                    ui.horizontal(|ui| {
                        c |= ui.selectable_value(&mut op.direction, RasterDir::X, "along X").changed();
                        c |= ui.selectable_value(&mut op.direction, RasterDir::Y, "along Y").changed();
                    });
                    ui.end_row();
                } else {
                    ui.label("Stepdown");
                    c |= ui.add(mm(&mut op.stepdown, 0.01, 20.0)).changed();
                    ui.end_row();
                }
                ui.label("Stock to leave");
                c |= ui.add(mm(&mut op.allowance, -1.0, 5.0)).changed();
                ui.end_row();
                ui.label("Slope window").on_hover_text("Machine only surfaces whose slope (from the tilted plane) is in this range");
                ui.horizontal(|ui| {
                    c |= ui.add(egui::DragValue::new(&mut op.min_slope).speed(0.5).range(0.0..=90.0).suffix("°")).changed();
                    ui.label("to");
                    c |= ui.add(egui::DragValue::new(&mut op.max_slope).speed(0.5).range(0.0..=90.0).suffix("°")).changed();
                });
                ui.end_row();
                c |= opt_f64(ui, "Floor Z", &mut op.floor, 0.0, "Lowest Z in the tilted plane. Auto: lowest surface of this setup");
                ui.label("Surfaces");
                c |= ui.checkbox(&mut op.restrict_to_setup, "only this setup's").on_hover_text("Finish only surfaces assigned to this setup (most face-on reachable setup)").changed();
                ui.end_row();
            }
            OpKind::Drill => {
                ui.label("Peck (Q)").on_hover_text("0 = G81 straight drill, otherwise G83 peck");
                c |= ui.add(mm(&mut op.peck, 0.0, 100.0)).changed();
                ui.end_row();
                ui.label("Hole dia tolerance");
                c |= ui.add(mm(&mut op.hole_tolerance, 0.0, 10.0)).changed();
                ui.end_row();
                c |= opt_f64(ui, "Max depth Z", &mut op.floor, 0.0, "Don't drill below this Z (tilted plane)");
            }
        }
        ui.label("Clearance");
        c |= ui.add(mm(&mut op.clearance, 0.5, 100.0)).changed();
        ui.end_row();
        ui.label("Coolant");
        c |= ui.checkbox(&mut op.coolant, "").changed();
        ui.end_row();
    });
    c
}

fn tool_table(ui: &mut egui::Ui, tools: &mut Vec<Tool>) -> bool {
    let mut c = false;
    let mut remove = None;
    egui::ScrollArea::both().show(ui, |ui| {
        egui::Grid::new("tools").striped(true).num_columns(12).show(ui, |ui| {
            for h in ["T", "Name", "Type", "Dia", "Flute", "Stickout", "Holder D", "Gauge L", "RPM", "Feed", "Plunge", ""] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for (i, t) in tools.iter_mut().enumerate() {
                c |= ui.add(egui::DragValue::new(&mut t.number).range(1..=999)).changed();
                c |= ui.add(egui::TextEdit::singleline(&mut t.name).desired_width(150.0)).changed();
                egui::ComboBox::from_id_salt(("tk", i)).selected_text(t.kind_label()).show_ui(ui, |ui| {
                    c |= ui.selectable_value(&mut t.kind, ToolKind::FlatEndMill, "FLAT ENDMILL").changed();
                    c |= ui.selectable_value(&mut t.kind, ToolKind::BallEndMill, "BALL ENDMILL").changed();
                    c |= ui.selectable_value(&mut t.kind, ToolKind::Drill, "DRILL").changed();
                });
                for v in [&mut t.diameter, &mut t.flute_length, &mut t.stickout, &mut t.holder_diameter, &mut t.length] {
                    c |= ui.add(egui::DragValue::new(v).speed(0.1).range(0.0..=1000.0).max_decimals(3)).changed();
                }
                c |= ui.add(egui::DragValue::new(&mut t.rpm).speed(10.0).range(0.0..=60000.0)).changed();
                c |= ui.add(egui::DragValue::new(&mut t.feed).speed(5.0).range(1.0..=50000.0)).changed();
                c |= ui.add(egui::DragValue::new(&mut t.plunge_feed).speed(5.0).range(1.0..=50000.0)).changed();
                if ui.small_button("x").clicked() {
                    remove = Some(i);
                }
                ui.end_row();
            }
        });
    });
    if let Some(i) = remove {
        tools.remove(i);
        c = true;
    }
    if ui.button("+ Add tool").clicked() {
        let n = tools.iter().map(|t| t.number).max().unwrap_or(0) + 1;
        tools.push(Tool {
            number: n,
            name: "NEW TOOL".into(),
            kind: ToolKind::FlatEndMill,
            diameter: 6.0,
            flute_length: 15.0,
            stickout: 30.0,
            holder_diameter: 25.0,
            length: 100.0,
            rpm: 10000.0,
            feed: 1200.0,
            plunge_feed: 300.0,
        });
        c = true;
    }
    ui.label(RichText::new("Holder D > 0 enables the holder collision model (cylinder above the stickout length).").weak().small());
    c
}

impl App {
    fn start_update_check(&mut self, ctx: &egui::Context, manual: bool) {
        if matches!(self.upd.state, UpdState::Checking { .. } | UpdState::Installing { .. }) {
            return;
        }
        let (tx, rx) = channel();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let result = update::check().map_err(|e| format!("{e:#}"));
            let _ = tx.send(UpdMsg::Checked { manual, result });
            ctx.request_repaint();
        });
        self.upd = UpdateUi { state: UpdState::Checking { manual }, rx: Some(rx) };
    }

    fn start_update_install(&mut self, ctx: &egui::Context, m: update::Manifest) {
        let progress = Arc::new(update::Progress::default());
        let (tx, rx) = channel();
        let (ctx2, p2, version) = (ctx.clone(), progress.clone(), m.version.clone());
        std::thread::spawn(move || {
            let result = update::install(&m, &p2).map_err(|e| format!("{e:#}"));
            let _ = tx.send(UpdMsg::Installed { result, url: m.url.clone() });
            ctx2.request_repaint();
        });
        self.upd = UpdateUi { state: UpdState::Installing { version, progress }, rx: Some(rx) };
    }

    fn poll_update(&mut self, ctx: &egui::Context) {
        let Some(rx) = &self.upd.rx else { return };
        let msg = match rx.try_recv() {
            Ok(m) => m,
            Err(std::sync::mpsc::TryRecvError::Empty) => {
                if matches!(self.upd.state, UpdState::Installing { .. }) {
                    ctx.request_repaint_after(std::time::Duration::from_millis(100));
                }
                return;
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.upd = UpdateUi::default();
                return;
            }
        };
        self.upd.rx = None;
        self.upd.state = match msg {
            UpdMsg::Checked { manual, result: Ok(Some(m)) } => {
                if !manual && self.skipped_version.as_deref() == Some(m.version.as_str()) {
                    UpdState::Idle
                } else {
                    UpdState::Available(m)
                }
            }
            UpdMsg::Checked { manual: true, result: Ok(None) } => UpdState::Message {
                title: "No update".into(),
                text: format!("TiltCAM {} is the latest version.", update::CURRENT_VERSION),
                url: None,
            },
            UpdMsg::Checked { manual: true, result: Err(e) } => {
                UpdState::Message { title: "Update check failed".into(), text: e, url: None }
            }
            UpdMsg::Checked { manual: false, result } => {
                // Quiet at startup: offline or no release is not worth a dialog.
                if let Err(e) = result {
                    self.log.push((false, format!("Update check failed: {e}")));
                }
                UpdState::Idle
            }
            UpdMsg::Installed { result: Ok(done), .. } => {
                if let update::Installed::Relaunch(mut cmd) = done
                    && let Err(e) = cmd.spawn()
                {
                    self.warn(format!("Updated, but could not restart TiltCAM ({e}); start it again yourself."));
                }
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                UpdState::Idle
            }
            UpdMsg::Installed { result: Err(e), url } => UpdState::Message {
                title: "Update failed".into(),
                text: format!("{e}\n\nNothing was changed. You can download the new version from the release page."),
                url: Some(url),
            },
        };
    }

    fn update_window(&mut self, ctx: &egui::Context) {
        let mut next = None;
        match &self.upd.state {
            UpdState::Idle | UpdState::Checking { manual: false } => {}
            UpdState::Checking { manual: true } => {
                egui::Window::new("Software update").collapsible(false).resizable(false).show(ctx, |ui| {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label("Checking for updates...");
                    });
                });
            }
            UpdState::Available(m) => {
                egui::Window::new("Software update")
                    .collapsible(false)
                    .default_width(460.0)
                    .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                    .show(ctx, |ui| {
                        ui.label(RichText::new(format!("TiltCAM {} is available", m.version)).strong().size(16.0));
                        ui.label(format!("You have {}.", update::CURRENT_VERSION));
                        if !m.notes.trim().is_empty() {
                            ui.add_space(4.0);
                            ui.label("What's new:");
                            egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                                ui.label(m.notes.trim());
                            });
                        }
                        ui.add_space(4.0);
                        ui.label(RichText::new("TiltCAM restarts after updating. Save your project first.").weak());
                        ui.add_space(6.0);
                        ui.horizontal(|ui| {
                            if ui.button(RichText::new("Update and restart").strong()).clicked() {
                                next = Some(1);
                            }
                            if ui.button("Later").clicked() {
                                next = Some(2);
                            }
                            if ui.button("Skip this version").clicked() {
                                next = Some(3);
                            }
                            if ui.link("Release page").clicked() {
                                update::open_url(&m.url);
                            }
                        });
                    });
            }
            UpdState::Installing { version, progress } => {
                egui::Window::new("Software update").collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0]).show(ctx, |ui| {
                    ui.label(format!("Downloading TiltCAM {version}..."));
                    let bar = match progress.fraction() {
                        Some(f) => egui::ProgressBar::new(f).show_percentage(),
                        None => egui::ProgressBar::new(0.0).animate(true),
                    };
                    ui.add(bar.desired_width(320.0));
                });
            }
            UpdState::Message { title, text, url } => {
                egui::Window::new(title.as_str()).collapsible(false).default_width(420.0).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0]).show(ctx, |ui| {
                    ui.label(text.as_str());
                    ui.add_space(6.0);
                    ui.horizontal(|ui| {
                        if let Some(u) = url
                            && ui.button("Open release page").clicked()
                        {
                            update::open_url(u);
                            next = Some(2);
                        }
                        if ui.button("OK").clicked() {
                            next = Some(2);
                        }
                    });
                });
            }
        }
        match next {
            Some(1) => {
                if let UpdState::Available(m) = std::mem::take(&mut self.upd.state) {
                    self.start_update_install(ctx, m);
                }
            }
            Some(2) => self.upd = UpdateUi::default(),
            Some(3) => {
                if let UpdState::Available(m) = &self.upd.state {
                    self.skipped_version = Some(m.version.clone());
                }
                self.upd = UpdateUi::default();
            }
            _ => {}
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.frames += 1;
        self.startup_actions(&ctx);
        self.poll_job(&ctx);
        self.poll_update(&ctx);
        self.sim_tick(&ctx);
        // drag & drop STL / project files
        let dropped: Vec<PathBuf> = ctx.input(|i| i.raw.dropped_files.iter().map(|f| f.path().to_path_buf()).collect());
        for p in dropped {
            match p.extension().and_then(|e| e.to_str()).map(|e| e.to_ascii_lowercase()) {
                Some(e) if e == "stl" => self.load_stl(&p),
                Some(e) if e == "toml" => self.load_project(&p),
                _ => self.warn(format!("Don't know how to open {}", p.display())),
            }
        }
        egui::Panel::top("menu").show(ui, |ui| self.menu_bar(ui));
        egui::Panel::left("left").resizable(true).default_size(390.0).min_size(320.0).show(ui, |ui| self.left_panel(ui));
        egui::Panel::right("right").resizable(true).default_size(300.0).min_size(240.0).show(ui, |ui| self.right_panel(ui));
        let fill = ui.visuals().panel_fill;
        egui::CentralPanel::no_frame().frame(egui::Frame::new().fill(fill)).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.add_space(6.0);
                ui.selectable_value(&mut self.tab, Tab::View, "3D view");
                ui.selectable_value(&mut self.tab, Tab::GCode, "G-code");
            });
            match self.tab {
                Tab::View => {
                    if self.simstate.is_some() {
                        let size = egui::vec2(ui.available_width(), (ui.available_height() - 86.0).max(100.0));
                        ui.allocate_ui(size, |ui| self.view3d(ui));
                        ui.add_space(4.0);
                        egui::Frame::new().inner_margin(egui::Margin::symmetric(8, 2)).show(ui, |ui| self.sim_controls(ui));
                    } else {
                        self.view3d(ui)
                    }
                }
                Tab::GCode => self.gcode_view(ui),
            }
        });
        self.windows(&ctx);
        self.update_window(&ctx);
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        eframe::set_value(storage, "machine_toml", &self.machine_text);
        if let Some(d) = &self.last_dir {
            eframe::set_value(storage, "last_dir", d);
        }
        if let Some(p) = &self.machine_path {
            eframe::set_value(storage, "machine_path", p);
        }
        eframe::set_value(storage, "auto_update_check", &self.auto_update_check);
        if let Some(v) = &self.skipped_version {
            eframe::set_value(storage, "skipped_version", v);
        }
    }

    fn on_exit(&mut self, gl: Option<&eframe::glow::Context>) {
        if let Some(gl) = gl {
            self.renderer.lock().unwrap().destroy(gl);
        }
    }
}
