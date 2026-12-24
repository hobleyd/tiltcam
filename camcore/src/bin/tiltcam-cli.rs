//! Headless front end: STL (+ machine/project files) → Fanuc G68.2 program.

use anyhow::{bail, Context, Result};
use camcore::machine::MachineConfig;
use camcore::mesh::{primitives, Mesh};
use camcore::project::{generate, Part, Project};
use std::path::PathBuf;
use std::sync::atomic::AtomicBool;

const USAGE: &str = "\
tiltcam-cli — STL to Fanuc G68.2 (3+2 tilted working plane) G-code

USAGE:
  tiltcam-cli <part.stl> [options]
  tiltcam-cli --demo <out.stl>          write the demo part

OPTIONS:
  -m, --machine <file.toml>   machine definition (default: built-in Fanuc A/C trunnion + W)
  -p, --project <file.toml>   project (tools, setups, operations); without one,
                              workplanes are chosen automatically with default ops
      --auto                  re-pick workplanes automatically even with --project
      --setups <file.toml>    use the setups (and their tools) from a file exported
                              by the app (File > Export setups) instead of picking them
  -o, --out <file.nc>         output program (default: <part>.nc)
      --save-project <file>   write the project used (edit it, then pass with -p)
      --scale <f>             STL units to mm (25.4 for inch STLs)
      --simulate              cut the written program on a voxel stock and report
                              gouges, collisions and rapids into material
                              (exit status 2 if any are found)
";

fn main() -> Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || args.iter().any(|a| a == "-h" || a == "--help") {
        print!("{USAGE}");
        return Ok(());
    }
    let mut stl = None;
    let mut machine_path = None;
    let mut project_path = None;
    let mut out = None;
    let mut save = None;
    let mut auto = false;
    let mut setups_file: Option<PathBuf> = None;
    let mut simulate = false;
    let mut scale = None;
    let mut it = args.into_iter();
    while let Some(a) = it.next() {
        let mut val = || it.next().with_context(|| format!("{a} needs a value"));
        match a.as_str() {
            "--demo" => {
                let p = PathBuf::from(val()?);
                primitives::demo_part().write_stl(&p)?;
                println!("wrote {}", p.display());
                return Ok(());
            }
            "-m" | "--machine" => machine_path = Some(PathBuf::from(val()?)),
            "-p" | "--project" => project_path = Some(PathBuf::from(val()?)),
            "-o" | "--out" => out = Some(PathBuf::from(val()?)),
            "--save-project" => save = Some(PathBuf::from(val()?)),
            "--scale" => scale = Some(val()?.parse::<f64>()?),
            "--auto" => auto = true,
            "--setups" => setups_file = Some(PathBuf::from(val()?)),
            "--simulate" => simulate = true,
            s if s.starts_with('-') => bail!("unknown option {s}\n\n{USAGE}"),
            s => stl = Some(PathBuf::from(s)),
        }
    }
    let machine = match &machine_path {
        Some(p) => MachineConfig::load(p)?,
        None => MachineConfig::default_trunnion_ac_w(),
    };
    let mut project = match &project_path {
        Some(p) => Project::load(p)?,
        None => Project::default(),
    };
    if let Some(s) = scale {
        project.stl_scale = s;
    }
    let stl = match (stl, &project.stl_path) {
        (Some(s), _) => s,
        (None, Some(s)) => {
            // relative to the project file
            let p = PathBuf::from(s);
            match (&project_path, p.is_relative()) {
                (Some(pp), true) => pp.parent().unwrap_or(std::path::Path::new(".")).join(p),
                _ => p,
            }
        }
        _ => bail!("no STL given\n\n{USAGE}"),
    };
    project.stl_path = Some(stl.display().to_string());
    if project_path.is_none() {
        project.name = stl.file_stem().map(|s| s.to_string_lossy().to_uppercase()).unwrap_or_default();
    }
    let t0 = std::time::Instant::now();
    let mesh = Mesh::load_stl(&stl, project.stl_scale)?;
    let part = Part::new(&mesh, &project);
    let (lo, hi) = part.mesh.bbox();
    println!("Machine : {}", machine.name);
    println!("Part    : {} triangles, WCS bbox ({:.2},{:.2},{:.2})..({:.2},{:.2},{:.2})", mesh.tris.len(), lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
    if let Some(f) = &setups_file {
        let (n, notes) = project.import_setups(f, true)?;
        println!("Setups  : {n} from {}", f.display());
        for note in notes {
            println!("  NOTE: {note}");
        }
    } else if project.setups.is_empty() || auto {
        for n in project.auto_setups(&machine, &part) {
            println!("  {n}");
        }
    }
    let cancel = AtomicBool::new(false);
    let res = generate(&project, &machine, &part, &|f, s| eprintln!("[{:6.1}s {:3.0}%] {s}", t0.elapsed().as_secs_f64(), f * 100.0), &cancel)?;
    for (i, s) in project.setups.iter().enumerate() {
        let sol = res.setups[i].solution;
        println!(
            "Setup {}: {:<10} G68.2 I{:.3} J{:.3} K{:.3}  →  {}",
            i + 1,
            s.name,
            s.euler.i,
            s.euler.j,
            s.euler.k,
            match sol {
                Some(v) => format!("{}{:.3} {}{:.3}", machine.kinematics.primary.name, v.primary, machine.kinematics.secondary.name, v.secondary),
                None => "UNREACHABLE".into(),
            }
        );
    }
    for r in &res.ops {
        let (cut, rap) = r.toolpath.lengths();
        let op = &project.setups[r.setup].operations[r.op];
        println!(
            "  {:<10} {:<18} T{}  moves {:>6}  holes {:>2}  cut {:>8.0} mm  rapid {:>7.0} mm  ~{:.1} min",
            project.setups[r.setup].name,
            op.name,
            r.tool.number,
            r.toolpath.moves.len(),
            r.toolpath.holes.len(),
            cut,
            rap,
            r.toolpath.time_min(r.tool.feed, r.tool.plunge_feed, 15000.0)
        );
    }
    for w in &res.warnings {
        println!("WARNING: {w}");
    }
    let out = out.unwrap_or_else(|| stl.with_extension("nc"));
    std::fs::write(&out, &res.gcode)?;
    println!("Wrote {} ({} lines) in {:.1}s; stock remaining {:.0}%", out.display(), res.gcode.lines().count(), t0.elapsed().as_secs_f64(), res.stock_remaining * 100.0);
    if let Some(p) = save {
        // store the STL path relative to the project file when possible
        let abs = |q: &std::path::Path| std::fs::canonicalize(q).unwrap_or_else(|_| q.to_path_buf());
        let stl_abs = abs(&stl);
        let dir = abs(p.parent().filter(|d| !d.as_os_str().is_empty()).unwrap_or(std::path::Path::new(".")));
        project.stl_path = Some(stl_abs.strip_prefix(&dir).map(|r| r.display().to_string()).unwrap_or(stl_abs.display().to_string()));
        project.save(&p)?;
        println!("Saved project {}", p.display());
    }
    if simulate {
        let t = std::time::Instant::now();
        let mut s = camcore::sim::for_part(&res.gcode, &machine, &part, &project.tools, 0.0);
        s.run_to_end();
        for (ln, msg) in &s.program.notes {
            println!("SIM NOTE line {}: {msg}", ln + 1);
        }
        for e in &s.events {
            let tag = if e.kind.is_serious() { "SIM PROBLEM" } else { "SIM NOTE" };
            println!("{tag} line {}: {} ({} voxels): {}", e.line + 1, e.kind.label(), e.count, s.program.lines[e.line].trim());
        }
        let serious = s.events.iter().filter(|e| e.kind.is_serious()).count();
        println!(
            "Simulated {} moves ({:.1} min of machining) on {:.2} mm voxels in {:.1}s: removed {:.1}% of the stock, {serious} problem(s)",
            s.program.moves.len(),
            s.program.total_time / 60.0,
            s.vox.h,
            t.elapsed().as_secs_f64(),
            s.vox.removed_fraction() * 100.0
        );
        if serious > 0 {
            std::process::exit(2);
        }
    }
    Ok(())
}
