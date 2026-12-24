//! The machine simulation of the demo part's generated program must cut
//! without gouges, collisions or rapids into material.

use camcore::machine::MachineConfig;
use camcore::mesh::primitives;
use camcore::project::{generate, Part, Project};
use camcore::sim;
use std::sync::atomic::AtomicBool;

#[test]
fn demo_program_simulates_cleanly() {
    let mesh = primitives::demo_part();
    let mut project = Project::default();
    project.settings.resolution = 0.25;
    let part = Part::new(&mesh, &project);
    let machine = MachineConfig::default_trunnion_ac_w();
    project.auto_setups(&machine, &part);
    let res = generate(&project, &machine, &part, &|_, _| {}, &AtomicBool::new(false)).unwrap();

    let t = std::time::Instant::now();
    let mut s = sim::for_part(&res.gcode, &machine, &part, &project.tools, 0.0);
    let built = t.elapsed();
    s.run_to_end();
    eprintln!(
        "voxel {:.3} mm, grid {:?}, {} moves, {:.1} min program; built in {:.2?}, cut in {:.2?}; removed {:.1}% of stock",
        s.vox.h,
        s.vox.n,
        s.program.moves.len(),
        s.program.total_time / 60.0,
        built,
        t.elapsed() - built,
        s.vox.removed_fraction() * 100.0
    );
    assert!(s.program.notes.is_empty(), "interpreter notes: {:?}", s.program.notes);
    let emitted = res.ops.iter().filter(|o| !o.toolpath.is_empty()).count();
    assert_eq!(s.program.planes.len(), emitted, "one G68.2 per non-empty operation");
    for p in &s.program.planes {
        assert!(p.solution.is_some(), "plane at line {} unreachable", p.line + 1);
    }
    for e in &s.events {
        eprintln!("line {}: {} ({} voxels) at {:?}: {}", e.line + 1, e.kind.label(), e.count, e.pos, s.program.lines[e.line]);
    }
    // The demo's Ø6.8 hole is a stepped mesh measuring Ø6.74, drilled with
    // the Ø6.8 drill (inside the drilling tolerance): that is reported, as a
    // note, and nothing else may be.
    let serious: Vec<_> = s.events.iter().filter(|e| e.kind.is_serious()).collect();
    assert!(serious.is_empty(), "{} serious simulation events", serious.len());
    assert!(s.vox.removed_fraction() > 0.2, "barely cut anything");

    // The check has teeth: tilt the 20 degree plane the wrong way and the
    // same program must crash into the part.
    assert!(res.gcode.contains("I0. J20. K0."));
    let bad = res.gcode.replace("I0. J20. K0.", "I0. J-20. K0.");
    let mut s = sim::for_part(&bad, &machine, &part, &project.tools, 0.0);
    s.run_to_end();
    let serious = s.events.iter().filter(|e| e.kind.is_serious()).count();
    eprintln!("mirrored plane: {serious} serious events, first: {:?}", s.events.iter().find(|e| e.kind.is_serious()).map(|e| e.kind));
    assert!(serious > 0, "a mis-tilted plane went unnoticed");
}
