# TiltCAM

STL → 3+2 tilted-workplane toolpaths → **Fanuc G68.2** G-code, for 5/6-axis machines,
driven by a machine definition file. Desktop app for Windows, macOS and Linux, plus a
command-line tool.

- Picks tilted workplanes automatically from the part geometry and **what your machine can
  reach**, or you define them (presets, Euler I/J/K, or "normal to this face").
- Predicts the rotary angles G53.1 will choose, for any kinematics: table/table,
  head/head or head/table.
- Operations per workplane: face, Z-level rough, raster finish, waterline finish, and
  drilling (detects round holes aligned with the tool axis; G81/G83).
- In-process stock carried between setups, so later setups only cut what is left.
- Holder and fixture collision avoidance; every finishing path is checked against the exact
  part geometry (no gouges between grid points).
- Machine view: shows the part posed as the rotaries will hold it, so you can verify
  rotary directions before cutting.

![](docs/screenshot.png)

## Build and run

Needs Rust (stable, 1.85+).

```bash
cargo build --release
./target/release/tiltcam                 # desktop app
./target/release/tiltcam-cli --help      # command line
```

Linux needs the usual GUI development packages:
`sudo apt install libxkbcommon-dev libgl1-mesa-dev libx11-dev libxcursor-dev libxrandr-dev libxi-dev libwayland-dev`.

On Windows the result is `target\release\tiltcam.exe`.

### Releases

Prebuilt desktops are on the GitHub **Releases** page: a macOS universal `.dmg`, a Windows
installer `.exe` (plus a portable `.zip`) and a Linux `.deb` (plus a `.tar.gz`). CI
(`.github/workflows/release.yml`) runs the tests on all three platforms for every push and
pull request to `main`; a push to `main` also tags the commit with the version in
`tiltcam/Cargo.toml` and uploads the builds to the release `tiltcam-<version>`. Bump that
version to start a new release.

The macOS app is ad-hoc signed, not notarized: the first time, right-click it and choose
**Open**.

### Updates

At startup TiltCAM checks the latest release and, if it is newer, offers **Update and
restart**, **Later** or **Skip this version** (turn the check off, or check by hand, in the
**Help** menu; `TILTCAM_NO_UPDATE_CHECK=1` disables it). `tiltcam --check-update` and
`tiltcam --update` do the same from a terminal.

Each release carries `update.json` and `update.json.sig`. CI signs the manifest with the
Ed25519 key in the `TILTCAM_UPDATE_SIGNING_KEY` repository secret, and the app accepts it only
if it verifies against the public key built into `tiltcam/src/update.rs`. The manifest holds
the SHA-256 of each download, so nothing is installed unless it matches. Updating replaces
`TiltCAM.app` on macOS (keep it in Applications, not on the disk image). On Windows it reruns
the installer silently, or swaps the executables of a portable copy. On Linux it replaces
the binaries of a tarball copy; a `.deb` install gets a link to the release page instead.
If the signing key is ever lost, generate a new pair (`openssl genpkey -algorithm ed25519`),
put the private key in the secret and the public key in `update.rs`. Copies with the old
key can't verify new releases, so they must be updated by hand once.

### Desktop app

1. **Machine ▸ Edit machine…**: describe your machine (see below). The app remembers it.
2. **File ▸ Open STL…** (or drag the file onto the window). The part is placed so the chosen
   WCS origin (default: stock top centre) is G54 X0 Y0 Z0. Set stock margins and the fixture.
3. **Setups ▸ Auto-pick**: workplanes are chosen to cover the most surface the machine can
   reach (TOP first, principal directions preferred), each with default operations. Edit or
   add setups by hand; double-click the part to pick a face for "Axis normal to picked face".
4. **Generate toolpaths**, inspect them (colour by setup, per-setup or per-op toolpaths, the
   G-code tab, machine view), then **Export G-code…**.
5. **Simulate** plays the program on the machine (see below).

Projects (part path, stock, tools, setups, operations) are saved as TOML (File ▸ Save project).

**Setups ▸ Import/Export** (also in the File menu) saves setups on their own, to reuse on
other parts. The file holds every setup or only the selected one, with its operations, the
tools those operations use, and the WCS origin choice the G68.2 origins are relative to.
Importing (from a setups file or a saved project) adds to the current setups or replaces them:
- Tools missing from the tool library are added.
- A tool number the project already defines differently keeps the project's tool, with a
  warning.
- Clashing setup names get a suffix.
- A different WCS origin choice is flagged, because the G68.2 origins assume it.

Start-up options: `tiltcam [part.stl | project.toml] [--machine m.toml] [--demo] [--auto] [--generate] [--simulate <seconds|end>]`.

### Simulator

**Simulate** (right panel) runs the generated program the way the control will. It reads the
**G-code text**, not TiltCAM's internal toolpaths, so the post output itself is checked:
`G68.2` frames, `G53.1` tool-axis changes, `G43`, `G28` retracts and the `G81`/`G83` cycles.
**File ▸ Simulate G-code file…** does the same for any program, against the loaded part's stock
and fixture, with tools taken from the tool library (or the program's header comments).

- The stock is a voxel model (about 4 million voxels; 0.42 mm for the demo part) that the tool
  cuts as it moves. Each cut face takes its setup's colour. Gouges are red, untouched stock is
  tan and the fixture is grey.
- Transport: restart, play/pause, step a move, next line, run to the end, a speed slider (x1
  to x2000) and a timeline to scrub. The bar shows the running line, tool, rotary angles,
  plane coordinates and feed. *Follow G-code* highlights the line in the G-code tab. *Machine
  pose* tilts the part as the rotaries hold it at each `G53.1`.
- **Problems found:** gouges (the cutter entering the part by more than half a voxel), rapids
  into material, cutting with the spindle stopped, the shank or holder hitting material, any
  contact with the fixture, and tools missing from the library. *Stop at problems* pauses on
  each one; click one in the list to jump to it. A drill wider than the modelled hole (allowed
  by the drilling tolerance) is shown as a note.
- **Program checks:** `G53.1`, tool changes or rotary homing with the tool not retracted, moving
  in a `G68.2` plane without `G53.1`, `G43 H` not matching the tool, feeds without `G43`, a plane
  outside the rotary limits, and codes the simulator doesn't model.
- Command line: `tiltcam-cli part.stl -o part.nc --simulate` prints the same report and exits
  with status 2 if there are problems.

### Command line

```bash
# automatic workplanes and default operations, built-in machine
tiltcam-cli part.stl -o part.nc

# your machine; save the project so you can edit setups/ops and re-run
tiltcam-cli part.stl -m machines/my_machine.toml -o part.nc --save-project part.toml
tiltcam-cli -p part.toml -m machines/my_machine.toml -o part.nc

# setups exported from the app (Setups > Import/Export), applied to another part
tiltcam-cli other.stl -m machines/my_machine.toml --setups vise_6_sides.toml -o other.nc

tiltcam-cli --demo examples/demo_part.stl   # write the demo part
```

`examples/demo_project.toml` and `examples/demo_part.nc` are the demo part's project and output.

## Machine definition

`machines/fanuc_31ib5_trunnion_ac_w.toml` is the built-in default: XYZ, an A/C trunnion
table and a W quill, Fanuc 31i-B5. Copy it and edit it. Each key is commented in the file.

| Section | What it sets |
|---|---|
| `[kinematics]` `kind` | `table_table` (both rotaries in the table), `head_head`, or `head_table` (`primary` = head axis, `secondary` = table axis) |
| `primary` / `secondary` | axis letter, rotation `axis` vector, `direction` (+1/−1), `min`/`max`, `continuous`; `pivot` (travel check only). For table/table, `primary` is the tilting axis on the bed and `secondary` rides on it. |
| `solution_preference` | which of the (usually two) G53.1 solutions your control picks: `primary_negative`, `primary_positive` or `shortest`. Set it to match the control parameter, so the predicted angles are the real ones. |
| `[extra_linear]` | the 6th axis when it is linear (W quill, U slide). With `program_position` set, it is driven there with `G53` before each operation and held; otherwise it is never commanded. |
| `[controller]` | program number, units, WCS, line numbers, safe-start / Z-retract / rotary-home / tool-change blocks, coolant codes, canned cycles on/off, G43-after-G53.1, number format, feed cap |
| `[travel_check]` | optional linear-travel check (needs the G54 values and pivots) |

**Rotary `direction`.** A positive command turns the moving member right-handed about `axis`
(`+1`) or left-handed (`−1`). Under ISO 841, table axes usually come out as `−1`, because the
axis sign describes the tool moving relative to the part. Machines differ, so verify yours.

## Output

Each operation is a self-contained block:

```
(OP 5 - BACK +Y - ROUGH Z-LEVEL - T1)
G17 G40 G49 G80 G69 G90 G94
G91 G28 Z0.
G90
T1 M06
G90 G54
G68.2 X0. Y0. Z0. I180. J90. K0.     (feature plane: origin in G54, Euler Z-X-Z)
G53.1                                 (control orients the tool to the plane)
(EXPECT A-90. C0.)                    (what TiltCAM predicts G53.1 will do)
G00 X47.267 Y-41.027
S8000 M03
G43 H1 Z37.242                        (length comp applied in the tilted plane)
M08
G01 Z30.3 F300
...                                   (3-axis moves in feature coordinates)
G00 Z37.242
M09
M05
G69
G91 G28 Z0.
G90
G49
```

## Before the first cut: checklist

1. **Rotary directions.** Select a tilted setup and tick *Machine view*. Run that operation's
   `G68.2`/`G53.1` lines in single block and compare the real pose with the picture and the
   `(EXPECT …)` comment. If they differ, fix `direction` or `solution_preference`.
2. **Linear rapids in G68.2.** The control must interpolate rapids in a straight line while
   G68.2 is active. On Fanuc this is linear-interpolation positioning, usually parameter 1401#1
   (LRP); check your parameter manual. Otherwise G00 moves dog-leg in the tilted plane.
3. **G54 and the origin choice** must match how the stock is set up on the machine.
4. **Tool lengths and holders.** Set the holder diameter and stickout in the tool library
   (Tools ▸ Tool library…). Holder collisions are only checked when they are set.
5. **Fixture.** Default: a block under the stock footprint. Adjust its XY margin and top Z to
   your vise or pedestal.
6. **Simulate** it here, then in your usual verifier if you have one, then dry-run above the
   part.

## How it works

- **Kinematics.** Both rotary axes are solved in closed form (Paden–Kahan subproblem 2), so
  one solver covers table/table, head/head and head/table, with limits, `continuous` wrap,
  ±360° alternatives and the solution preference. Tested round-trip over hundreds of
  directions.
- **Workplane selection.** Faces are clustered by normal into candidate directions, plus the
  principal ones. Unreachable directions are discarded. Each candidate's accessible surface is
  ray-cast against a BVH, then a greedy set-cover picks the setups. Every face is then assigned
  to the most face-on setup that reaches it; finishing can be limited to the setup's own faces.
- **Toolpaths.** The mesh is transformed into each feature frame and a drop-cutter heightmap
  is computed in parallel (exact vertex/edge/facet tests for flat and ball cutters, with
  height-sorted pruning). The holder is modelled as a cylinder above the stickout, on a coarser
  grid with a conservative padded radius.
  - Roughing: Z-levels plus extra levels at flat faces, zig-zag clearing, and wall contours
    located exactly by bisection.
  - Finishing: raster, and waterline from contours of the CL surface. Each finishing path is
    densified, lifted to the exact cutter contact height with adaptive subdivision, then
    simplified.
- **Stock.** A voxel model, updated conservatively after each roughing pass. Later setups only
  rough remaining material thicker than three voxels.
- **Tests.** `cargo test --workspace --release` runs unit tests (kinematics, Euler angles,
  drop-cutter against brute force, contours, number format) and an end-to-end gouge test. The
  gouge test machines the demo part on all automatically chosen setups and checks every move
  against exact geometry. The simulation test runs the demo's G-code through the simulator and
  requires no problems. It then tilts one `G68.2` plane the wrong way and requires the
  simulator to catch the crash.

## Limitations

- **3+2 positioning only.** No simultaneous 5-axis (no TCPM/G43.4 toolpaths).
- **G01 only.** No G02/G03 arcs; programs are long.
- **Roughing enters by plunging** at the plunge feed. Use centre-cutting end mills. No
  adaptive/trochoidal clearing or helical ramps yet.
- **Cutters:** flat, ball and drill. No bull-nose yet.
- **Collision model:** part, a box fixture and a cylindrical holder. The spindle head, trunnion
  and table are not modelled; the travel check is approximate. The simulator models the top
  15 mm of the fixture block and an 80 mm holder. Its resolution is the voxel size, and it
  simulates rapids as straight lines (linear rapids, checklist item 2).
- **Hole detection** finds round holes along the setup's tool axis. Drill depth comes from the
  model; through holes break out by 0.3 × D + 0.5 mm below the part.
- **G68.2 P0 only** (Euler Z-X-Z). The default is K=0, so the feature X axis stays in the WCS
  XY plane.
- **G53.1 solution choice.** TiltCAM predicts it from `solution_preference`; the control
  decides it from its parameters. They must agree.
- Toolpath accuracy depends on grid resolution (automatic, about 1/450 of the stock size;
  adjustable). Finishing is verified exactly; roughing straight passes are checked at grid
  nodes and protected by the stock allowance.
