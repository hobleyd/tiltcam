use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};
use std::path::Path;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KinematicType {
    /// Both rotaries in the table (e.g. A/C or B/C trunnion). `primary` is the
    /// tilting axis mounted on the machine bed, `secondary` rides on it.
    TableTable,
    /// Both rotaries in the head (e.g. C/A or C/B fork head). `primary` is
    /// attached to the machine, `secondary` carries the spindle.
    HeadHead,
    /// `primary` is the head axis, `secondary` the table axis.
    HeadTable,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SolutionPreference {
    /// Prefer the solution whose primary (tilt) angle is negative.
    PrimaryNegative,
    /// Prefer the solution whose primary (tilt) angle is positive.
    PrimaryPositive,
    /// Prefer the smallest total rotary movement from zero.
    Shortest,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Units {
    Mm,
    Inch,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RotaryAxis {
    /// Address letter, e.g. "A", "B", "C".
    pub name: String,
    /// Rotation axis direction (machine coordinates, all rotaries at 0).
    pub axis: [f64; 3],
    /// A point on the rotation axis (machine coordinates, all rotaries at 0).
    /// Only used for the travel-limit check.
    #[serde(default)]
    pub pivot: [f64; 3],
    /// +1: a positive command rotates the moving member right-handed about
    /// `axis`. −1: left-handed. ISO 841 table axes are usually −1 with
    /// axis = +X/+Y/+Z, head axes +1. Verify on the machine!
    #[serde(default = "one")]
    pub direction: f64,
    #[serde(default = "neg_inf")]
    pub min: f64,
    #[serde(default = "pos_inf")]
    pub max: f64,
    /// Rotates without limit (output angle is kept within ±180).
    #[serde(default)]
    pub continuous: bool,
}

fn one() -> f64 {
    1.0
}
fn neg_inf() -> f64 {
    -360.0
}
fn pos_inf() -> f64 {
    360.0
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Kinematics {
    pub kind: KinematicType,
    pub primary: RotaryAxis,
    pub secondary: RotaryAxis,
    /// Spindle direction (tip → spindle) with head axes at 0.
    #[serde(default = "z_axis")]
    pub tool_axis: [f64; 3],
    /// Which of the (usually two) solutions the control picks for G53.1.
    /// Must match the control's parameter setting — the post only uses it to
    /// predict and check the angles.
    pub solution_preference: SolutionPreference,
    /// Head pivot offset: vector from the spindle gauge point to the head pivot
    /// (head/head-table machines only, travel check).
    #[serde(default)]
    pub head_pivot_offset: [f64; 3],
}

fn z_axis() -> [f64; 3] {
    [0.0, 0.0, 1.0]
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LinearAxis {
    pub name: String,
    pub min: f64,
    pub max: f64,
}

/// A 6th axis that is linear (e.g. a W quill or a U facing slide).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ExtraLinearAxis {
    pub name: String,
    /// Direction in machine coordinates (informational).
    #[serde(default = "z_axis")]
    pub direction: [f64; 3],
    pub min: f64,
    pub max: f64,
    /// If set, the axis is positioned with `G53 G0 <name><pos>` before each
    /// operation and held there; otherwise it is never commanded.
    #[serde(default)]
    pub program_position: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ControllerConfig {
    /// Program number (O-word).
    #[serde(default = "default_prog")]
    pub program_number: u32,
    #[serde(default = "default_units")]
    pub units: Units,
    #[serde(default = "default_wcs")]
    pub wcs: String,
    #[serde(default)]
    pub line_numbers: bool,
    #[serde(default = "default_line_inc")]
    pub line_number_increment: u32,
    /// Block used to retract Z to its safe machine position.
    #[serde(default = "default_z_retract")]
    pub z_retract_block: String,
    /// Block(s) used to return the rotaries home at program end. Use `{P}` and
    /// `{S}` for the primary/secondary axis letters. Empty = don't.
    #[serde(default = "default_rotary_home")]
    pub rotary_home_block: String,
    /// Send the rotaries home before every tool change (needed on machines
    /// whose ATC cannot reach a tilted table/head).
    #[serde(default)]
    pub rotary_home_before_tool_change: bool,
    #[serde(default = "default_safe_start")]
    pub safe_start_block: String,
    #[serde(default = "default_tool_change")]
    pub tool_change: String,
    /// Emit G43 H after G53.1 (Fanuc requires TLC to be (re)applied in the tilted plane).
    #[serde(default = "yes")]
    pub tlc_after_g53_1: bool,
    #[serde(default = "default_coolant_on")]
    pub coolant_on: String,
    #[serde(default = "default_coolant_off")]
    pub coolant_off: String,
    /// Use G81/G83 canned cycles for drilling (Fanuc allows them in G68.2).
    #[serde(default = "yes")]
    pub canned_cycles: bool,
    /// Emit the predicted rotary angles as a comment after G53.1.
    #[serde(default = "yes")]
    pub comment_expected_angles: bool,
    /// Decimal places for linear words (mm). Inch uses +1.
    #[serde(default = "default_dp")]
    pub decimals: usize,
    /// Feed-rate cap (mm/min) applied to all feeds.
    #[serde(default = "default_max_feed")]
    pub max_feed: f64,
}

fn default_prog() -> u32 {
    1000
}
fn default_units() -> Units {
    Units::Mm
}
fn default_wcs() -> String {
    "G54".into()
}
fn default_line_inc() -> u32 {
    10
}
fn default_z_retract() -> String {
    "G91 G28 Z0.\nG90".into()
}
fn default_rotary_home() -> String {
    "G91 G28 {P}0. {S}0.\nG90".into()
}
fn default_safe_start() -> String {
    "G17 G40 G49 G80 G69 G90 G94".into()
}
fn default_tool_change() -> String {
    "T{T} M06".into()
}
fn default_coolant_on() -> String {
    "M08".into()
}
fn default_coolant_off() -> String {
    "M09".into()
}
fn default_dp() -> usize {
    3
}
fn default_max_feed() -> f64 {
    10000.0
}
fn yes() -> bool {
    true
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TravelCheck {
    #[serde(default)]
    pub enabled: bool,
    /// Machine coordinates of the WCS origin with all rotaries at 0 (the G54 values).
    #[serde(default)]
    pub wcs_origin_machine: [f64; 3],
}

impl Default for TravelCheck {
    fn default() -> Self {
        TravelCheck { enabled: false, wcs_origin_machine: [0.0; 3] }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct MachineConfig {
    pub name: String,
    pub controller: ControllerConfig,
    pub kinematics: Kinematics,
    pub linear: Vec<LinearAxis>,
    #[serde(default)]
    pub extra_linear: Option<ExtraLinearAxis>,
    #[serde(default)]
    pub travel_check: TravelCheck,
}

impl MachineConfig {
    pub fn load(path: &Path) -> Result<Self> {
        let s = std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
        Self::from_toml(&s).with_context(|| format!("parsing {}", path.display()))
    }

    pub fn from_toml(s: &str) -> Result<Self> {
        let m: MachineConfig = toml::from_str(s)?;
        m.validate()?;
        Ok(m)
    }

    pub fn to_toml(&self) -> String {
        toml::to_string_pretty(self).unwrap_or_default()
    }

    pub fn validate(&self) -> Result<()> {
        let k = &self.kinematics;
        let a = glam::DVec3::from(k.primary.axis);
        let b = glam::DVec3::from(k.secondary.axis);
        anyhow::ensure!(a.length() > 1e-9 && b.length() > 1e-9, "rotary axis vectors must be non-zero");
        anyhow::ensure!(
            a.normalize().cross(b.normalize()).length() > 1e-6,
            "primary and secondary rotary axes must not be parallel"
        );
        for ax in [&k.primary, &k.secondary] {
            anyhow::ensure!(ax.min < ax.max, "axis {} has min >= max", ax.name);
            anyhow::ensure!(ax.direction.abs() == 1.0, "axis {} direction must be +1 or -1", ax.name);
        }
        Ok(())
    }

    /// A typical 6-axis configuration: XYZ, A/C trunnion table, W quill, Fanuc 31i-B5.
    pub fn default_trunnion_ac_w() -> Self {
        Self::from_toml(DEFAULT_MACHINE_TOML).expect("built-in machine config is valid")
    }
}

pub const DEFAULT_MACHINE_TOML: &str = include_str!("../../machines/fanuc_31ib5_trunnion_ac_w.toml");
