//! Fanuc 30i/31i-B5 post: tilted working plane (G68.2 P0 Euler Z-X-Z) + G53.1.

use crate::frame::EulerZXZ;
use crate::kinematics::RotarySolution;
use crate::machine::{MachineConfig, Units};
use crate::ops::{Operation, Tool};
use crate::toolpath::{MoveKind, Toolpath};
use glam::DVec3;
use std::fmt::Write;

/// One operation ready to post.
pub struct PostOp<'a> {
    pub setup_name: &'a str,
    pub origin: DVec3,
    pub euler: EulerZXZ,
    pub solution: Option<RotarySolution>,
    pub op: &'a Operation,
    pub tool: &'a Tool,
    pub toolpath: &'a Toolpath,
}

/// Fanuc number format: always a decimal point, trailing zeros trimmed.
pub fn fnum(v: f64, dp: usize) -> String {
    let mut s = format!("{:.*}", dp, v);
    if s.contains('.') {
        while s.ends_with('0') {
            s.pop();
        }
    }
    if s == "-0." || s == "-." {
        s = "0.".into();
    }
    if s.starts_with("-0") && s[1..].chars().all(|c| c == '0' || c == '.') {
        s = "0.".into();
    }
    s
}

struct Writer {
    out: String,
    n: u32,
    inc: u32,
    numbers: bool,
}

impl Writer {
    fn line(&mut self, s: &str) {
        for l in s.split('\n') {
            let l = l.trim();
            if l.is_empty() {
                continue;
            }
            if self.numbers && !l.starts_with('(') && !l.starts_with('%') && !l.starts_with('O') {
                self.n += self.inc;
                let _ = writeln!(self.out, "N{} {}", self.n, l);
            } else {
                let _ = writeln!(self.out, "{l}");
            }
        }
    }
}

/// Fanuc-safe comment: printable ASCII only, no nested parentheses, uppercase.
pub fn comment(s: &str) -> String {
    let c: String = s
        .chars()
        .map(|c| match c {
            '(' | ')' => ' ',
            'Ø' | 'ø' => 'D',
            '·' | '–' | '—' => '-',
            '°' => ' ',
            c if c.is_ascii_graphic() || c == ' ' => c,
            _ => ' ',
        })
        .collect();
    let c = c.split_whitespace().collect::<Vec<_>>().join(" ");
    format!("({})", c.to_uppercase())
}

pub fn fanuc(machine: &MachineConfig, program_name: &str, ops: &[PostOp]) -> String {
    let c = &machine.controller;
    let k = &machine.kinematics;
    let (scale, dp) = match c.units {
        Units::Mm => (1.0, c.decimals),
        Units::Inch => (1.0 / 25.4, c.decimals + 1),
    };
    let ln = |v: f64| fnum(v * scale, dp);
    let ang = |v: f64| fnum(v, 3);
    let feed = |v: f64| fnum((v.min(c.max_feed)) * scale, if c.units == Units::Mm { 0 } else { 1 });
    let pn = &k.primary.name;
    let sn = &k.secondary.name;
    let mut w = Writer { out: String::new(), n: 0, inc: c.line_number_increment.max(1), numbers: c.line_numbers };

    w.line("%");
    w.line(&format!("O{:04} {}", c.program_number, comment(program_name)));
    w.line(&comment("TILTCAM - FANUC G68.2 TILTED WORKING PLANE"));
    w.line(&comment(&format!("MACHINE: {}", machine.name)));
    w.line(&comment(&format!("ROTARIES: {pn} PRIMARY, {sn} SECONDARY - G53.1 PREDICTED ANGLES IN COMMENTS")));
    w.line(&comment("REQUIRES LINEAR-INTERPOLATION RAPIDS IN G68.2 MODE"));
    let mut seen = Vec::new();
    for o in ops {
        if !seen.contains(&o.tool.number) {
            seen.push(o.tool.number);
            w.line(&comment(&format!("T{} D{} {} - {}", o.tool.number, ln(o.tool.diameter), o.tool.kind_label(), o.tool.name)));
        }
    }
    w.line(match c.units {
        Units::Mm => "G21",
        Units::Inch => "G20",
    });
    w.line(&c.safe_start_block);
    w.line(&c.z_retract_block);

    let mut current_tool: Option<u32> = None;
    for (idx, o) in ops.iter().enumerate() {
        let tp = o.toolpath;
        if tp.is_empty() {
            continue;
        }
        w.line(&comment(&format!("OP {} - {} - {} - T{}", idx + 1, o.setup_name, o.op.name, o.tool.number)));
        w.line(&c.safe_start_block);
        if current_tool != Some(o.tool.number) {
            w.line(&c.z_retract_block);
            if c.rotary_home_before_tool_change && !c.rotary_home_block.trim().is_empty() {
                w.line(&c.rotary_home_block.replace("{P}", pn).replace("{S}", sn));
            }
            w.line(&c.tool_change.replace("{T}", &o.tool.number.to_string()));
            current_tool = Some(o.tool.number);
        }
        if let Some(x) = &machine.extra_linear
            && let Some(p) = x.program_position {
                w.line(&format!("G53 G00 {}{}", x.name, ln(p)));
            }
        w.line(&format!("G90 {}", c.wcs));
        w.line(&format!(
            "G68.2 X{} Y{} Z{} I{} J{} K{}",
            ln(o.origin.x),
            ln(o.origin.y),
            ln(o.origin.z),
            ang(o.euler.i),
            ang(o.euler.j),
            ang(o.euler.k)
        ));
        w.line("G53.1");
        if c.comment_expected_angles
            && let Some(s) = o.solution {
                w.line(&format!("(EXPECT {pn}{} {sn}{})", ang(s.primary), ang(s.secondary)));
            }
        // First position
        let first = if let Some(m) = tp.moves.first() {
            m.p
        } else {
            let h = tp.holes[0];
            DVec3::new(h.x, h.y, tp.clearance_z)
        };
        w.line(&format!("G00 X{} Y{}", ln(first.x), ln(first.y)));
        w.line(&format!("S{} M03", fnum(o.tool.rpm.round(), 0).trim_end_matches('.')));
        if c.tlc_after_g53_1 {
            w.line(&format!("G43 H{} Z{}", o.tool.number, ln(tp.clearance_z)));
        } else {
            w.line(&format!("G00 Z{}", ln(tp.clearance_z)));
        }
        if o.op.coolant {
            w.line(&c.coolant_on);
        }

        // Motion, modal
        let mut last = DVec3::new(first.x, first.y, tp.clearance_z);
        let mut gmode = 0; // 0 rapid, 1 feed
        let mut last_f = -1.0;
        for m in &tp.moves {
            let p = m.p;
            let mut words = String::new();
            let (g, f) = match m.kind {
                MoveKind::Rapid => (0, None),
                MoveKind::Feed => (1, Some(o.tool.feed)),
                MoveKind::Plunge => (1, Some(o.tool.plunge_feed)),
            };
            if g != gmode {
                words.push_str(if g == 0 { "G00" } else { "G01" });
                gmode = g;
            }
            let mut moved = false;
            for (axis, a, b) in [("X", p.x, last.x), ("Y", p.y, last.y), ("Z", p.z, last.z)] {
                if ln(a) != ln(b) {
                    if !words.is_empty() {
                        words.push(' ');
                    }
                    words.push_str(&format!("{axis}{}", ln(a)));
                    moved = true;
                }
            }
            if !moved {
                last = p;
                continue;
            }
            if let Some(f) = f
                && (f - last_f).abs() > 1e-9 {
                    words.push_str(&format!(" F{}", feed(f)));
                    last_f = f;
                }
            w.line(&words);
            last = p;
        }

        // Drilling
        if !tp.holes.is_empty() {
            let mut first_hole = true;
            for h in &tp.holes {
                let r = h.top + tp.retract_gap;
                if c.canned_cycles {
                    if first_hole {
                        w.line(&format!("G00 Z{}", ln(tp.clearance_z)));
                        let cycle = if o.op.peck > 0.0 {
                            format!(
                                "G98 G83 X{} Y{} Z{} R{} Q{} F{}",
                                ln(h.x),
                                ln(h.y),
                                ln(h.bottom),
                                ln(r),
                                ln(o.op.peck),
                                feed(o.tool.plunge_feed)
                            )
                        } else {
                            format!("G98 G81 X{} Y{} Z{} R{} F{}", ln(h.x), ln(h.y), ln(h.bottom), ln(r), feed(o.tool.plunge_feed))
                        };
                        w.line(&cycle);
                        first_hole = false;
                    } else {
                        w.line(&format!("X{} Y{} Z{} R{}", ln(h.x), ln(h.y), ln(h.bottom), ln(r)));
                    }
                } else {
                    w.line(&format!("G00 X{} Y{}", ln(h.x), ln(h.y)));
                    w.line(&format!("Z{}", ln(r)));
                    w.line(&format!("G01 Z{} F{}", ln(h.bottom), feed(o.tool.plunge_feed)));
                    w.line(&format!("G00 Z{}", ln(tp.clearance_z)));
                }
            }
            if c.canned_cycles {
                w.line("G80");
            }
        }

        w.line(&format!("G00 Z{}", ln(tp.clearance_z)));
        if o.op.coolant {
            w.line(&c.coolant_off);
        }
        w.line("M05");
        w.line("G69");
        w.line(&c.z_retract_block);
        w.line("G49");
    }

    w.line(&comment("END"));
    w.line("G69 G49");
    w.line(&c.z_retract_block);
    if !c.rotary_home_block.trim().is_empty() {
        w.line(&c.rotary_home_block.replace("{P}", pn).replace("{S}", sn));
    }
    w.line("M30");
    w.line("%");
    w.out
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn comments_are_ascii() {
        assert_eq!(comment("Fanuc · A/C (trunnion) Ø6"), "(FANUC - A/C TRUNNION D6)");
    }

    #[test]
    fn numbers() {
        assert_eq!(fnum(10.0, 3), "10.");
        assert_eq!(fnum(-0.5, 3), "-0.5");
        assert_eq!(fnum(-0.0001, 3), "0.");
        assert_eq!(fnum(1.23456, 3), "1.235");
        assert_eq!(fnum(0.0, 3), "0.");
    }
}
