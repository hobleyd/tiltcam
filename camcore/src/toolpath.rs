use glam::DVec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MoveKind {
    Rapid,
    Feed,
    Plunge,
}

#[derive(Clone, Copy, Debug)]
pub struct Move {
    pub kind: MoveKind,
    pub p: DVec3,
}

/// A drilled hole in feature coordinates.
#[derive(Clone, Copy, Debug)]
pub struct Hole {
    pub x: f64,
    pub y: f64,
    /// Surface height at the hole mouth.
    pub top: f64,
    /// Final drill depth (tip).
    pub bottom: f64,
    pub diameter: f64,
    pub through: bool,
}

/// Toolpath for one operation, in feature (tilted-plane) coordinates.
#[derive(Clone, Debug, Default)]
pub struct Toolpath {
    pub moves: Vec<Move>,
    pub holes: Vec<Hole>,
    /// Safe retract height along the tool axis.
    pub clearance_z: f64,
    /// R-plane offset for drilling.
    pub retract_gap: f64,
}

impl Toolpath {
    pub fn is_empty(&self) -> bool {
        self.moves.is_empty() && self.holes.is_empty()
    }

    /// (cutting length, rapid length) in mm.
    pub fn lengths(&self) -> (f64, f64) {
        let mut cut = 0.0;
        let mut rap = 0.0;
        for w in self.moves.windows(2) {
            let d = (w[1].p - w[0].p).length();
            if w[1].kind == MoveKind::Rapid { rap += d } else { cut += d }
        }
        (cut, rap)
    }

    /// Rough cycle-time estimate in minutes.
    pub fn time_min(&self, feed: f64, plunge: f64, rapid: f64) -> f64 {
        let mut t = 0.0;
        for w in self.moves.windows(2) {
            let d = (w[1].p - w[0].p).length();
            t += d / match w[1].kind {
                MoveKind::Rapid => rapid,
                MoveKind::Feed => feed,
                MoveKind::Plunge => plunge,
            };
        }
        for h in &self.holes {
            t += 2.0 * (h.top + self.retract_gap - h.bottom) / plunge.max(1.0);
        }
        t
    }
}

/// Incremental toolpath writer that handles retract/approach linking.
pub struct PathBuilder {
    pub tp: Toolpath,
    cur: Option<DVec3>,
    cutting: bool,
}

impl PathBuilder {
    pub fn new(clearance_z: f64) -> Self {
        PathBuilder { tp: Toolpath { clearance_z, ..Default::default() }, cur: None, cutting: false }
    }

    pub fn current(&self) -> Option<DVec3> {
        if self.cutting { self.cur } else { None }
    }

    fn push(&mut self, kind: MoveKind, p: DVec3) {
        if let Some(c) = self.cur
            && (c - p).length_squared() < 1e-12 {
                return;
            }
        self.tp.moves.push(Move { kind, p });
        self.cur = Some(p);
    }

    pub fn retract(&mut self) {
        if let Some(c) = self.cur {
            self.push(MoveKind::Rapid, DVec3::new(c.x, c.y, self.tp.clearance_z));
        }
        self.cutting = false;
    }

    /// Retract, rapid over, rapid down to `approach_z`, then plunge to `p`.
    pub fn approach(&mut self, p: DVec3, approach_z: f64) {
        self.retract();
        let cz = self.tp.clearance_z;
        let az = approach_z.min(cz).max(p.z);
        self.push(MoveKind::Rapid, DVec3::new(p.x, p.y, cz));
        self.push(MoveKind::Rapid, DVec3::new(p.x, p.y, az));
        self.push(MoveKind::Plunge, p);
        self.cutting = true;
    }

    pub fn feed(&mut self, p: DVec3) {
        self.push(MoveKind::Feed, p);
        self.cutting = true;
    }

    pub fn finish(mut self) -> Toolpath {
        self.retract();
        self.tp
    }
}
