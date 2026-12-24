//! Core CAM engine: STL → 3+2 (tilted workplane) toolpaths → Fanuc G68.2 G-code.
//!
//! Coordinate conventions
//! * **WCS** — the work coordinate system (G54). The loaded mesh is translated so
//!   that the chosen WCS origin is at (0,0,0). WCS axes are parallel to the
//!   machine axes when every rotary axis is at 0.
//! * **Feature frame** — the tilted workplane defined by G68.2. Its origin and
//!   orientation are given in WCS; toolpaths are computed and output in it, with
//!   the tool pointing along feature −Z (tool axis = feature +Z).

pub mod bvh;
pub mod contour;
pub mod frame;
pub mod heightmap;
pub mod kinematics;
pub mod machine;
pub mod mesh;
pub mod ops;
pub mod post;
pub mod project;
pub mod setups;
pub mod sim;
pub mod stock;
pub mod toolpath;

pub use glam::{DMat3, DVec3};
