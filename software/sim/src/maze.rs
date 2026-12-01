//! Maze geometry from config/maze.toml.
use crate::geom::{v2, Poly, V2};
use serde::Deserialize;

#[derive(Deserialize, Debug, Clone)]
pub struct MazeFile {
    pub meta: Meta,
    #[serde(default)]
    pub wall: Vec<WallDef>,
    #[serde(default, rename = "box")]
    pub boxes: Vec<BoxDef>,
    pub start: Start,
    pub light: Light,
    pub bottle: Bottle,
}

#[derive(Deserialize, Debug, Clone)]
pub struct Meta {
    pub wall_thickness_mm: f64,
    pub arena_mm: [f64; 2],
    #[serde(default = "d500")]
    pub corridor_mm: f64,
}
fn d500() -> f64 { 500.0 }

#[derive(Deserialize, Debug, Clone)]
pub struct WallDef { pub id: String, pub a: [f64; 2], pub b: [f64; 2] }
#[derive(Deserialize, Debug, Clone)]
pub struct BoxDef { pub id: String, pub min: [f64; 2], pub max: [f64; 2] }
#[derive(Deserialize, Debug, Clone)]
pub struct Start { pub x: f64, pub y: f64, pub heading_deg: f64, pub square_min: [f64; 2], pub square_max: [f64; 2] }

impl Start {
    /// Back in the start square: the axle point OR the nose point (nose_mm ahead along heading th, rad) lies inside
    /// the square plus a 60 mm margin. The return leg stops with the axle outside and the nose inside, so the arm can
    /// set the bottle down in the square (config/route.toml, last leg: "nose ends ... inside the start square, axle
    /// outside it").
    pub fn holds(&self, x: f64, y: f64, th: f64, nose_mm: f64) -> bool {
        let inside = |px: f64, py: f64| {
            px > self.square_min[0] - 60.0 && px < self.square_max[0] + 60.0 && py > self.square_min[1] - 60.0 && py < self.square_max[1] + 60.0
        };
        inside(x, y) || inside(x + nose_mm * th.cos(), y + nose_mm * th.sin())
    }
}
#[derive(Deserialize, Debug, Clone)]
pub struct Light { pub x: f64, pub y: f64, pub facing_deg: f64, pub visible_half_angle_deg: f64, pub visible_range_mm: f64 }
#[derive(Deserialize, Debug, Clone)]
pub struct Bottle { pub x: f64, pub y: f64, pub diameter_mm: f64 }

/// Solid obstacle with its id (for touch reports).
#[derive(Clone, Debug)]
pub struct Solid { pub id: String, pub poly: Poly }

#[derive(Clone, Debug)]
pub struct Maze {
    pub file: MazeFile,
    pub solids: Vec<Solid>,
}

impl Maze {
    pub fn load(path: &std::path::Path) -> Result<Maze, String> {
        let s = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Self::parse(&s)
    }
    pub fn parse(s: &str) -> Result<Maze, String> {
        let file: MazeFile = toml::from_str(s).map_err(|e| format!("maze.toml: {e}"))?;
        let t = file.meta.wall_thickness_mm;
        let mut solids = Vec::new();
        for w in &file.wall {
            solids.push(Solid { id: w.id.clone(), poly: Poly::thick_segment(v2(w.a[0], w.a[1]), v2(w.b[0], w.b[1]), t) });
        }
        for b in &file.boxes {
            solids.push(Solid { id: b.id.clone(), poly: Poly::rect(v2(b.min[0], b.min[1]), v2(b.max[0], b.max[1])) });
        }
        Ok(Maze { file, solids })
    }
    /// A maze with its own solids (perturbed walls split into panels; see perturb::draw_maze).
    pub fn from_parts(file: MazeFile, solids: Vec<Solid>) -> Maze { Maze { file, solids } }
    pub fn bottle_c(&self) -> V2 { v2(self.file.bottle.x, self.file.bottle.y) }
    pub fn bottle_r(&self) -> f64 { self.file.bottle.diameter_mm / 2.0 }
}
