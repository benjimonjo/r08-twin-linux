//! Plates and pipes the user mapped with the tool tip. Coordinates are panel inches.
use crate::kinematics::world_to_base;
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase")]
pub enum Object {
    /// Three points on the top face: a corner, the next corner, and a point on the far side.
    Plate {
        name: String,
        pts: Vec<[f64; 3]>,
        #[serde(rename = "t", default = "half")]
        thickness: f64,
    },
    /// Two points along the top of the pipe.
    Pipe {
        name: String,
        pts: Vec<[f64; 3]>,
        #[serde(rename = "d", default = "four")]
        outer: f64,
        #[serde(rename = "id", default)]
        inner: f64,
    },
}
fn half() -> f64 {
    0.5
}
fn four() -> f64 {
    4.0
}

impl Object {
    pub fn name(&self) -> &str {
        match self {
            Object::Plate { name, .. } | Object::Pipe { name, .. } => name,
        }
    }
    pub fn points(&self) -> &[[f64; 3]] {
        match self {
            Object::Plate { pts, .. } | Object::Pipe { pts, .. } => pts,
        }
    }

    /// Length and width of a plate, length of a pipe. `None` if the points do not span the shape.
    pub fn size(&self) -> Option<(f64, f64)> {
        let p: Vec<Vector3<f64>> = self.points().iter().map(|p| Vector3::from(*p)).collect();
        let u = p.get(1)? - p[0];
        let length = u.norm();
        if length < 1e-2 {
            return None;
        }
        match self {
            Object::Pipe { .. } => Some((length, 0.0)),
            Object::Plate { .. } => {
                let w = p.get(2)? - p[0];
                let width = (w - u * (w.dot(&u) / (length * length))).norm();
                (width > 1e-2).then_some((length, width))
            }
        }
    }

    pub fn summary(&self) -> String {
        let Some((l, w)) = self.size() else { return format!("{} (points do not form a shape)", self.name()) };
        match self {
            Object::Plate { name, thickness, .. } => format!("{name}   {l:.1} × {w:.1} × {thickness} in"),
            Object::Pipe { name, outer, inner, .. } if *inner > 0.0 => {
                format!("{name}   OD {outer} / ID {inner} × {l:.1} in")
            }
            Object::Pipe { name, outer, .. } => format!("{name}   ⌀ {outer} × {l:.1} in"),
        }
    }

    /// Where to put the name tag, base frame.
    pub fn center(&self) -> Vector3<f64> {
        let pts = self.points();
        let sum: Vector3<f64> = pts.iter().map(|p| world_to_base(*p)).sum();
        sum / pts.len().max(1) as f64
    }
}

/// One XYZ point per line: bare numbers, `1. 59 51 -28`, or the labelled `X +59.0  Y +51.1  Z -28.2` form.
pub fn parse_points(text: &str) -> Result<Vec<[f64; 3]>, String> {
    let mut out = Vec::new();
    for line in text.lines().map(str::trim).filter(|l| !l.is_empty()) {
        let clean = line.replace('−', "-");
        // Labelled: take what follows X, so numbering and names in front do not matter.
        let labelled = clean.to_uppercase().find('X').map(|i| &clean[i..]).filter(|r| {
            let r = r.to_uppercase();
            r.contains('Y') && r.contains('Z')
        });
        let mut n: Vec<f64> = labelled
            .unwrap_or(&clean)
            .split(|c: char| !(c.is_ascii_digit() || "+-.".contains(c)))
            .filter_map(|s| s.trim_end_matches('.').parse().ok())
            .collect();
        let numbered =
            clean.split_once(['.', ')']).is_some_and(|(a, b)| a.parse::<u32>().is_ok() && b.starts_with(' '));
        if n.len() == 4 && numbered {
            n.remove(0);
        }
        out.push(n.try_into().map_err(|_| format!("Could not read a point from: {line}"))?);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_every_point_format() {
        let want = vec![[59.0, 51.1, -28.2]];
        for t in ["59 51.1 -28.2", "1. 59 51.1 -28.2", "2) 59, 51.1, −28.2", "1. Point 1: X +59.0  Y +51.1  Z -28.2 in"]
        {
            assert_eq!(parse_points(t).as_ref(), Ok(&want), "{t}");
        }
        assert!(parse_points("1 2").is_err());
        assert!(parse_points("1 2 3 4").is_err());
    }

    #[test]
    fn reads_the_python_apps_objects() {
        let o: Vec<Object> = serde_json::from_str(
            r#"[{"type":"plate","name":"Plate 1","pts":[[57.2,51.1,-26.3],[57.2,-52.1,-26.3],[-20.0,-46.3,-26.3]],"t":0.5},
                {"type":"pipe","name":"P","pts":[[0,0,0],[0,0,10]],"d":4.0,"id":3.0}]"#,
        )
        .unwrap();
        let (l, w) = o[0].size().unwrap();
        assert!((l - 103.2).abs() < 1e-6 && (w - 77.2).abs() < 1e-6);
        assert_eq!(o[1].size(), Some((10.0, 0.0)));
    }
}
