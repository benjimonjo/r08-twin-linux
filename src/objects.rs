//! Plates and pipes the user mapped with the tool tip. Coordinates are panel inches.
use crate::kinematics::world_to_base;
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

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
    pub fn name_mut(&mut self) -> &mut String {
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

    /// Height of the top at X, Y, if the object is there or at most `margin` beside it. Panel inches.
    pub fn top_at(&self, x: f64, y: f64, margin: f64) -> Option<f64> {
        self.size()?;
        let p: Vec<Vector3<f64>> = self.points().iter().map(|p| Vector3::from(*p)).collect();
        let (u, d) = (p[1] - p[0], Vector3::new(x - p[0].x, y - p[0].y, 0.0));
        match self {
            Object::Plate { .. } => {
                let w = p[2] - p[0];
                let w = w - u * (w.dot(&u) / u.norm_squared());
                // Seen from above: d = a·u + b·w
                let area = u.x * w.y - u.y * w.x;
                if area.abs() < 1e-3 {
                    return None; // stands upright
                }
                let (a, b) = ((d.x * w.y - d.y * w.x) / area, (u.x * d.y - u.y * d.x) / area);
                let inside = |t: f64, side: f64| t * side >= -margin && (t - 1.0) * side <= margin;
                (inside(a, u.norm()) && inside(b, w.norm())).then(|| p[0].z + a * u.z + b * w.z)
            }
            Object::Pipe { outer, .. } => {
                let flat = Vector3::new(u.x, u.y, 0.0);
                let t = if flat.norm() < 1e-3 { 0.0 } else { (d.dot(&flat) / flat.norm_squared()).clamp(0.0, 1.0) };
                ((d - flat * t).norm() <= outer / 2.0 + margin).then_some(p[0].z + t * u.z)
            }
        }
    }

    /// Description for the AI, in panel inches. `None` if the points do not span the shape.
    pub fn describe(&self) -> Option<Value> {
        let (length, width) = self.size()?;
        let p: Vec<Vector3<f64>> = self.points().iter().map(|p| Vector3::from(*p)).collect();
        let round = |v: f64| (v * 10.0).round() / 10.0;
        let at = |v: Vector3<f64>| json!([round(v.x), round(v.y), round(v.z)]);
        let u = p[1] - p[0];
        let y = p.iter().map(|p| p.y).sum::<f64>() / p.len() as f64;
        let side = if y > 6.0 {
            "left"
        } else if y < -6.0 {
            "right"
        } else {
            "middle"
        };
        Some(match self {
            Object::Plate { name, thickness, .. } => {
                let w = p[2] - p[0];
                let w = w - u * (w.dot(&u) / u.norm_squared());
                json!({
                    "name": name, "type": "plate", "side_of_robot": side, "length": round(length), "width": round(width), "thickness": thickness,
                    "top_corners": [at(p[0]), at(p[0] + u), at(p[0] + u + w), at(p[0] + w)],
                    "top_center": at(p[0] + (u + w) / 2.0),
                })
            }
            Object::Pipe { name, outer, inner, .. } => json!({
                "name": name, "type": "pipe", "side_of_robot": side, "length": round(length), "outer_diameter": outer, "inner_diameter": inner,
                "top_line_ends": [at(p[0]), at(p[1])], "top_center": at(p[0] + u / 2.0),
            }),
        })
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

    #[test]
    fn describes_objects_for_the_ai() {
        // The third point only says how wide the plate is, so the corners are still at right angles.
        let pts = vec![[50.0, 10.0, -20.0], [60.0, 10.0, -20.0], [53.0, 14.0, -20.0]];
        let d = Object::Plate { name: "Table".into(), pts, thickness: 0.5 }.describe().unwrap();
        assert_eq!(d["name"], "Table");
        assert_eq!(d["top_center"], json!([55.0, 12.0, -20.0]));
        assert_eq!(d["top_corners"][2], json!([60.0, 14.0, -20.0]));
        let pts = vec![[0.0, 0.0, 5.0], [0.0, 8.0, 5.0]];
        let d = Object::Pipe { name: "Pipe".into(), pts, outer: 4.0, inner: 0.0 }.describe().unwrap();
        assert_eq!(d["top_center"], json!([0.0, 4.0, 5.0]));
        assert!(Object::Plate { name: "x".into(), pts: vec![[0.0; 3]; 3], thickness: 1.0 }.describe().is_none());
    }

    #[test]
    fn knows_how_high_an_object_is() {
        // Rises by 2 in along X.
        let pts = vec![[50.0, 10.0, -20.0], [60.0, 10.0, -18.0], [50.0, 14.0, -20.0]];
        let plate = Object::Plate { name: "a".into(), pts, thickness: 0.5 };
        assert!((plate.top_at(55.0, 12.0, 1.0).unwrap() + 19.0).abs() < 1e-9);
        assert!(plate.top_at(55.0, 14.9, 1.0).is_some() && plate.top_at(55.0, 15.1, 1.0).is_none());
        assert!(plate.top_at(48.8, 12.0, 1.0).is_none());
        let pipe =
            Object::Pipe { name: "b".into(), pts: vec![[0.0, 0.0, 5.0], [0.0, 8.0, 5.0]], outer: 4.0, inner: 0.0 };
        assert_eq!((pipe.top_at(2.9, 4.0, 1.0), pipe.top_at(3.1, 4.0, 1.0)), (Some(5.0), None));
    }
}
