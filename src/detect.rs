//! Automatic object detection from camera frames.
use crate::model::Camera;
use image::{GrayImage, Luma};

/// A detected object in a camera frame.
#[derive(Debug, Clone)]
pub struct Detection {
    /// Center position in pixel coordinates.
    pub center: [f32; 2],
    /// Bounding box corners in pixel coordinates (top-left, top-right, bottom-right, bottom-left).
    pub bbox: [[f32; 2]; 4],
    /// Detected shape type.
    pub shape: Shape,
    /// Confidence score (0.0 to 1.0).
    pub confidence: f32,
}

/// Shape types that can be detected.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    /// Rectangular plate.
    Plate,
    /// Cylindrical pipe or rod.
    Pipe,
    /// Unknown shape.
    Unknown,
}

/// Detect objects in a camera frame.
pub fn detect_objects(img: &GrayImage, camera: &Camera) -> Vec<Detection> {
    let mut detections = Vec::new();

    // Simple thresholding to find bright objects against background
    let threshold = 128u8;
    let mut mask = GrayImage::new(img.width(), img.height());

    for (x, y, pixel) in img.enumerate_pixels() {
        if pixel[0] > threshold {
            mask.put_pixel(x, y, Luma([255u8]));
        }
    }

    // Find connected components (simple flood-fill approach)
    let mut visited = vec![false; (img.width() * img.height()) as usize];
    let width = img.width();
    let height = img.height();

    for y in 0..height {
        for x in 0..width {
            let idx = (y * width + x) as usize;
            if !visited[idx] && mask.get_pixel(x, y)[0] > 0 {
                // Found a region - analyze it
                if let Some(detection) = analyze_region(&mask, x, y, &mut visited, camera) {
                    detections.push(detection);
                }
            }
        }
    }

    detections
}

/// Analyze a connected region to determine shape.
fn analyze_region(
    mask: &GrayImage,
    start_x: u32,
    start_y: u32,
    visited: &mut Vec<bool>,
    _camera: &Camera,
) -> Option<Detection> {
    let width = mask.width();
    let height = mask.height();

    // Simple flood fill to collect all pixels in the region
    let mut region = Vec::new();
    let mut stack = vec![(start_x, start_y)];
    let mut min_x = u32::MAX;
    let mut max_x = 0;
    let mut min_y = u32::MAX;
    let mut max_y = 0;

    while let Some((x, y)) = stack.pop() {
        if x >= width || y >= height {
            continue;
        }

        let idx = (y * width + x) as usize;
        if visited[idx] || mask.get_pixel(x, y)[0] == 0 {
            continue;
        }

        visited[idx] = true;
        region.push((x, y));

        min_x = min_x.min(x);
        max_x = max_x.max(x);
        min_y = min_y.min(y);
        max_y = max_y.max(y);

        // Check 4-connected neighbors
        if x > 0 {
            stack.push((x - 1, y));
        }
        if x < width - 1 {
            stack.push((x + 1, y));
        }
        if y > 0 {
            stack.push((x, y - 1));
        }
        if y < height - 1 {
            stack.push((x, y + 1));
        }
    }

    // Filter out tiny regions (noise)
    if region.len() < 50 {
        return None;
    }

    let region_width = max_x - min_x + 1;
    let region_height = max_y - min_y + 1;
    let aspect_ratio = region_width as f32 / region_height as f32;

    // Classify shape based on aspect ratio and size
    let (shape, confidence) = if region.len() < 100 {
        (Shape::Unknown, 0.3)
    } else if aspect_ratio > 2.5 || aspect_ratio < 0.4 {
        // Long and thin - likely a pipe/rod
        (Shape::Pipe, 0.7)
    } else if aspect_ratio > 0.7 && aspect_ratio < 1.4 {
        // Roughly square or rectangular - likely a plate
        (Shape::Plate, 0.8)
    } else {
        (Shape::Unknown, 0.5)
    };

    let center_x = (min_x + max_x) as f32 / 2.0;
    let center_y = (min_y + max_y) as f32 / 2.0;

    Some(Detection {
        center: [center_x, center_y],
        bbox: [
            [min_x as f32, min_y as f32],
            [max_x as f32, min_y as f32],
            [max_x as f32, max_y as f32],
            [min_x as f32, max_y as f32],
        ],
        shape,
        confidence,
    })
}
