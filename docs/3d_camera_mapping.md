# 3D Camera Mapping and Object Identification

## Overview

Yes, the calibrated cameras can be mapped onto 3D space and used to identify objects. The infrastructure already exists in the codebase, but a few pieces need to be connected.

## Current Capabilities

### Camera Calibration
- **Front camera**: Calibrated via spike-tip clicks (minimum 4 tips)
- **Side camera**: Can be calibrated separately or share calibration with front
- **Plate survey**: Captures images from multiple positions to map the baseplate corners

### Projection & Ray Casting
The existing code has:
1. **`Fit::project(p: V3, aspect: f64)`** - Projects a world point to image coordinates (0..1)
2. **`Fit::view(aspect, w, h)`** - Creates a `View` for pixel-level projection
3. **`model::View::project(p: &V3)`** - World point to pixel coordinates
4. **`model::View::ray(x, y)`** - Pixel coordinates to world ray (origin + direction)

This means you can:
- Take a 2D image point and get the 3D line of sight from the camera
- Project known 3D points onto the camera image

### Object Detection
The app already has:
1. **`ai::detect_spike_tips()`** - Uses local Ollama vision models to identify spike tips in calibration images
2. **`objects::Object`** - Can represent objects with position, size, and type
3. **Pose suggestions from AI** - The model can suggest robot poses based on mapped objects

## How to Map Cameras to 3D Space

### Approach 1: Multi-Camera Triangulation
With both cameras calibrated:

1. **Detect object in both images** (using vision model or manual clicks)
2. **Cast rays from each camera** through the detected pixel → get two 3D lines
3. **Find intersection point** of the two rays → that's the object's 3D position
4. **Add to scene** as a mapped object

The code already has `camera::two_cameras_check()` which compares spike-tip positions between cameras - this is essentially triangulation logic.

### Approach 2: Single Camera + Known Plane
If you know objects are on the baseplate (Z=0 plane):

1. **Calibrate camera** (already done)
2. **Detect object in image** → get pixel coordinates
3. **Cast ray** from camera through pixel
4. **Intersect with Z=0 plane** → get X,Y position
5. **Add to scene** as a mapped object

### Approach 3: Plate Survey + Object Detection
The plate survey already captures images from multiple positions and maps the baseplate corners. You could:

1. **Use plate survey calibration** to establish camera pose relative to baseplate
2. **Detect objects in each survey image** 
3. **Combine detections across views** to get more accurate 3D positions
4. **Build a 3D map** of the workspace

## Implementation Steps

### Phase 1: Basic Object Mapping
- Add UI button "Map Objects from Current View"
- Use existing vision model or manual clicks to identify object locations
- Cast rays and intersect with Z=0 plane (or use triangulation if both cameras available)
- Add detected objects to `state.objects`

### Phase 2: Multi-View Fusion
- Capture images from multiple camera positions
- Detect same objects in each view
- Triangulate or average positions for better accuracy
- Build persistent 3D object map

### Phase 3: Object Recognition
- Use vision model with prompts like "What objects do you see?"
- Match detected objects against known types (workpiece, fixture, etc.)
- Update object properties (size, shape, type)

## Example Code Pattern

```rust
// From a camera view with known calibration
let fit = state.front_camera.fit()?;
let view = fit.view(aspect, width, height);

// User clicks on object in image at pixel (px, py)
let (origin, direction) = view.ray(px as f32, py as f32);

// Intersect with Z=0 plane (assuming object is on baseplate)
let t = -origin.z / direction.z;  // ray hits Z=0 at parameter t
let world_pos = origin + direction * t;

// Add to scene
state.objects.push(Object {
    position: world_pos,
    size: [0.1, 0.1, 0.05],  // estimated or measured
    kind: ObjectKind::Workpiece,
});
```

## Challenges

1. **Depth ambiguity**: Single camera can't determine distance - need either:
   - Known plane (Z=0 assumption)
   - Multiple cameras for triangulation
   - Object size priors

2. **Object identification**: Vision models need training or prompting to recognize specific objects in your workspace

3. **Calibration accuracy**: 3D mapping quality depends on camera calibration precision

4. **Real-time performance**: Processing multiple images and running vision models may be slow

## Recommendations

**Start with Approach 2** (single camera + Z=0 plane):
- Simplest to implement
- Works well for baseplate objects
- Leverages existing plate survey infrastructure
- Can be enhanced later with multi-camera triangulation

**For object identification**:
- Use the existing Ollama integration
- Prompt: "Identify all objects on the work surface and describe their positions"
- Parse response to get object locations and types

## Existing Infrastructure You Can Reuse

- `camera::Fit` - calibrated camera model
- `model::View` - pixel-level projection/ray casting
- `ai::detect_spike_tips()` - vision model integration pattern
- `objects::Object` - 3D object representation
- Plate survey multi-view capture system
- Bridge snapshot infrastructure for remote camera access

The foundation is solid - you mainly need to wire up the detection → ray casting → 3D position pipeline.