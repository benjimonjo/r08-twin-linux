# R08 calibration data

Data for calibrating the stream's cameras against the R08 robot (FANUC R-2000iA/200F).
Collected 2026-12-17 from R08 Twin.

## What is here

| Path | Contents |
|---|---|
| `camera-specs.json` | Sensor, lens, zoom and field of view, plus base, flange and frame measurements |
| `camera-settings.json` | The cameras as set up in the app: current fit, lens, hand-marked base and plate, view thumbnails, overlay regions |
| `pictures/` | 5 original picture sets, each with the robot's joints for every picture |
| `camera-2-drawn-only/` | Camera 2 pictures with the model drawn on them. Not originals; see below |
| `results/` | Earlier fits from the calibration bench (2026-12-14) and from the old Python app |
| `limit-logs/` | Where the robot refused a move or went past the modelled limits |

The robot's kinematics, meshes and RoboDK model are in the repository's `robot_files`, the decals and covers in
`assets/robot`, and the calibration code in `src/camera.rs`, `src/camera/plate.rs` and `examples/calibration.rs`.

## Picture sets

| Set | Pictures |
|---|---|
| `1796951946-Camera-1` | 11 |
| `1796958195-Camera-1` | 13 |
| `1796966681-Camera-1` | 10 |
| `1796970123-Camera-1` | 14 |
| `1797429122-Camera-1` | 7 |

Folder names start with the Unix time. Pictures are 640 x 360 PNG. `picture-N.png` goes with entry N of each list in
`pictures.json`:

- `joints`: J1 to J6 in radians, in the convention of `robot_files/robot.json`
- `tips`: spike tip as the panel reads it, WORLD inches
- `fov`: vertical field of view in degrees
- `excluded`: stream overlay areas to ignore, in picture pixels (not recorded in the two oldest sets)

## Reading a fit

- `turn`: rotation from the base frame to the camera frame (x right, y down, z ahead), as axis times angle in radians
- `at`: camera position in the base frame, metres
- `focal`: focal length for a picture 1000 units high
- `arm`: share of the model's arm points that land on yellow paint
- `base` and `plate` marks: fractions of the picture's width and height

The fits in `results/old-python-app.json` use OpenCV's convention instead (`camera_matrix`, `rvec`, `tvec`).

## Known gaps

- **Camera 2 has no original pictures and no current fit.** The app keeps only the 5 newest sets, so its one set
  (`1796949157-Camera-2`) was deleted. The drawn-on copies show the panel's position and angle readout, but their
  joint values were not kept. `results/bench-last.json` has an earlier Camera 2 fit. Camera 2 needs a new calibration.
- Camera 1's hand-marked base and plate belong to the view in their own thumbnails. Check that the view matches
  before using them with a picture set.
- J5's limit of 120 degrees either side is an interpretation of the controller's -30 to 210.

## Using it with R08 Twin

From the app's source folder:

    cargo run --release --example calibration -- <this folder>/pictures/<set>
