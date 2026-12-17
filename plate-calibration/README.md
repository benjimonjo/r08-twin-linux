# R08 plate calibration

Finds Camera 1 from the steel plate the robot stands on. Survey the plate once; after that, every time the camera is
re-aimed, two rough clicks on the plate's far corners are enough.

## Fix this in the app first

**The stream is a 4:3 picture stretched to 16:9.** The app assumes square pixels, so no camera can fit: its saved fits
put the flange 22-59 px from where it is (640 x 360), although their "arm" scores were 71-85 %.

- Arm geometry: freeing the pixel shape gives 0.750 and drops the misfit from 10.4 to 1.9 px. Nothing else does.
- Background only, no robot involved: 0.765 +/- 0.016.

In the app, pass **4/3** as `aspect` to the `camera.rs` and `flange.rs` functions instead of width / height, including
the `"aspect"` written to `pictures.json`. `Fit::view()` (the 3D overlay) needs the same 4:3 shape, then stretched to the
window. Also use `bend` = -0.183 at zoom 1; it was 0. Old fits must be redone. I could not build the app from the zip, so
this change is untested there.

## The surveyed plate (base frame: metres, z = 0 on the plate)

| | |
|---|---|
| Far edge | x = -0.283, behind the J1 axis |
| Left / right edge, as Camera 1 sees them | y = -1.333 / +1.306 (2.64 m wide) |
| Turned against the base | -1.3 degrees |
| Near edge | under gravel, not used. One corner seen in the snow set puts it about 1.9 m from the far edge |
| Camera 1 | x 4.738, y 0.326, z 1.753; 37.1 degrees high; the same place in all 5 sets, only turned |

Leaving out any one set moved the plate by up to 1.5 cm and the camera by up to 4 cm.
**Check with a tape measure:** plate width 2.64 m. It is the quickest independent test of all this.

## The scheme

1. **Survey, once:** `python3 survey.py <data folder>` writes `plate.json`. Needs several sets with the arm in varied
   poses. Repeat if the camera is moved or zoomed, or the plate or robot is moved.
2. **Re-aim, every time:**

       python3 calibrate.py plate.json <set folder> --corners x,y x,y --robot <data folder>/robot --draw check.png

   Corners: far left, then far right, in a 640 x 360 picture, within about 6 px. `app_fit` is the result in the app's terms.
3. **Accept only if** the plate is within 0.5 px *and* the arm outline within 2.6 px. The tool applies both.

The arm check matters: the plate alone cannot notice a moved or zoomed camera. Using single pictures without joints
skips it, and the tool says so.

For good data: keep the far corners and side edges clear of objects, snow and the Votes box; use 6 or more arm poses.

## Tests

`python3 test_leave_one_out.py <data folder>`: survey without a set, then calibrate it from the plate only.

| Set left out | Flange, against the full survey | Old fit |
|---|---|---|
| 1796951946 | 1.3-1.7 px | 59 px |
| 1796958195 | 1.5-1.6 px | 27 px |
| 1796970123 | 0.9-1.1 px | 22 px |
| 1797429122 (snow) | 0.7-1.6 px | none |

5 tries each with clicks up to 6 px off per axis. 1796966681 holds the starting points, so it was not left out.
The selection rule and both limits were chosen on these same 5 sets; expect to adjust them on new ones.

Camera moved 10 or 30 cm, or zoomed 3 or 10 %: 34 of 35 cases refused. Missed: 10 cm towards/away in the snow set.

## Not covered

- **Camera 2:** no original pictures, so no calibration. Its old fit has the same stretch error. Take a new set with
  joints; it needs its own survey, with its own zoom, and the plate's edges visible to it.
- Zoom other than 1.

Scripts stop at 3 GB of memory rather than taking the desktop down.
