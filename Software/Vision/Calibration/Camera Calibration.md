# Camera Calibration

Camera calibration estimates how a 3D point becomes a pixel. It lets [[Monocular SLAM]] convert a tracked pixel into a viewing ray and lets a stereo rig recover metric depth from a measured baseline. **Knowing the focal length in pixels does not tell you how far a single camera moved.**

---

## Which calibration are you solving?

| Quantity | Observations needed | Output | Mistake it prevents |
|---|---|---|---|
| Intrinsics | Known target geometry from varied viewpoints | Focal lengths and principal point in pixels | Back-projecting the wrong ray |
| Lens distortion | Corners across the frame, especially near the edges | Coefficients for a specified projection model | Systematic edge errors that look like bad tracks |
| Stereo extrinsics | Corresponding observations from both rigidly mounted cameras | Rotation and translation from one camera to the other | Wrong epipolar lines or depth scale |
| Camera-to-robot / hand–eye | Target observations paired with robot poses through varied rotations | Fixed transform between camera and robot link | Correct camera geometry placed in the wrong robot frame |
| Camera–IMU timing | Synchronized or timestamped measurements during varied motion | Time offset alongside spatial alignment | Good static calibration but poor tracking during turns |

For an ideal [[Pinhole Camera Model]], $u=f_x X/Z+c_x$ and $v=f_y Y/Z+c_y$ in camera coordinates. Real lenses bend the rays. OpenCV's common five-coefficient model uses radial $k_1,k_2,k_3$ and tangential $p_1,p_2$ terms; the stored ordering is `(k1, k2, p1, p2, k3)`. A fisheye model has a different projection and parameterization: do not copy coefficients between models because the vectors have similar lengths.

---

## Calibrate a camera at its operating settings

1. **Measure a flat target.** A checkerboard with 10 × 7 squares has **9 × 6 inner corners**. For measured 25 mm squares, enter planar object points `(0,0,0)`, `(25,0,0)`, `(50,0,0)`, … in millimeters. A scale error here propagates into fitted translations; it need not make the fit look bad in pixels.
2. **Collect independent views.** Lock focus, zoom, stabilization/cropping mode, and resolution to the intended configuration. Vary board tilt about both axes, distance, and location in the image; include sharp corners near all four frame edges. A hundred front-facing frames in the center give little new information.
3. **Fit.** Detect inner corners (for example `cv.findChessboardCornersSB`), pair them with ordered object points, then use `cv.calibrateCamera` for the pinhole/distortion model. The per-view `rvec` and `tvec` map **board coordinates into camera coordinates**. They are not the fixed camera-to-robot transform.
4. **Validate on withheld board poses.** Keep intrinsics and distortion fixed. Estimate only the board pose for each unseen view (`cv.solvePnP`), project the corners (`cv.projectPoints`), and examine residual vectors in pixels. Plot by image position and by view. A small overall RMS can hide a consistent outward error at every edge or one badly blurred frame.
5. **Record the operating contract.** Save image width/height, lens model, coefficient ordering, matrix, units, transform direction, and held-out residuals. Cropping 100 px from the left shifts $c_x$ by −100 px; do not use the full-frame matrix unchanged on that crop. Use the intrinsics appropriate to the *output* of rectification or resizing. Don't undistort already rectified points again.

---

## Stereo: validate a physical distance too

Estimate the rigid left-to-right transform from paired views of the same target. If the target moves, captures must refer to the same pose. Use `stereoRectify` and remap the images; for a horizontally rectified rig, corresponding corners should land on nearly the same **row**. Inspect vertical mismatch across the frame, not just at the center.

For equal rectified principal points, a baseline of 100 mm, focal length of 800 px, and disparity of 40 px imply $Z=800\times100/40=2000$ mm along the optical axis. Compare against an independently placed target at a known depth. If all depths are off by almost the same factor, check board units and baseline before tuning the matcher. If errors grow rapidly with range, inspect disparity uncertainty; [[Depth Estimation]] works through that calculation.

---

## References and tools

- [OpenCV calibration walkthrough](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html) and [calibration, stereo, and hand–eye APIs](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html).
- [Kalibr](https://github.com/ethz-asl/kalibr) — multi-camera and camera–IMU spatial/temporal calibration.
- [[Epipolar Geometry]], [[Triangulation]], [[SfM]] — downstream geometry that depends on the calibration convention.
- https://www.spectacularai.com/
	- https://github.com/SpectacularAI
	- https://github.com/SpectacularAI/calibration-scripts
	- https://spectacularai.github.io/docs/sdk/tools/calibration.html
	- https://x.com/oseiskar