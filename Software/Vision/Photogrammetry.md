# Photogrammetry

Photogrammetry uses overlapping photographs to **measure** the geometry of a scene. A textured mesh is one possible deliverable; a distance between surveyed points, an orthophoto, or a scaled sparse point cloud may be enough. The first question is not “Which mesher?” but “Which measurement must the result support, and what independent observation will check it?”

---

## Worked capture: a stationary pump housing

**Goal:** reconstruct the exterior and measure the distance between two flange centers. A convincing rendering is not enough. Put a measured scale bar beside the part and reserve a *different* known dimension as a check. Keep the part, bar, and any background used for matching fixed relative to one another.

1. **Capture overlapping rings.** Walk around the stationary part at mid-height, then repeat from a higher or lower angle to see recesses. Move the camera center between shots. From one spot, panning produces a panorama, not triangulation. Avoid blur; keep focus/zoom fixed if sharing calibration. Aim for each important patch to be visible and textured in at least three views.
2. **Recover a sparse model.** [[SfM]] finds repeatable tracks, registers cameras, and optimizes sparse landmarks. Inspect camera centers: do they surround the part, or do several cluster in an impossible position? A good-looking sparse cloud of the background says little about the flange.
3. **Establish scale.** If the bar measures 200 mm and its endpoints are 0.8 reconstruction units apart, the scale is **250 mm/unit**. A second length of 0.48 units predicts 120 mm. If an independent caliper reading is 123 mm, the signed error is −3 mm (about −2.4%). This is an illustrative calculation, not a measured scan. One length fixes scale, not geographic position, orientation, or spatially varying distortion.
4. **Reconstruct surfaces only if needed.** [[Multi-View Stereo]] estimates per-view depths and fuses consistent observations. Mesh the dense cloud for surface work; texture it for appearance. Mark unseen undersides as unknown rather than measuring a surface invented by hole filling.
5. **Validate the deliverable.** Report which images registered, units and coordinate frame, check-length errors, poorly observed regions, and how each flange center was estimated. Repeat the measurement from another capture if the tolerance matters. Fitting scale using the check length and then reporting its residual would not validate anything.

---

## Which artifact answers which question?

| Artifact | What it contains | What it does **not** prove |
|---|---|---|
| Verified feature tracks | Observations believed to be the same physical point | Metric depth or complete surface coverage |
| Sparse SfM model | Camera poses, camera models, triangulated landmarks | Smooth walls have been reconstructed |
| Fused dense cloud | Surface samples supported by selected views | Watertight topology or correct units |
| Mesh | Connected faces inferred from samples | Every face was directly observed |
| Texture atlas | Image colors projected onto faces | Fine color detail is real geometric relief |
| Scaled/georeferenced model | Reconstruction tied to lengths or control coordinates | Independent accuracy without withheld checks |

In the [COLMAP tutorial](https://colmap.github.io/tutorial.html), look at `sparse/0/` before looking at `dense/0/fused.ply`. The sparse directory contains registered images, cameras, and landmarks; multiple sparse components are not automatically in the same frame. A later meshing stage cannot repair incorrect camera registration. [[NeRF]] optimizes novel-view appearance; plausible views are not a substitute for checking a dimension.

---

## Capture failures worth recognizing

- **Turntable and fixed background:** the object and background obey different motions. With a stationary camera, background features may dominate and imply no useful camera travel relative to the scene. Mask the background consistently, or move the camera around a fixed object.
- **Glossy metal, glass, water:** highlights and transmitted background details move with viewpoint. Sharp-looking photographs can therefore be bad evidence for a fixed 3D point. Use diffuse lighting or permitted removable texture; document any tolerated surface preparation.
- **Identical holes, bolts, or windows:** descriptors can match the wrong repetition consistently. Add distinctive landmarks around the part, inspect tracks across several views, and retain oblique views to disambiguate the pattern.
- **A disconnected component:** more nearly identical frames do not bridge it. Capture intermediate viewpoints that see distinctive features on *both* sides of the gap.
- **Tiny fit residual but wrong dimensions:** check the scale-bar units, endpoint selection, lens model, and distribution of controls. A low pixel residual measures consistency with the camera model, not absolute accuracy in millimeters.

---

## Related notes and references

- [[Camera Calibration]], [[Pinhole Camera Model]], [[Triangulation]] — converting image observations to viewing rays and points.
- [[Bundle Adjustment]] — refining cameras and sparse structure together; [[Monocular SLAM]] — maintaining a map and trajectory online rather than optimizing a photo collection for a deliverable.
- [COLMAP: capture, sparse reconstruction, dense fusion and meshing](https://colmap.github.io/tutorial.html).
- [COLMAP: model alignment and geo-registration](https://colmap.github.io/faq.html#geo-registration) and [camera model selection](https://colmap.github.io/cameras.html).
