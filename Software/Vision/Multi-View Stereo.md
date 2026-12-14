# Multi-View Stereo

**Multi-view stereo (MVS)** estimates dense scene geometry from overlapping images with known or previously estimated camera poses and intrinsics. [[SfM]] answers “Where were the cameras, and which sparse landmarks explain their matches?” MVS asks “Given those cameras, which surface depth explains this patch across views?” Both can be part of [[Photogrammetry]], but a successful sparse reconstruction is not a dense model.

---

## Follow one pixel through a reconstruction

Take a reference image of a textured casting and two neighboring views. A location in the reference image defines a **ray**, not a point. Each candidate depth places a 3D point somewhere on that ray. Transform that point into a neighboring camera and project it: a different depth predicts a different location for the same surface detail. A good candidate aligns a neighborhood in several images, not just a single pixel of the same color.

1. **Choose source views.** They need overlap, visible texture, and enough baseline to discriminate depths. The nearest frame in time may provide almost no parallax; the most distant one may see the opposite face.
2. **Evaluate hypotheses.** Plane sweeping tests sampled depth planes. PatchMatch-style MVS instead proposes depth and surface-normal hypotheses, propagates good ones to neighbors, and perturbs them. A locally slanted plane explains a tilted patch better than assuming every pixel lies on a front-facing wall. Photometric agreement supplies evidence, not certainty.
3. **Check in another direction.** Project the candidate into a second view and compare its predicted depth there with that view's depth estimate. Back-project to the reference to check pixel consistency. A point at a foreground rim can legitimately be occluded in one source; requiring every image to agree would discard good surfaces.
4. **Fuse, then mesh.** Transform accepted depth samples into one frame, combine consistent samples, and discard unsupported ones. The fused cloud is not a mesh. Meshing imposes connectivity; texturing colors faces. Inspect each intermediate artifact before tuning the next stage.

**Numerical example:** in a rectified pair with $f_x=800$ px and a known 0.10 m baseline, depths of 2 m and 4 m predict disparities of 40 px and 20 px. For a reference pixel at $u=320$, search around $u=280$ and $u=300$ in the right image, respectively. A distinctive scratch can distinguish them. A blank patch scores similarly at both locations, and a repeated pattern may give both high scores. A third view helps only if it contributes independent evidence. General MVS uses the full camera transformations, not a horizontal shift.

---

## Choose the output you actually need

| Technique | Input geometry | Typical output | Main limitation |
|---|---|---|---|
| Sparse [[Triangulation]] | Matched features and poses | One 3D point per accepted track | No depth between tracks |
| Rectified stereo block matching / SGM | Calibrated stereo pair | Disparity map in one view | Texture, occlusion, baseline |
| Plane-sweep stereo | Posed overlapping views | Per-pixel cost across depth hypotheses | Depth discretization and cost-volume memory |
| PatchMatch-style MVS | Posed overlapping views | Per-view depths and normals | Ambiguity, initialization, view selection |
| Depth-map fusion | Multiple depth maps and transforms | Consistent 3D samples | Cannot recover surfaces no camera observed |
| Surface reconstruction | Fused samples, often oriented normals | Connected mesh | Smoothing or filling can invent geometry |

---

## Inspect a COLMAP result

- **Poses or sparse tracks wrong?** Fix the sparse model, [[Camera Calibration]], or disconnected image sets first. Dense matching assumes camera geometry is usable; a systematic pose error shifts the search away from the correct patches.
- **Sparse model good but depth maps have holes?** Inspect views of the actual patch: blur, specular reflection, repeated textures, geometry seen only at grazing angles, or occlusion are more informative than the total number of cameras.
- **Depth looks plausible in individual views but fused cloud is thin?** Check cross-view consistency, depth conventions, units, and the number of views supporting the surface. Relaxing every consistency threshold can turn holes into floating outliers rather than recovering the part.
- **Mesh smooth where the cloud is empty?** Treat the region as interpolated, not measured. Validate a known cross-section or dimension on the cloud as well as on the mesh.

COLMAP's dense workspace separates undistorted images/cameras, stereo depth and normal maps, `fused.ply`, and optional meshes. A monocular SfM model reconstructed at arbitrary scale yields MVS depths in those same arbitrary units. Running fusion does not convert them into meters.

---

## Related notes and references

- [[Depth Estimation]] — disparity, optical-axis depth, and distance along a ray are different quantities.
- [[SfM]], [[Photogrammetry]], [[Epipolar Geometry]] — camera estimation, capture practice, and inter-view constraints.
- [Schönberger et al., Pixelwise View Selection for Unstructured Multi-View Stereo](https://link.springer.com/chapter/10.1007/978-3-319-46487-9_31).
- [COLMAP tutorial: Multi-View Stereo](https://colmap.github.io/tutorial.html#multi-view-stereo) and [dense workspace format](https://colmap.github.io/format.html#dense-reconstruction).
