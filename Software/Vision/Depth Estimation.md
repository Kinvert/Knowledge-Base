# 🧠 Depth Estimation

**Depth Estimation** is a fundamental task in computer vision that involves determining the distance of objects from a viewpoint, typically from images or video streams. It's crucial for 3D scene understanding in applications such as robotics, autonomous vehicles, augmented reality, and medical imaging.

---

## 🧰 What Is Depth Estimation?

A depth estimate assigns geometry to an image observation. A **sparse** result gives depths only at tracked features; a **dense** result estimates depth across much of the image. Check what the values represent before using them: optical-axis depth $Z$, distance along the viewing ray, disparity in pixels, and relative inverse depth are not interchangeable.

---

## 🎯 Use Cases

- [[SLAM]] and navigation for robotics
- 3D reconstruction
- Object tracking and recognition
- Augmented and mixed reality (AR/MR)
- Driver assistance systems
- Gesture recognition
- Medical imaging (e.g. endoscopy)

---

## 📚 Methods of Depth Estimation

### 🔹 Passive Methods

| Method                 | Description |
|------------------------|-------------|
| **Single-image prediction** | Uses learned or imposed scene priors. Some models predict metric depth for a particular domain; a relative-depth map alone is not a tape measure. |
| **Stereo vision** | Uses corresponding pixels and a calibrated baseline to triangulate metric depth where matches are reliable. |
| **Depth from motion** | One moving camera sees a static scene from different centers. With known poses, triangulate; when both structure and poses are unknown, estimate them together with [[SfM]]. |
| **Depth from Defocus** | Infers depth based on image blur across focus changes |

### 🔹 Active Methods

| Method                 | Description |
|------------------------|-------------|
| **Time-of-Flight (ToF)** | Measures the time light takes to reflect from objects |
| **Structured Light**     | Projects patterns and analyzes their deformation to infer depth |
| **LiDAR**                | Emits laser pulses to measure distances directly |

---

## 🔬 Single-image prediction vs a stereo pair

| Feature                   | Monocular                         | Binocular                          |
|---------------------------|-----------------------------------|------------------------------------|
| Input                     | Single image                      | Stereo image pair                  |
| Depth Accuracy            | Lower, relies on priors           | Higher, geometric triangulation    |
| Complexity                | Lower hardware, higher computation| Additional camera calibration       |
| Suitable For              | Mobile AR, image processing       | Robotics, driver assistance        |

“Monocular” means **one camera**, not necessarily one frame. [[Monocular SLAM]] and monocular video reconstruction exploit observations over time; a single-frame depth network cannot measure motion parallax from that frame.

---

## From pixels to a 3D point

Suppose a calibrated camera translates sideways without rotating. The two images have parallel optical axes, equal focal length $f_x$ in pixels, and equal principal points. A static feature shifts horizontally by disparity $d=u_1-u_2$. If the camera moved a **known** distance $B$, its optical-axis depth is $Z=f_x B/d$. In arbitrary camera motion, undistort the observations and use the full camera poses for [[Triangulation]] rather than substituting raw pixel motion for $d$.

For $f_x=800$ px and $B=0.10$ m, a 40 px disparity means 2 m. An 8 px disparity means 10 m. With 0.5 px disparity uncertainty alone, first-order depth uncertainty grows from about **0.025 m** to **0.625 m**: $\sigma_Z \approx f_x B\,\sigma_d/d^2$. Reporting both depths to the nearest centimeter would hide that difference.

- **Unknown camera travel:** doubling both camera translation and scene depths leaves the projected positions unchanged. Intrinsics convert pixels to rays, not meters. A measured baseline or independent known scene length fixes scale.
- **Pan in place:** pixels may sweep across the frame while the camera center never translates. The rays have no triangulation baseline; accurate feature matching cannot fix this.
- **From points to surfaces:** [[Multi-View Stereo]] uses posed neighboring images to estimate depth over textured regions. Check consistency and occlusions before fusing; a missing depth is not a surface at zero distance.

---

## ⚙️ Algorithms and Frameworks

| Name                  | Category        | Notes |
|-----------------------|-----------------|-------|
| **MiDaS**             | Deep Learning   | High-quality monocular depth estimation |
| **DPT (Dense Prediction Transformer)** | Deep Learning | Monocular depth using transformers |
| **Semi-Global Matching (SGM)** | Stereo Matching | Common in stereo pipelines like OpenCV |
| **COLMAP**            | SfM / MVS       | Photogrammetry pipeline |
| **OpenCV**            | Stereo Block Matching, SGBM | Classical stereo algorithms |
| **PyTorch3D**         | 3D estimation   | Supports differentiable rendering and depth |

---

## 🛠️ Tools & Libraries

- [[OpenCV]]
- [[PCL]] (Point Cloud Library)
- [[Open3D]]
- [[ROS2]] (Robot Operating System)
- [MiDaS](https://github.com/intel-isl/MiDaS)
- [COLMAP](https://colmap.github.io/)
- [TartanAir](https://theairlab.org/tartanair-dataset/) (for datasets)

---

## 🔄 Output Format

- **Depth map**: numeric array with a defined unit, coordinate convention, and invalid-value mask. A grayscale or color rendering may be normalized for display and cannot necessarily be converted back to depth.
- **Point Cloud**: Set of 3D coordinates derived from depth
- **Mesh**: 3D triangulated surface generated from depth data

---

## 📊 Comparison Table

| Method               | Hardware Needed    | Accuracy     | Suitable For         | Real-Time? |
|----------------------|--------------------|--------------|----------------------|------------|
| Monocular (MiDaS)    | Camera only        | Medium       | AR, offline analysis | ✅ With GPU |
| Stereo (SGM)         | Two cameras        | High         | Robotics, ADAS       | ✅          |
| LiDAR                | LiDAR sensor       | Very High    | ADAS, mapping        | ✅          |
| Structured Light     | IR projector + cam | High         | Face ID, industrial  | ⚠️ Depends |
| Time-of-Flight       | Specialized sensor | Medium–High  | Mobile devices       | ✅          |

---

## ✅ Strengths

- Enables 3D understanding from 2D images
- Crucial for autonomous navigation and perception
- Can be done with or without active sensors
- Wide variety of approaches

---

## ❌ Limitations

- Monocular estimation is less accurate and ambiguous
- Stereo requires calibration and good lighting
- Active methods need specialized (and sometimes expensive) hardware
- Performance varies by scene texture and motion

---

## 🔗 Related Notes

- [[Monocular SLAM]]
- [[Binocular SLAM]]
- [[OpenCV]]
- [[PCL]]
- [[Open3D]]
- [[Point Cloud]]
- [[Camera Calibration]]
- [[ROS2]]
- [[SLAM]]

---
