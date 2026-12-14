# Structure from Motion (SfM)

**Structure from Motion (SfM)** is a computer vision technique that reconstructs 3D structure from a series of 2D images taken from different viewpoints. It simultaneously estimates both the scene geometry and the camera motion, and is commonly used in robotics, photogrammetry, and 3D modeling.

---

## 📚 Overview

SfM estimates scene structure and camera motion together. Unlike online [[Monocular SLAM]], an offline photogrammetry pipeline can reorder images, revisit pair selection, and rerun a global optimization before producing a model.

SfM typically includes:
1. **Feature Detection & Matching** ([[SIFT]], [[ORB]], etc.)
2. **Camera Pose Estimation** ([[Pose Estimation]])
3. **Triangulation** of matched points into 3D
4. **Bundle Adjustment** for global optimization

---

## Incremental reconstruction: where each new camera comes from

Start with verified feature matches and a pair with useful baseline. Recover relative pose from calibrated bearings, retain the pose with points in front of both cameras, and triangulate initial tracks. A pair of nearly identical frames may have the most matches but the least useful depth.

For a third image, use **2D-to-3D** correspondences: enough of its keypoints must match landmarks already in the model to register it via PnP and robust estimation. Then triangulate new landmarks seen by registered cameras. Local and periodic global [[Bundle Adjustment]] refine poses and points jointly. If one image will not register, inspect its links to *registered landmarks* rather than just counting its detected keypoints.

This produces a **sparse reconstruction up to similarity** for calibrated photos without metric references. A scale bar or known baseline can fix scale. [[Multi-View Stereo]] consumes the registered views to estimate dense surfaces; [[Photogrammetry]] shows how to check dimensions independently. High image registration rate is not proof that a particular surface is measured accurately.

---

## 🧠 Core Concepts

- **Epipolar Geometry**: Relationship between image pairs used in camera pose recovery  
- **Triangulation**: Reconstructs 3D points from matching 2D points  
- **Camera Calibration**: Needed for accurate reconstructions  
- **Incremental or Global Approaches**: Add cameras one by one or optimize all at once  
- **Bundle Adjustment**: Minimizes reprojection error across all views  

---

## 🧰 Use Cases

- Offline 3D mapping and modeling  
- Aerial photogrammetry (e.g., drone surveys)  
- Archaeological and architectural reconstructions  
- Autonomous vehicle map building  
- Preprocessing for SLAM or 3D localization  

---

## ✅ Pros

- Produces camera poses and sparse landmarks; these can initialize dense reconstruction with multi-view stereo.
- Accurate camera motion and 3D structure estimation  
- Works with unordered image sets  
- Can operate without GPS or IMU  

---

## ❌ Cons

- Computationally expensive, especially with many images  
- Not suitable for real-time applications without adaptation  
- Requires good feature matches and sufficient parallax  
- Sensitive to lighting and texture variation  

---

## 📊 Comparison Chart: SfM vs Related Techniques

| Technique            | Input           | Real-Time | Output             | Use Case                  |
|----------------------|------------------|-----------|----------------------|----------------------------|
| Structure from Motion| Images           | No        | Sparse 3D + Camera Poses | Offline 3D modeling     |
| Visual SLAM          | Images (live)    | Yes       | Pose + Map (sparse)     | Real-time robotics        |
| Stereo Vision        | Calibrated pair  | Yes       | Dense 3D               | Depth estimation          |
| LiDAR Mapping        | 3D scans         | Yes       | Dense 3D Map           | Autonomous vehicles       |
| Photogrammetry | Overlapping photographs, optional control measurements | Usually offline | Measurements, scaled points, orthophotos, or textured surfaces | Surveying and modeling; often uses SfM and MVS |

---

## 🤖 In a Robotics Context

| Scenario                  | SfM Role                                      |
|---------------------------|-----------------------------------------------|
| UAV Reconnaissance        | Creates maps from aerial images               |
| Autonomous Ground Robots  | Used in map initialization                    |
| Visual Localization       | Builds reference maps from past journeys      |
| 3D Scene Reconstruction   | Builds reference geometry; validate against independent measurements before treating it as ground truth |
| Research & Simulation     | Useful for generating synthetic environments  |

---

## 🔧 Common Libraries & Tools

- `COLMAP` – State-of-the-art SfM tool with GUI and CLI  
- `OpenMVG` – Modular SfM pipeline with easy customization  
- `Theia` – C++ library focused on SfM research  
- `Meshroom` – Node-based photogrammetry GUI using AliceVision  
- `OpenCV` – Low-level primitives for feature extraction, triangulation, etc.  

---

## 🔧 Compatible Items

- [[Keypoint Matching]] – Core to finding image correspondences  
- [[Triangulation]] – Converts 2D matches into 3D structure  
- [[Pose Estimation]] – Estimates camera pose from correspondences  
- [[Bundle Adjustment]] – Optimizes full model  
- [[OpenCV]] – For custom low-level SfM pipelines  

---

## 🔗 Related Concepts

- [[Epipolar Geometry]] (Used to estimate relative camera pose)  
- [[Triangulation]] (Transforms matched 2D points to 3D)  
- [[Feature Descriptors]] (Required for keypoint matching)  
- [[Visual Odometry]] (Related real-time motion estimation)  
- [[SLAM]] (SfM often used for map building in SLAM)  

---

## 📚 Further Reading

- [COLMAP Documentation](https://colmap.github.io/)  
- [Structure from Motion Pipeline (CMU)](https://cmu-robotics.github.io/sfm/)  
- [Snavely et al., "Photo Tourism" (2006)](https://www.cs.cornell.edu/projects/phototourism/)  
- [OpenMVG Docs](https://openmvg.readthedocs.io/en/latest/)  
- [SfM on Wikipedia](https://en.wikipedia.org/wiki/Structure_from_motion)

---
