# 🧭 Monocular SLAM

**Monocular SLAM (Simultaneous Localization and Mapping)** is the process of estimating the trajectory of a moving camera and building a 3D map of the environment using a single camera. It is a cost-effective and compact approach often used in robotics, augmented reality, autonomous drones, and mobile devices.

---

## 🧠 Overview

- **Input**: A timestamped image stream from one camera; grayscale is sufficient for many systems.
- **Goal**: Estimate both the camera’s motion (localization) and the environment's structure (mapping).
- **Core Challenge**: Depth information is not directly available from a single frame, requiring triangulation across multiple frames and motion to infer depth.
- **Main Difference from Binocular SLAM**: Lacks direct depth data—relies heavily on motion parallax.

---

## 🏗️ How It Works

1. **Feature Detection**: Keypoints are extracted from frames (e.g., ORB, FAST, SIFT).
2. **Feature Matching**: Keypoints are tracked across frames.
3. **Motion Estimation**: From the keypoint matches, motion is estimated using epipolar geometry.
4. **Triangulation**: 3D points are inferred by observing keypoints from multiple camera poses.
5. **Map Building**: A sparse 3D map is constructed incrementally.
6. **Loop Closure**: Recognizes previously visited locations to correct drift.
7. **Optimization**: Bundle adjustment and pose graph optimization refine the trajectory and map.

---

## What the first three keyframes actually establish

**Frames A and B: initialize.** Undistort matched features using [[Camera Calibration]]. Estimate an essential matrix from calibrated correspondences with outlier rejection: $x_B^\top E x_A=0$, where $x$ is a normalized homogeneous image coordinate. Decompose $E$ into candidate rotations and translation directions; triangulate inliers and prefer the solution with points in front of both cameras (the **cheirality** check). This does not give a distance in meters. Choosing a translation of length one sets a convention for the entire initial map.

**Decide whether to wait.** A camera panning from a tripod can generate excellent matches explained by a rotation, but both views have the same camera center. There is no baseline for depth. Even with translation, a far point gives nearly parallel rays and a very uncertain triangulation. Compare a planar homography against the general epipolar model, inspect triangulation angles and spatial spread, and defer initialization if the geometry is ambiguous. Inlier count alone is insufficient.

**Frame C: use the map.** Match features to established 3D landmarks and estimate the camera pose with PnP and outlier rejection. The new pose is in the map's existing units. Insert a keyframe when it supplies useful baseline or new coverage; triangulate additional tracks and run local [[Bundle Adjustment]] on keyframe poses and points. Adding every frame costs time but does not create new viewing geometry when the camera barely moves.

**On returning to A:** place recognition proposes a loop; verify it geometrically before adding a constraint. Monocular systems may align sections with a similarity transform (rotation, translation, **and scale**) to correct scale drift. A verified loop can make the map internally consistent; it cannot tell whether the room was 4 m or 8 m wide. Anchor a known length or add a metric sensor for that. A camera–IMU system can recover metric scale under sufficiently informative motion; a stationary IMU is not a scale ruler for an arbitrary image sequence.

**Diagnosis:** if tracking recovers camera orientation but landmarks scatter far behind the scene, test a lateral move past nearby texture. If a repeat visit produces a jump between identical corridors, inspect the loop's verified landmark matches, not just its image-similarity score. For the numerical relation between parallax and depth error, see [[Depth Estimation]].

---

## 🔁 Monocular vs Binocular SLAM

| Feature                      | Monocular SLAM                      | Binocular (Stereo) SLAM               |
|-----------------------------|-------------------------------------|---------------------------------------|
| **Sensor Type**             | Single camera                        | Two synchronized cameras              |
| **Depth Perception**        | Indirect via motion triangulation   | Direct via stereo disparity           |
| **Scale Recovery**          | Up to scale (absolute scale ambiguous) | Absolute scale available            |
| **Hardware Cost**           | Lower                                | Higher                                |
| **Complexity**              | Lower hardware, higher algorithmic  | Higher hardware, lower algorithmic    |
| **Sensitivity to Motion**   | Requires sufficient camera motion   | Less reliant on motion                |
| **Initialization**          | More sensitive and difficult        | Easier with baseline depth info       |
| **Use Cases**               | AR/VR, small drones, mobile phones  | Autonomous driving, robotics          |

---

## 🧪 Common Monocular SLAM Algorithms

| Algorithm           | Description                                                  | Notes                               |
|---------------------|--------------------------------------------------------------|--------------------------------------|
| **Mono ORB-SLAM**   | Feature-based SLAM using ORB features                        | Popular, robust, loop closure        |
| **[[LSD-SLAM]]** | Direct, semi-dense SLAM | Uses intensity gradients; a uniformly blank wall is not good input |
| **[[DSO]] (Direct Sparse Odometry)** | Direct, sparse photometric optimization | Odometry in the original system, not a full loop-closing SLAM backend |
| **PTAM (Parallel Tracking and Mapping)** | Early academic SLAM system            | Influential, separate tracking/mapping |
| **TUM MonoVO** | Evaluation dataset, not a SLAM algorithm | Useful for testing direct monocular odometry |

---

## 🎓 Key Concepts & Terms

- **Epipolar Geometry**: The geometric relationship between two views of the same scene.
- **Scale Drift**: Accumulated error due to scale ambiguity in monocular systems.
- **Loop Closure**: Detecting re-visited places to correct trajectory.
- **Bundle Adjustment**: Non-linear optimization to refine camera poses and landmarks.
- **Keyframe Selection**: Choosing representative frames for mapping.

---

## ✅ Strengths of Monocular SLAM

- Simple and inexpensive hardware
- Smaller footprint (ideal for phones, AR headsets, drones)
- Vast research and open-source ecosystem

## ❌ Weaknesses

- No direct depth sensing
- Scale ambiguity (cannot recover real-world distances without aid)
- More sensitive to camera motion and poor lighting
- Initialization more challenging
- Fragile in low-texture scenes

---

## 🔗 Related Topics

- [[Binocular SLAM]]
- [[Visual Odometry]]
- [[Point Cloud Notes]]
- [[Sensor Fusion]]
- [[LiDAR]]
- [[SLAM]]
- [[ROS2]]
- [[OpenCV]]
- [[ORB-SLAM]] — version and sensor-mode comparison
- [[RTAB-Map]]

---

## 📚 Further Reading

- [ORB-SLAM2 GitHub](https://github.com/raulmur/ORB_SLAM2)
- [LSD-SLAM Paper](https://vision.in.tum.de/research/vslam/lsdslam)
- [DSO Paper](https://vision.in.tum.de/research/vslam/dso)
- https://github.com/UZ-SLAMLab/ORB_SLAM3
- https://github.com/Mechazo11/ros2_orb_slam3
- https://github.com/luigifreda/pyslam
- https://github.com/jagennath-hari/FusionSLAM-Unifying-Instant-NGP-for-Monocular-SLAM
- https://github.com/rayvburn/ORB-SLAM2_ROS
- https://github.com/jagennath-hari/FusionSLAM-Unifying-Instant-NGP-for-Monocular-SLAM/tree/main
- https://github.com/edavalosanaya/pyorbslam

---
