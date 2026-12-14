# 🔎 Feature Detection

**Feature detection** is a fundamental task in computer vision and robotics that involves identifying key points, corners, edges, blobs, or other structures in an image that are informative and distinctive. These features are used for tasks like image matching, object recognition, tracking, SLAM, and 3D reconstruction.

This note serves as a central hub for feature detection algorithms and related topics.

---

## 🧠 What is a Feature?

A **feature** is a point or region in an image that can be reliably located and matched across different views or transformations. Examples include:

- **Corners** (e.g., Harris corners)
- **Edges** (e.g., Canny edge detector)
- **Blobs / Regions** (e.g., SIFT keypoints, SURF keypoints)

---

## 📌 Key Attributes of a Good Feature

- **Distinctiveness**: Easily distinguishable from surrounding pixels.
- **Invariance**: Robust to changes in scale, rotation, illumination, or viewpoint.
- **Repeatability**: Detected reliably across multiple images of the same scene.

---

## ⚙️ Common Feature Detectors & Descriptors

| Algorithm           | Type              | Invariance        | Descriptor Type | Speed        | Notes                              |
|---------------------|------------------|------------------|----------------|--------------|------------------------------------|
| [[ORB]]             | Corner / Keypoint | Rotation, limited scale | Binary         | 🚀 Very fast | Patent-free SIFT/SURF alternative |
| [[SIFT]]            | Blob / Keypoint   | Scale, rotation   | Float           | 🐢 Slow       | Highly robust, patented (originally) |
| [[SURF]]            | Blob / Keypoint   | Scale, rotation   | Float           | Implementation-dependent | Box-filter Hessian approximation |
| FAST corner detector | Corner           | No intrinsic scale selection | None       | Fast         | Detection stage in ORB; not a descriptor |
| [[BRIEF]]           | Descriptor        | None (ORB adds rotation) | Binary         | 🚀 Very fast | Paired with FAST / ORB           |
| [[AKAZE]]           | Keypoint / Descriptor | Scale, rotation   | Binary         | ⚡ Fast       | Non-linear scale space           |
| [[Harris Corner]]    | Corner            | None              | N/A             | ⚡ Fast       | Early corner detector             |
| [[MSER]]            | Blob              | Scale             | N/A             | ⚡ Fast       | Detects extremal regions          |

---

## FAST corner detector

FAST (Features from Accelerated Segment Test) asks whether a contiguous arc of pixels on a circle around a candidate is substantially brighter or darker than its center. In the FAST-9 variant, nine contiguous pixels on the 16-pixel ring must pass the same threshold test. Nonmaximum suppression prevents a cluster of adjacent detections from masquerading as many distinct corners.

A FAST result is a **location**, not an identity. Two cameras can both detect the same printed corner without knowing that their detections correspond. [[ORB]] detects at multiple pyramid levels, assigns orientation, and describes a patch; [[Keypoint Matching]] proposes pairs; [[Epipolar Geometry]] can reject pairs inconsistent with the camera motion. Repeated checkerboard corners illustrate the distinction: easy to detect, ambiguous to identify without the board layout.

---

## 🚀 Applications

- [[SLAM]] systems (e.g., [[ORB-SLAM]])
- [[Visual Odometry]]
- [[SfM]] (Structure from Motion) and [[Photogrammetry]]
- Object detection and tracking
- Image stitching / panorama creation
- 3D reconstruction

---

## 🔄 Strengths of Feature Detection

- Enables robust matching across images.
- Essential for real-time vision in robotics and AR/VR.
- Often invariant to geometric and photometric changes.

---

## ❌ Weaknesses / Challenges

- Feature-rich environments are necessary for best performance.
- Computational cost (some methods like SIFT and SURF are slow).
- Sensitivity to motion blur, extreme lighting changes, or textureless areas.

---

## 🔗 Related Notes

- [[ORB]]
- [[BRIEF]]
- [[SIFT]]
- [[SURF]]
- [[AKAZE]]
- [[PCL]]
- [[SLAM]]

---

## 🌐 External References

- [OpenCV Feature Detection Guide](https://docs.opencv.org/master/d5/d51/group__features2d__main.html)
- [Feature Detection — Wikipedia](https://en.wikipedia.org/wiki/Feature_detection_(computer_vision))

---
