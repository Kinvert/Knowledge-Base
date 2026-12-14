# SIFT

**Scale-Invariant Feature Transform** finds image locations that can be rediscovered at a different size or orientation, then describes each neighborhood so it can be matched. A SIFT feature is an image measurement, not a 3D point: [[SfM]] gets a landmark only after matching measurements across views and triangulating them.

---

## What happens to one patch?

1. **Search across scale.** Blur the image with a sequence of Gaussians, subtract adjacent levels, and compare each sample with its neighbors in position *and* scale. An extremum identifies both a candidate location and a characteristic neighborhood size. Downsampling between octaves lets the same procedure find larger structures.
2. **Localize and reject.** Refine the candidate location and scale. Reject weak contrast and strongly edge-like responses: sliding along a straight edge changes the image little, so its position in that direction is poorly constrained.
3. **Assign orientation.** Vote local gradient directions into a weighted histogram. A strong secondary peak can produce another descriptor at the same location and scale; this is not a second independent landmark.
4. **Describe.** In the oriented patch, accumulate gradient directions in a 4 × 4 grid of cells with 8 bins each: **128 components**. Normalization reduces sensitivity to contrast. The descriptor retains rough spatial layout, not a copy of the original pixels.

If a printed label appears half as large in the next photo, a corresponding scale-space extremum may occur in a different octave. Orientation aligns its descriptor for an in-plane rotation. Neither mechanism makes a front view of the label match its edge-on view or lets SIFT see through an occluder.

---

## From descriptors to plausible pairs

For ordinary SIFT descriptors use **L2 distance**, not bitwise Hamming distance. Suppose the two closest descriptors have distances 80 and 84. The first is the nearest, but the ratio is 0.95: the data barely prefer it. Distances 50 and 105 give a ratio of 0.48, a better candidate at a trial threshold of 0.75. The threshold is a tuning parameter, not a probability that the match is true.

```python
import cv2 as cv

# a and b are grayscale images. Output is tentative, not geometry-verified.
def sift_pairs(a, b, ratio=0.75):
    sift = cv.SIFT_create()
    ka, da = sift.detectAndCompute(a, None)
    kb, db = sift.detectAndCompute(b, None)
    if da is None or db is None or len(db) < 2:
        return []
    pairs = cv.BFMatcher(cv.NORM_L2).knnMatch(da, db, k=2)
    return [(ka[m.queryIdx].pt, kb[m.trainIdx].pt)
            for m, n in pairs if m.distance < ratio * n.distance]
```

For a planar label, fit a homography with [[RANSAC]] and inspect its projected outline. For a camera translating through a 3D scene, fit an epipolar model and test parallax before creating points. Fifty inliers covering the image can be more useful for estimating motion than hundreds clustered on one poster. [[Keypoint Matching]] includes a measured ORB/SIFT comparison against a known image warp.

---

## When to choose it

| Alternative | What changes relative to SIFT | Useful comparison |
|---|---|---|
| [[ORB]] | Oriented binary comparisons; image pyramid | Track at a fixed latency budget; compare verified tracks, not raw counts |
| [[SURF]] | Hessian box filters and Haar responses | Compare scale selection and descriptor construction |
| [[BRIEF]] | Binary patch descriptor without its own detector | Isolate descriptor cost from keypoint detection |
| [[SuperPoint SLAM]] | Learned detector and descriptor | Test repeatability on the actual camera/domain |
| Direct alignment ([[DSO]]) | Uses photometric residuals, not descriptor matches | Useful for adjacent video frames; sensitive to brightness-model errors |

Modern OpenCV exposes `cv.SIFT_create()` in its main features module; old tutorials that require a nonfree build for SIFT are obsolete. A histogram stored as bytes is **still not a binary-test descriptor**. Use the descriptor's definition, not the storage dtype, to choose the distance.

---

## Primary references

- [Lowe, Distinctive Image Features from Scale-Invariant Keypoints](https://www.cs.ubc.ca/~lowe/papers/ijcv04.pdf) — detector, descriptor, and nearest-neighbor ratio experiment.
- [OpenCV SIFT tutorial](https://docs.opencv.org/4.x/da/df5/tutorial_py_sift_intro.html) and [feature matching](https://docs.opencv.org/4.x/dc/dc3/tutorial_py_matcher.html).
- [OpenCV 4.4 release](https://opencv.org/opencv-4-4-0/) — move into the main repository following patent expiry.
