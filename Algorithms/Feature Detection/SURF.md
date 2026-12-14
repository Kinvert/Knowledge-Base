# SURF

**Speeded-Up Robust Features** combines a scale-selecting blob detector with a local descriptor. Its engineering idea is to approximate expensive derivative filters with rectangular sums. It is not simply [[SIFT]] with fewer descriptor components: the detector, scale search, and descriptor all change.

---

## From rectangular sums to a keypoint

An **integral image** stores the cumulative sum above and to the left of each location. Four lookups give the sum inside any axis-aligned rectangle, regardless of its area. Combining bright and dark rectangles approximates second-order Gaussian derivatives in the horizontal, vertical, and mixed directions. Larger filters evaluate larger spatial scales without making the cost of each rectangle sum grow with its area.

SURF searches for extrema of an approximate **Hessian determinant**, commonly written $D_{xx}D_{yy}-(0.9D_{xy})^2$ for the original filter weighting. A response in *both* principal directions helps distinguish a localized blob from a long edge. The detector threshold controls the number of responses; changing it to get more points is not the same as obtaining more correct matches.

---

## What is inside the descriptor?

Estimate a dominant orientation from local horizontal and vertical Haar-wavelet responses. Divide a scale-adapted, oriented neighborhood into 4 × 4 subregions. In each, store four sums: $\sum d_x$, $\sum d_y$, $\sum |d_x|$, and $\sum |d_y|$. Sixteen subregions × four values gives the standard **64-component** descriptor. Extended SURF separates response signs further to give 128 components.

Suppose a subregion has horizontal responses `+3, −3` and negligible vertical response. Its signed horizontal sum is zero but its absolute horizontal sum is six. A blank patch has both sums near zero. Discarding the absolute sums would lose that distinction. Match the normalized response vectors with **L2 distance**, not the Hamming metric used by default [[ORB]].

| Choice | What it buys | What it gives up |
|---|---|---|
| Standard SURF-64 | Compact vector with dominant orientation | Still needs a distinctive, visible patch |
| Extended SURF-128 | More detailed response statistics | More storage and matching work |
| Upright SURF | Skips orientation estimation for a mostly level camera | Less tolerance of camera roll |
| [[SIFT]] | Gradient histograms with Difference-of-Gaussian scale selection | Different detector and computational cost |
| [[ORB]] | Compact binary descriptors matched by bit operations | Different behavior under large scale and viewpoint changes |

---

## How to evaluate it for 3D work

Use the same images, masks, and geometric acceptance test as the competing detector. For a fair latency comparison record extraction **and** matching time. For a mapping comparison record verified inlier locations, track length across three or more views, and number of points that survive triangulation. A repeated window grid can yield many convincing descriptor pairs in the wrong places. A shiny surface can change appearance with viewpoint even when the camera pose is correct.

In OpenCV 4, SURF is in `xfeatures2d` (contrib). `cv.xfeatures2d.SURF_create()` requires a build with the implementation enabled (`OPENCV_ENABLE_NONFREE`); having the Python namespace does not prove construction will succeed. If unavailable, record that as a build limitation instead of silently substituting SIFT in a comparison. The OpenCV build option is not a legal determination about a particular deployment.

---

## Related notes and references

- [[Feature Detection]], [[Feature Descriptors]], [[Keypoint Matching]] — separate detection, description, and geometric verification.
- [[SfM]] and [[Monocular SLAM]] — applications that need repeatable tracks, not just visually interesting keypoints.
- [Bay, Tuytelaars & Van Gool, SURF: Speeded Up Robust Features](https://people.ee.ethz.ch/~surf/eccv06.pdf) — original detector, descriptor, and experiments.
- [OpenCV SURF tutorial](https://docs.opencv.org/4.x/df/dd2/tutorial_py_surf_intro.html) and [nonfree feature algorithms](https://docs.opencv.org/4.x/d2/dca/group__xfeatures2d__nonfree.html).
