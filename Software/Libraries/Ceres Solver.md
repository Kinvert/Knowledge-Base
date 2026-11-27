# Ceres Solver

Ceres Solver is a C++ library for fitting a model to measurements. You supply a prediction, an initial guess, and a function that returns **residuals** (prediction minus observation). Ceres adjusts the unknowns to reduce those residuals. In [[Pose Estimation]], the measurements can be image pixels and the unknown can be a camera pose. Make the 3D landmarks unknown too, share them across views, and the same projection model becomes [[Bundle Adjustment]].

---

## ⚙️ How a measurement becomes an objective

For observation $i$, let $r_i$ be its residual vector. Ceres minimizes $\tfrac12\sum_i \rho_i(\|r_i\|^2)$, optionally with bounds on individual parameter coordinates.

| Ceres term | In a camera-pose fit | Why it matters |
|---|---|---|
| Parameter block | Four quaternion coefficients `q`; three translations `t` | Every observation uses the **same** two blocks. Ceres updates their storage in place. |
| Cost function | Predict one pixel and return signed errors `(du, dv)` | Return the errors, **not** their squares or norm. Ceres forms the squared norm. |
| Residual block | One invocation of that cost function for one matched point | Keeping the two pixel components together gives the match one robust weight. |
| Loss function | `HuberLoss(2.0)` | Reduces the influence of matches with error norm above 2 pixels; does not discard them. |
| Manifold | `QuaternionManifold` on `q` | Stores four numbers but takes a three-dimensional local rotation step. |
| Jacobian | Change in predicted pixel per small pose change | Ceres can compute it from a templated residual using automatic differentiation. |

Ceres linearizes the residuals near the current estimate and solves for a local step. With trust-region Levenberg–Marquardt, a step that predicts the data poorly can be rejected and retried in a smaller region. This is **local refinement**, not a search over all camera poses or possible matches.

---

## 📷 Worked example: one camera, one wrong match

**Known:** non-coplanar landmarks in metres, fixed intrinsics, and undistorted pixel observations. **Unknown:** the world-to-camera transform $P_c=R(q)P_w+t$. Camera axes are right, down, forward; visible points have $Z_c>0$. Here $t$ is **not** the camera position in world coordinates: that position is $-R^\top t$.

Use the [[Pinhole Camera Model]] with $f_x=f_y=500$ px and principal point $(320,240)$. At the identity pose, landmark $(1,0,5)$ projects to $(420,240)$. If the measured pixel is $(419,241)$, the residual is $(1,-1)$ px. Its norm is below 2 px, so the Huber and ordinary squared losses give the same cost contribution: $\tfrac12(1^2+(-1)^2)=1$.

Now suppose a bad match has residual $(80,0)$ px. Ordinary least squares charges $\tfrac12(80)^2=3200$. With Huber scale $a=2$, its contribution is $a\|r\|-a^2/2=158$. The wrong match still pulls on the pose, but moving it farther away no longer makes that pull grow without bound.

### Run the comparison

Save as `pose.cc`. Both fits below start from the same offset pose and use the same noisy pixels. The true rotation is identity and the true translation is zero. The known bad-match label is used **only for evaluation**; neither fit gets to exclude it.

```cpp
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <cmath>
#include <iostream>

struct Pixel {
  double x, y, z, u, v;

  template <typename T>
  bool operator()(const T* q, const T* t, T* r) const {
    const T world[] = {T(x), T(y), T(z)};
    T p[3];
    ceres::QuaternionRotatePoint(q, world, p);
    const T depth = p[2] + t[2];
    if (depth <= T(0)) return false;  // Projection undefined for this fit.
    r[0] = T(500) * (p[0] + t[0]) / depth + T(320) - T(u);
    r[1] = T(500) * (p[1] + t[1]) / depth + T(240) - T(v);
    return true;
  }
};

bool fit(const Pixel (&pixels)[12], bool robust) {
  double q[] = {1, 0, 0, 0};  // Ceres order: w, x, y, z
  double t[] = {0.1, -0.1, 0.2};
  ceres::Problem problem;
  problem.AddParameterBlock(q, 4, new ceres::QuaternionManifold);
  ceres::LossFunction* loss = robust ? new ceres::HuberLoss(2.0) : nullptr;
  for (const Pixel& p : pixels) {
    // Two residuals; ambient parameter block sizes four and three.
    using Cost = ceres::AutoDiffCostFunction<Pixel, 2, 4, 3>;
    problem.AddResidualBlock(new Cost(new Pixel(p)), loss, q, t);
  }

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::DENSE_QR;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  if (!summary.IsSolutionUsable()) {
    std::cerr << summary.BriefReport() << '\n';
    return false;
  }

  double sum_sq = 0;
  for (int i = 1; i < 12; ++i) {  // Index 0 is the deliberately bad match.
    double r[2];
    if (!pixels[i](q, t, r)) return false;
    sum_sq += r[0] * r[0] + r[1] * r[1];
  }
  std::cout << (robust ? "Huber" : "Squared")
            << ": inlier RMS = " << std::sqrt(sum_sq / 11) << " px, "
            << "translation error = " << std::hypot(t[0], t[1], t[2])
            << " m\n";
  return true;
}

int main() {
  Pixel pixels[12];
  for (int i = 0; i < 12; ++i) {
    double x = (i % 4 - 1.5) * 0.8, y = (i / 4 - 1) * 0.7;
    double z = 4.0 + (i % 3) * 0.8;
    double u = 320 + 500*x/z + (i % 3 - 1) * 0.3;
    double v = 240 + 500*y/z + (i % 2 ? 0.4 : -0.4);
    pixels[i] = {x, y, z, u + (i == 0 ? 80 : 0), v};
  }
  return fit(pixels, false) && fit(pixels, true) ? 0 : 1;
}
```

With Ceres 2.2 development files installed, put this `CMakeLists.txt` beside `pose.cc`:

```cmake
cmake_minimum_required(VERSION 3.16)
project(camera_pose LANGUAGES CXX)
find_package(Ceres 2.2 REQUIRED)
add_executable(pose pose.cc)
target_compile_features(pose PRIVATE cxx_std_17)
target_link_libraries(pose PRIVATE Ceres::ceres)
```

Run `cmake -S . -B build && cmake --build build && ./build/pose`. Compare **inlier pixel RMS**, not the solver's final cost: the two runs minimize different objectives. Translation error is measurable here because the data are synthetic. For a real fit, evaluate on withheld correspondences or an independent pose reference.

Measured with Ceres 2.2.0 on the data above:

| Loss | RMS over the 11 inlier matches | Translation error |
|---|---:|---:|
| Squared | 11.82 px | 0.675 m |
| Huber (2 px) | 0.63 px | 0.020 m |

---

## 🔧 Decisions that change the answer

- **Rotation storage:** `QuaternionManifold` composes a small rotation with a unit quaternion; it does not add four independent coefficients. Start with a unit quaternion. `Eigen::Quaterniond::coeffs().data()` from [[Eigen]] is ordered `(x,y,z,w)`; use `EigenQuaternionManifold` **and** read that order in the residual. Changing only the manifold leaves the projection wrong.
- **Measurement units:** if horizontal and vertical pixel errors have different uncertainties, whiten the residual first. For covariance $\Sigma=LL^\top$, use $L^{-1}r$ (a triangular solve). The Huber scale is then in normalized units, not pixels.
- **Initialization:** a zero or negative starting depth invalidates the projection. For unknown poses and many mismatches, use a PnP hypothesis inside [[RANSAC]] to find a plausible starting pose and inliers; use Ceres to refine it. A robust loss is not a correspondence finder.
- **What to hold fixed:** the known metric landmarks define the world frame and scale here. In monocular bundle adjustment with free cameras and landmarks, image measurements alone do not fix global translation, rotation, or scale. Anchor the frame **and** supply a scale constraint such as a known baseline.
- **Linear solver:** `DENSE_QR` fits this small six-degree-of-freedom problem. In multi-view bundle adjustment, a landmark usually appears in only a few views. Schur solvers exploit that block structure by eliminating landmark increments before solving for camera increments; they offer no such advantage when all landmarks are fixed.
- **A small cost is not a pose check:** inspect signed residuals across the image. Errors increasing toward the edges suggest testing the distortion model. A pose that changes markedly with the initial guess despite similar pixel errors calls for checking landmark geometry and depth range.

---

## ⚖️ Which tool for the fit?

| Tool | Choose it when… | Difference from this example |
|---|---|---|
| Ceres Solver | You have custom differentiable measurements and shared parameter blocks in C++. | Choose the residual, robust loss, manifold, and linear solver separately. |
| [[OpenCV]] `solvePnPRansac` | The job is a calibrated camera pose with suspect correspondences. | Estimates pose and an inlier set from 3D–2D matches; useful **before** Ceres. |
| [[g2o]] | Your SLAM problem is naturally expressed as graph vertices and measurement edges. | Pose and landmark types live in the graph rather than in user-owned parameter arrays. |
| [[SciPy]] `least_squares` | You want to prototype a small residual model in Python. | Easy to inspect arrays; its built-in robust losses act on individual residual components rather than a Ceres-style 2D block. |
| [[Eigen]] QR or SVD | The unknowns already enter the residual linearly. | Solve the linear least-squares system directly; no initial guess or iterative reprojection model required. |

---

## 🔗 Related notes

- [[Lie Algebra]] — why a rotation has three local update coordinates even when stored as four coefficients.
- [[Pose Graph Optimization]] — relative-pose constraints replace pixel observations, but poses are still shared across residuals.
- [[Bundle Adjustment]] — the extension from this fixed-landmark example to joint camera and landmark refinement.

---

## 📚 Primary references

- [Ceres nonlinear least-squares tutorial](https://ceres-solver.readthedocs.io/latest/nnls_tutorial.html) — worked fits, derivatives, and bundle adjustment.
- [Modeling guide](https://ceres-solver.readthedocs.io/latest/nnls_modeling.html) — parameter blocks, robust-loss definitions, ownership, and quaternion manifolds.
- [Solving guide](https://ceres-solver.readthedocs.io/latest/nnls_solving.html) — trust-region behavior, dense versus Schur solvers, and interpreting the solver report.
