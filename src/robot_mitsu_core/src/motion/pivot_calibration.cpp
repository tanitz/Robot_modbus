// motion/pivot_calibration.hpp - die-centre pivot calibration.
// Port of gui/points.py solve_pivot, _pairwise_max_angle_deg and the rules of
// DieCalibDialog._compute. Pure math (Eigen SVD); thread-safe.
#include <cmath>
#include <cstdio>
#include <limits>

#include <Eigen/Dense>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/motion/pivot_calibration.hpp"

namespace rmc::motion {

namespace {

bool finiteSample(const PivotSample& s) {
  return std::isfinite(s.tip.pos_m[0]) && std::isfinite(s.tip.pos_m[1]) && std::isfinite(s.tip.pos_m[2]) &&
         std::isfinite(s.tip.q.w) && std::isfinite(s.tip.q.x) && std::isfinite(s.tip.q.y) &&
         std::isfinite(s.tip.q.z);
}

}  // namespace

double pairwiseMaxAngleDeg(const std::vector<PivotSample>& samples) {
  std::vector<Mat3> rots;
  rots.reserve(samples.size());
  for (const auto& s : samples) rots.push_back(quatToMat(s.tip.q));
  double worst = 0.0;
  for (size_t i = 0; i < rots.size(); ++i)
    for (size_t j = i + 1; j < rots.size(); ++j)
      worst = std::max(worst, rotationAngleBetween(rots[i], rots[j]) * kRadToDeg);
  return worst;
}

Result<PivotSolution> solvePivot(const std::vector<PivotSample>& samples) {
  const int n = static_cast<int>(samples.size());
  if (n < kCalibMinSamples) return Status::Error(err::kCalibration, "need at least 3 samples");
  for (int i = 0; i < n; ++i) {
    if (!finiteSample(samples[static_cast<size_t>(i)])) {
      char buf[80];
      std::snprintf(buf, sizeof(buf), "sample %d holds a non-finite value (NaN/Inf)", i + 1);
      return Status::Error(err::kCalibration, buf);
    }
  }

  // [R_i | -I] [p; C] = -t_i
  Eigen::MatrixXd a = Eigen::MatrixXd::Zero(3 * n, 6);
  Eigen::VectorXd b = Eigen::VectorXd::Zero(3 * n);
  std::vector<Mat3> rots;
  rots.reserve(samples.size());
  for (int i = 0; i < n; ++i) {
    const PivotSample& s = samples[static_cast<size_t>(i)];
    const Mat3 r = quatToMat(s.tip.q);
    rots.push_back(r);
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) a(3 * i + row, col) = r[static_cast<size_t>(row)][static_cast<size_t>(col)];
      a(3 * i + row, 3 + row) = -1.0;
      b(3 * i + row) = -s.tip.pos_m[static_cast<size_t>(row)];
    }
  }

  // numpy.linalg.lstsq(A, b, rcond=None): SVD, singular values below
  // eps * max(M, N) * s_max count as zero, minimum-norm solution.
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(a, Eigen::ComputeThinU | Eigen::ComputeThinV);
  svd.setThreshold(std::numeric_limits<double>::epsilon() * static_cast<double>(std::max(3 * n, 6)));
  const Eigen::VectorXd sol = svd.solve(b);

  PivotSolution out;
  out.rank = static_cast<int>(svd.rank());
  out.tip_offset_m = {sol(0), sol(1), sol(2)};
  out.centre_m = {sol(3), sol(4), sol(5)};
  double sum_sq = 0.0;
  out.residuals_m.reserve(samples.size());
  for (int i = 0; i < n; ++i) {
    const PivotSample& s = samples[static_cast<size_t>(i)];
    const Mat3& r = rots[static_cast<size_t>(i)];
    double sq = 0.0;
    for (size_t row = 0; row < 3; ++row) {
      const double e = s.tip.pos_m[row] + r[row][0] * sol(0) + r[row][1] * sol(1) + r[row][2] * sol(2) -
                       out.centre_m[row];
      sq += e * e;
    }
    out.residuals_m.push_back(std::sqrt(sq));
    sum_sq += sq;
  }
  out.rms_m = std::sqrt(sum_sq / static_cast<double>(n));
  out.spread_deg = pairwiseMaxAngleDeg(samples);
  // Degenerate geometry is a HARD block (DieCalibDialog._compute): with too
  // little orientation change the residuals still look perfect but the centre
  // is meaningless.
  out.degenerate = out.rank < 6 || out.spread_deg < kCalibWarnAngleDeg;
  out.low_quality = out.rms_m > kCalibWarnRmsM;
  for (int k = 0; k < 6; ++k) {
    if (!std::isfinite(sol(k))) return Status::Error(err::kCalibration, "calibration did not converge (non-finite result)");
  }
  return out;
}

}  // namespace rmc::motion
