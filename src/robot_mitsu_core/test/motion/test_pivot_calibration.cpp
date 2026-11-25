// Die-centre calibration against values computed by the Python reference
// (gui/points.py solve_pivot and _pairwise_max_angle_deg, cut from the source
// and executed unchanged with numpy 1.21.5 / transforms3d 0.3.1).
// True values of every data set: tip offset p = (0.012, -0.004, 0.185) m,
// centre C = (0.640, -0.120, 0.310) m.
#include <gtest/gtest.h>

#include <cmath>

#include "robot_mitsu_core/common/error_codes.hpp"
#include "robot_mitsu_core/common/geometry.hpp"
#include "robot_mitsu_core/common/units.hpp"
#include "robot_mitsu_core/motion/pivot_calibration.hpp"

using namespace rmc;
using namespace rmc::motion;

namespace {

PivotSample sample(const Vec3& pos, const Quat& q) {
  PivotSample s;
  s.tip.pos_m = pos;
  s.tip.q = q;
  return s;
}

// the four orientations of sets A-C (euler sxyz deg: (180,0,0) (160,25,10) (200,-20,35) (175,30,-40))
const Quat kQ1{6.123233995736766e-17, 1.0, 0.0, 0.0};
const Quat kQ2{0.18746427141566105, 0.9545295252568725, 0.12123842308634199, -0.19756461505801617};
const Quat kQ3{-0.21451892441616977, 0.9158914765010963, 0.3203964950688229, 0.1116714837708585};
const Quat kQ4{-0.0488449178337337, 0.9106707133131521, -0.31944296790683224, -0.2573892308749637};

void expectVec(const Vec3& v, double x, double y, double z, double tol) {
  EXPECT_NEAR(v[0], x, tol);
  EXPECT_NEAR(v[1], y, tol);
  EXPECT_NEAR(v[2], z, tol);
}

}  // namespace

TEST(PivotCalibration, GeometryMatchesTransforms3d) {
  // the quaternions above are what the C++ euler conversion gives too
  const Quat q = eulerToQuat({degToRad(160.0), degToRad(25.0), degToRad(10.0)});
  EXPECT_NEAR(q.w, kQ2.w, 1e-12);
  EXPECT_NEAR(q.x, kQ2.x, 1e-12);
  EXPECT_NEAR(q.y, kQ2.y, 1e-12);
  EXPECT_NEAR(q.z, kQ2.z, 1e-12);
}

TEST(PivotCalibration, ExactSamples) {
  const std::vector<PivotSample> s = {
      sample({0.628, -0.12399999999999997, 0.495}, kQ1),
      sample({0.6918773811248841, -0.050419547858977315, 0.4738667080510083}, kQ2),
      sample({0.6208895149496445, -0.21521287464796882, 0.4679692940492244}, kQ3),
      sample({0.7105648540469529, -0.1633645600371663, 0.4759069507468426}, kQ4)};
  const auto r = solvePivot(s);
  ASSERT_TRUE(r.ok()) << r.message();
  expectVec(r.value().tip_offset_m, 0.012, -0.004, 0.185, 1e-12);
  expectVec(r.value().centre_m, 0.640, -0.120, 0.310, 1e-12);
  ASSERT_EQ(r.value().residuals_m.size(), 4u);
  for (double e : r.value().residuals_m) EXPECT_LT(e, 1e-12);
  EXPECT_LT(r.value().rms_m, 1e-12);
  EXPECT_EQ(r.value().rank, 6);
  EXPECT_NEAR(r.value().spread_deg, 88.9653659355501, 1e-9);
  EXPECT_NEAR(pairwiseMaxAngleDeg(s), 88.9653659355501, 1e-9);
  EXPECT_FALSE(r.value().degenerate);
  EXPECT_FALSE(r.value().low_quality);
}

TEST(PivotCalibration, TouchNoiseHalfAMillimetre) {
  const std::vector<PivotSample> s = {
      sample({0.6284, -0.12419999999999998, 0.4953}, kQ1),
      sample({0.6915773811248841, -0.049919547858977315, 0.4737667080510083}, kQ2),
      sample({0.6210895149496445, -0.21511287464796883, 0.46756929404922437}, kQ3),
      sample({0.7104648540469529, -0.16366456003716628, 0.47610695074684256}, kQ4)};
  const auto r = solvePivot(s);
  ASSERT_TRUE(r.ok());
  expectVec(r.value().tip_offset_m, 0.011806441052029062, -0.004326836642813747, 0.18535165207995744, 1e-10);
  expectVec(r.value().centre_m, 0.6398000980438693, -0.11967698926365467, 0.30970660208488593, 1e-10);
  const double ref[] = {0.000511898392328846, 0.0005866031418451825, 0.0003897399007034796, 0.00031152643811845445};
  ASSERT_EQ(r.value().residuals_m.size(), 4u);
  for (size_t i = 0; i < 4; ++i) EXPECT_NEAR(r.value().residuals_m[i], ref[i], 1e-10) << i;
  EXPECT_NEAR(r.value().rms_m, 0.00046235514540735506, 1e-10);
  EXPECT_EQ(r.value().rank, 6);
  EXPECT_FALSE(r.value().degenerate);
  EXPECT_FALSE(r.value().low_quality);  // 0.46 mm < 1.5 mm
}

TEST(PivotCalibration, LargeScatterIsLowQualityButSolvable) {
  const std::vector<PivotSample> s = {
      sample({0.632, -0.12599999999999997, 0.498}, kQ1),
      sample({0.6888773811248841, -0.04541954785897732, 0.4728667080510083}, kQ2),
      sample({0.6228895149496445, -0.21421287464796882, 0.4639692940492244}, kQ3),
      sample({0.7095648540469529, -0.1663645600371663, 0.4779069507468426}, kQ4)};
  const auto r = solvePivot(s);
  ASSERT_TRUE(r.ok());
  expectVec(r.value().tip_offset_m, 0.01006441052029191, -0.007268366428133777, 0.188516520799574, 1e-10);
  expectVec(r.value().centre_m, 0.6380009804386927, -0.11676989263655033, 0.3070660208488593, 1e-10);
  EXPECT_NEAR(r.value().rms_m, 0.004623551454073824, 1e-10);
  EXPECT_FALSE(r.value().degenerate);
  EXPECT_TRUE(r.value().low_quality);  // 4.6 mm > 1.5 mm: save only after confirmation
}

TEST(PivotCalibration, IdenticalSamplesAreDegenerateWithTheMinimumNormSolution) {
  // numpy.linalg.lstsq returns the minimum-norm solution for a rank-deficient
  // system: p = -C' ... the reference dialog shows it and refuses to save.
  const std::vector<PivotSample> s(3, sample({0.628, -0.12399999999999997, 0.495}, kQ1));
  const auto r = solvePivot(s);
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value().rank, 3);
  expectVec(r.value().tip_offset_m, -0.314, -0.062, 0.2475, 1e-10);
  expectVec(r.value().centre_m, 0.314, -0.062, 0.2475, 1e-10);
  EXPECT_LT(r.value().rms_m, 1e-12);  // the residuals look perfect - that is the trap
  EXPECT_DOUBLE_EQ(r.value().spread_deg, 0.0);
  EXPECT_TRUE(r.value().degenerate);
}

TEST(PivotCalibration, RotationAboutTheToolAxisOnlyHasRank5) {
  // only J6 was turned (0 / 40 / 80 deg about tool z): spread 80 deg, but rank 5
  const std::vector<PivotSample> s = {
      sample({0.6604506251983318, -0.11681329224557652, 0.49427321243926164},
             {0.01513443590133868, 0.9810602621904069, 0.17298739392508944, -0.08583165117743127}),
      sample({0.6577110903910126, -0.10860603671784076, 0.4942321765541682},
             {0.04357787137382919, 0.981060262190407, -0.17298739392508947, -0.0754790873051733}),
      sample({0.6608094266845125, -0.10058903196729851, 0.49323531886919436},
             {0.06676517241775072, 0.8627299156628209, -0.4980973490458727, -0.05602263155122207})};
  const auto r = solvePivot(s);
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value().rank, 5);
  EXPECT_NEAR(r.value().spread_deg, 80.0, 1e-9);
  expectVec(r.value().tip_offset_m, 0.012, -0.004, 0.29379802281335027, 1e-9);
  expectVec(r.value().centre_m, 0.622246783494314, -0.12646164237055305, 0.2028548636210136, 1e-9);
  EXPECT_TRUE(r.value().degenerate);  // must NOT be saved although the spread looks fine
}

TEST(PivotCalibration, SmallSpreadIsDegenerateEvenWithFullRank) {
  const std::vector<PivotSample> s = {
      sample({0.628, -0.12399999999999997, 0.495}, kQ1),
      sample({0.6376604091654424, -0.13689520384370246, 0.4946458188040189},
             {-0.034887537516615386, 0.9990483607430192, -0.0009135623211521571, -0.02616100201824147}),
      sample({0.615002771648878, -0.11971873813537837, 0.49373910706903246},
             {0.01590311138523294, 0.9983141289124137, 0.04297767572462648, 0.03562176934722096})};
  const auto r = solvePivot(s);
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(r.value().rank, 6);
  EXPECT_NEAR(r.value().spread_deg, 10.458362296903328, 1e-8);
  expectVec(r.value().centre_m, 0.640, -0.120, 0.310, 1e-9);
  EXPECT_TRUE(r.value().degenerate);  // 10.5 deg < 15 deg
}

TEST(PivotCalibration, Refusals) {
  const std::vector<PivotSample> two(2, sample({0.628, -0.124, 0.495}, kQ1));
  const auto few = solvePivot(two);
  EXPECT_EQ(few.code(), err::kCalibration);
  EXPECT_EQ(few.message(), "need at least 3 samples");
  EXPECT_EQ(solvePivot({}).code(), err::kCalibration);

  std::vector<PivotSample> nan_set(3, sample({0.628, -0.124, 0.495}, kQ1));
  nan_set[1].tip.pos_m[2] = std::nan("");
  const auto bad = solvePivot(nan_set);
  EXPECT_EQ(bad.code(), err::kCalibration);
  EXPECT_NE(bad.message().find("sample 2"), std::string::npos);

  EXPECT_DOUBLE_EQ(pairwiseMaxAngleDeg({}), 0.0);
  EXPECT_DOUBLE_EQ(pairwiseMaxAngleDeg({sample({0, 0, 0}, kQ1)}), 0.0);
}
