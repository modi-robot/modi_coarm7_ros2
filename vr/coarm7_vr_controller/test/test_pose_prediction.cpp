#include "pose_prediction.hpp"

#include <gtest/gtest.h>

namespace coarm7_vr_controller {
namespace {

TEST(CartesianTrend, UnchangedSteadyReversedStaleOrZeroInput) {
  CartesianTrend trend;
  const Eigen::Vector3d x = Eigen::Vector3d::UnitX();
  const Eigen::Vector3d z = Eigen::Vector3d::UnitZ();
  coarm7_dik::Twist rate;
  auto step = [&](double v, double w, double age) {
    rate = {x * v, z * w};
    trend.advance(rate, age);
  };
  step(.5, 2., .001);
  EXPECT_DOUBLE_EQ(rate.vel.x(), .5);
  EXPECT_DOUBLE_EQ(rate.rot.z(), 2.);
  for (int i = 0; i < 150; ++i) step(.5, 2., .005);
  EXPECT_NEAR(rate.vel.x(), .5, 1.e-12);
  EXPECT_NEAR(rate.rot.z(), 2., 1.e-12);
  step(.1, .75, .021);
  EXPECT_DOUBLE_EQ(rate.vel.x(), .1);
  EXPECT_DOUBLE_EQ(rate.rot.z(), .75);
  step(-.1, -.5, .001);
  EXPECT_DOUBLE_EQ(rate.vel.x(), -.1);
  EXPECT_DOUBLE_EQ(rate.rot.z(), -.5);
  step(0., 0., .005);
  EXPECT_TRUE(rate.vel.isZero());
  EXPECT_TRUE(rate.rot.isZero());
}

TEST(CartesianTrend, IndependentBoundedTranslationAndRotation) {
  CartesianTrend both, linear;
  const Eigen::Vector3d x = Eigen::Vector3d::UnitX();
  const Eigen::Vector3d z = Eigen::Vector3d::UnitZ();
  for (int i = 0; i <= 30; ++i) {
    const double v = i < 30 ? .5 : .05;
    const double w = i < 30 ? 1. : 3.;
    coarm7_dik::Twist full(v * x, w * z), one(v * x, Eigen::Vector3d::Zero());
    both.advance(full, .005);
    linear.advance(one, .005);
    EXPECT_TRUE(full.vel.isApprox(one.vel));
    EXPECT_TRUE(one.rot.isZero());
    EXPECT_LE((full.vel - v * x).norm(), .5 * v + 1.e-12);
    EXPECT_LE((full.rot - w * z).norm(), .5 * w + 1.e-12);
    if (i == 30) {
      EXPECT_GT(full.vel.x(), 0.);
      EXPECT_LT(full.vel.x(), v);
      EXPECT_GT(full.rot.z(), w);
    }
  }
}

TEST(PosePrediction, NoStoredDisplacementAndImmediateReversal) {
  PosePrediction hand;
  auto p = Eigen::Isometry3d::Identity();
  int64_t t = 1000000000;
  p.translation().x() = .30;
  ASSERT_TRUE(hand.observe(p, t));
  EXPECT_TRUE(hand.value(0.).vel.isZero());
  p.translation().x() += .005;
  p.linear() = Eigen::AngleAxisd(.02, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  ASSERT_TRUE(hand.observe(p, t += 10000000));
  EXPECT_NEAR(hand.value(.005).vel.x(), .5, 1.e-10);
  EXPECT_NEAR(hand.value(.005).rot.z(), 2., 1.e-10);
  EXPECT_NEAR(hand.value(.0275).vel.x(), .25, 1.e-10);
  EXPECT_TRUE(hand.value(.035).rot.isZero());
  p.translation().x() -= .002;
  ASSERT_TRUE(hand.observe(p, t += 10000000));
  EXPECT_NEAR(hand.value(.005).vel.x(), -.2, 1.e-10);
  ASSERT_TRUE(hand.observe(p, t += 10000000));
  EXPECT_TRUE(hand.value(.005).vel.isZero());
  hand.reset();
  p.translation().x() = -.30;
  ASSERT_TRUE(hand.observe(p, t += 10000000));
  EXPECT_TRUE(hand.value(.005).vel.isZero());
}

TEST(PosePrediction, SenderIntervalsCannotExtendTheLocalLease) {
  PosePrediction hand;
  auto p = Eigen::Isometry3d::Identity();
  int64_t t = 1000000000;
  ASSERT_TRUE(hand.observe(p, t, 150.));
  // Consecutive 14 ms XR frames reach the receiver 26 ms and 2 ms apart.
  p.translation().x() += .007;
  ASSERT_TRUE(hand.observe(p, t += 26000000, 164.));
  EXPECT_NEAR(hand.value(0.).vel.x(), .5, 1.e-10);
  p.translation().x() += .007;
  ASSERT_TRUE(hand.observe(p, t += 2000000, 178.));
  EXPECT_NEAR(hand.value(0.).vel.x(), .5, 1.e-10);
  EXPECT_TRUE(hand.value(.040).vel.isZero());
  p.translation().x() += .007;
  ASSERT_TRUE(hand.observe(p, t += 14000000, 175.));
  EXPECT_TRUE(hand.value(0.).vel.isZero());
  EXPECT_FALSE(hand.observe(p, t += 51000000, 189.));
  EXPECT_TRUE(hand.value(0.).vel.isZero());
}

TEST(PosePrediction, ResampleOnReceiptAndReverseWithoutAdvancingOldDirection) {
  PosePrediction hand;
  auto p = Eigen::Isometry3d::Identity();
  int64_t t = 1000000000;
  double ms = 100.;
  double angle = 0.;
  ASSERT_TRUE(hand.observe(p, t, ms));
  auto move = [&](double v, double w, double age) {
    p.translation().x() += .014 * v;
    angle += .014 * w;
    p.linear() =
        Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return hand.observe(p, t += 14000000, ms += 14., age);
  };
  ASSERT_TRUE(move(.2, 1., .006));
  EXPECT_NEAR(hand.value(.006).vel.x(), .2, 1.e-10);
  ASSERT_TRUE(move(.6, 3., .008));
  EXPECT_NEAR(hand.value(.008).vel.x(), .4, 1.e-10);
  EXPECT_NEAR(hand.value(.008).rot.z(), 2., 1.e-10);
  EXPECT_NEAR(hand.value(.013).vel.x(), .6, 1.e-10);
  EXPECT_NEAR(hand.value(.013).rot.z(), 3., 1.e-10);
  ASSERT_TRUE(move(-.6, -3., .009));
  EXPECT_NEAR(hand.value(.009).vel.x(), -.3, 1.e-10);
  EXPECT_NEAR(hand.value(.009).rot.z(), -1.5, 1.e-10);
  // Replacing an incomplete ramp starts at its output, not its endpoint.
  ASSERT_TRUE(move(-.1, -.5, .006));
  EXPECT_NEAR(hand.value(.006).vel.x(), -.2, 1.e-10);
  EXPECT_NEAR(hand.value(.006).rot.z(), -1., 1.e-10);
  ASSERT_TRUE(move(0., 0., .006));
  EXPECT_TRUE(hand.value(.006).vel.isZero(1.e-10));
  EXPECT_TRUE(hand.value(.006).rot.isZero(1.e-10));
  hand.reset();
  ASSERT_TRUE(hand.observe(p, t, ms));
  EXPECT_TRUE(hand.value(.005).rot.isZero());
}

TEST(PosePrediction, ResamplingCannotExtendExpiredInputOrResurrectAJump) {
  PosePrediction hand;
  auto p = Eigen::Isometry3d::Identity();
  int64_t t = 1000000000;
  ASSERT_TRUE(hand.observe(p, t, 100.));
  p.translation().y() = .007;
  ASSERT_TRUE(hand.observe(p, t += 14000000, 114., .005));
  EXPECT_NEAR(hand.value(.005).vel.y(), .5, 1.e-10);
  p.translation().y() += .007;
  ASSERT_TRUE(hand.observe(p, t += 14000000, 128., .026));
  EXPECT_NEAR(hand.value(.0275).vel.y(), .25, 1.e-10);
  EXPECT_TRUE(hand.value(.035).vel.isZero());
  p.translation().y() += .007;
  ASSERT_TRUE(hand.observe(p, t += 14000000, 127., .005));
  EXPECT_TRUE(hand.value(.005).vel.isZero());
  EXPECT_FALSE(hand.observe(p, t += 14000000, 141., -.001));
  EXPECT_TRUE(hand.value(.005).vel.isZero());
}

TEST(PosePrediction, RejectsGapsAndDiscontinuities) {
  PosePrediction hand;
  auto p = Eigen::Isometry3d::Identity();
  int64_t t = 1000000000;
  ASSERT_TRUE(hand.observe(p, t));
  p.translation().y() = .004;
  ASSERT_TRUE(hand.observe(p, t += 1000000));
  EXPECT_TRUE(hand.value(0.).vel.isZero());
  EXPECT_FALSE(hand.observe(p, t += 50000000));
  ASSERT_TRUE(hand.observe(p, t += 10000000));
  p.translation().y() += .2;
  EXPECT_FALSE(hand.observe(p, t += 10000000));
  EXPECT_TRUE(hand.value(0.).vel.isZero());
  ASSERT_TRUE(hand.observe(p, t += 10000000));
  p.linear() = Eigen::AngleAxisd(1., Eigen::Vector3d::UnitY()).toRotationMatrix();
  EXPECT_FALSE(hand.observe(p, t += 10000000));
  EXPECT_TRUE(hand.value(0.).rot.isZero());
}

}  // namespace
}  // namespace coarm7_vr_controller
