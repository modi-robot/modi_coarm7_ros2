#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include "coarm7_dik/differential_ik.hpp"

namespace coarm7_dik {
namespace {
using Indices = std::vector<std::size_t>;
using Joints = std::vector<double>;

Limits MakeLimits() {
  Limits l{0.005, 0.2, 0.5, {}, {}, {}};
  l.position.assign(14, {-3., 3.});
  l.speed.assign(14, 0.5);
  l.accel.assign(14, 0.6);
  return l;
}
const Indices left{0, 1, 2, 3, 4, 5, 6};
const Indices right{7, 8, 9, 10, 11, 12, 13};

TEST(Configuration, RejectsUnsafeSetup) {
  auto l = MakeLimits();
  EXPECT_THROW(DifferentialIk(l, Indices(7, 0)), std::invalid_argument);
  EXPECT_THROW(DifferentialIk(l, Indices(6, 0)), std::invalid_argument);
  EXPECT_THROW(DifferentialIk(l, Indices{0, 1, 2, 3, 4, 5, 14}),
               std::invalid_argument);
  l.dt = std::numeric_limits<double>::infinity();
  EXPECT_THROW(DifferentialIk(l, left), std::invalid_argument);
  l = MakeLimits();
  l.position[2].first = l.position[2].second - 0.01;
  EXPECT_THROW(DifferentialIk(l, left), std::invalid_argument);
  l = MakeLimits();
  l.accel[11] = 0.;
  EXPECT_THROW(DifferentialIk(l, left), std::invalid_argument);
  l = MakeLimits();
  l.speed.pop_back();
  EXPECT_THROW(DifferentialIk(l, left), std::invalid_argument);
}

class Arm : public ::testing::Test {
 protected:
  Limits l = MakeLimits();
  DifferentialIk ik{l, right};
  Joints q = Joints(14), dq = Joints(14), rest = Joints(14),
         output = Joints(14, -9.);
  Eigen::MatrixXd j = Eigen::MatrixXd::Identity(6, 7);
  Twist target, achieved;
  DifferentialIkStatus status;
  std::set<std::size_t> masked;
  bool solve(bool servo = true) {
    return ik.Solve(q, dq, rest, masked, j, target, Eigen::Vector3d::Zero(),
                    servo, output, achieved, status);
  }
};

TEST_F(Arm, FastTurnMakesProgressWhileOldAxisBrakes) {
  auto limits = MakeLimits();
  limits.angular = 10.;
  limits.linear = 2.;
  limits.accel.assign(14, 50.);
  limits.speed.assign(14, 4.);
  DifferentialIk fast(limits, right);
  ServoBounds b;
  b.interval.fill({-4., 4.});
  // The previous velocity cannot be zero within this tick. Exact alignment
  // with Y alone is infeasible. Require bounded progress in Y as X decays.
  dq[10] = .55;
  target.rot = {0., 2.5, 0.};
  ASSERT_TRUE(fast.Solve(q, dq, rest, masked, j, target, Eigen::Vector3d::Zero(),
                         true, output, achieved, status, &b, 1.));
  EXPECT_GT(achieved.rot.y(), .1);
  EXPECT_NEAR(achieved.rot.x(), .30, 1.e-8);
  EXPECT_TRUE(status.relaxed);
  EXPECT_LE(.005 * achieved.rot.norm(), std::acos(-1.) / 180.);
  for (auto i : right) EXPECT_LE(std::abs(output[i] - dq[i]), .25 + 1.e-9);
  for (auto i : left) EXPECT_EQ(output[i], -9.);
  for (double speed : {0., .25, 1.5}) {
    target.rot.y() = speed;
    ASSERT_TRUE(fast.Solve(q, dq, rest, masked, j, target, Eigen::Vector3d::Zero(),
                           true, output, achieved, status, &b, 1.));
    EXPECT_FALSE(status.relaxed);
    EXPECT_NEAR(achieved.rot.y(), 0., 1.e-8);
  }
  target.rot.y() = 2.5;
  ASSERT_TRUE(fast.Solve(q, dq, rest, masked, j, target, Eigen::Vector3d::Zero(),
                         true, output, achieved, status, &b, 0.));
  EXPECT_FALSE(status.relaxed);
  EXPECT_NEAR(achieved.rot.y(), 0., 1.e-8);
}

TEST_F(Arm, BoundedWristTrackingBlendsRatesButDoesNotSlowTheBrake) {
  auto limits = MakeLimits();
  limits.angular = 10.;
  limits.accel.assign(14, 50.);
  limits.speed.assign(14, 4.);
  DifferentialIk solver(limits, right);
  ServoBounds bounds;
  bounds.interval.fill({-4., 4.});
  // Unit angular Jacobian on J5, with both speeds inside this tick's bounds.
  q[10] = rest[10] = 1.;  // Keep the elbow outside its damping zone.
  dq[11] = 2.8;
  target.rot.y() = 2.9;
  const auto step = [&](const ServoBounds* b) {
    return solver.Solve(q, dq, rest, masked, j, target, .005 * target.rot,
                        true, output, achieved, status, b, 1.);
  };
  ASSERT_TRUE(step(nullptr));
  EXPECT_NEAR(output[11], target.rot.y(), 1.e-4);
  ASSERT_TRUE(step(&bounds));
  EXPECT_GT(output[11], dq[11]);
  EXPECT_LT(output[11], target.rot.y() - .001);
  dq[11] = output[11];
  target.rot.setZero();
  ASSERT_TRUE(step(&bounds));
  EXPECT_NEAR(output[11], dq[11] - .25, 1.e-9);
}


TEST_F(Arm, FastTurnCanImproveAnAlreadyFeasibleExactDirection) {
  // J5 cannot produce any more X. J6 still has travel in Y. A strictly
  // collinear solution can achieve only 70% on both axes.
  auto limits = MakeLimits();
  limits.angular = 10.;
  limits.linear = 2.;
  limits.accel.assign(14, 50.);
  limits.speed.assign(14, 4.);
  DifferentialIk solver(limits, right);
  q[10] = rest[10] = 1.;
  j.setZero();
  j(3, 4) = j(4, 5) = 1.;
  dq[11] = 1.4;
  dq[12] = 1.6;
  ServoBounds limits_now;
  limits_now.interval.fill({-4., 4.});
  limits_now.interval[4].second = 1.4;
  target.rot = {2., 2., 0.};
  ASSERT_TRUE(solver.Solve(q, dq, rest, masked, j, target, .005 * target.rot,
                           true, output, achieved, status, &limits_now, 1.));
  EXPECT_TRUE(status.relaxed);
  EXPECT_GT(status.scale, .7);
  EXPECT_NEAR(achieved.rot.x(), 1.4, 1.e-8);
  EXPECT_GT(achieved.rot.y(), 1.4);
  EXPECT_LE(achieved.rot.y(), dq[12] + .25 + 1.e-9);
  EXPECT_LE(.005 * (achieved.rot - target.rot).norm(), std::acos(-1.) / 180.);
  for (auto i : left) EXPECT_EQ(output[i], -9.);
}

TEST_F(Arm, WritesOnlyActiveArmAndHonorsAcceleration) {
  target.vel.x() = 0.08;
  ASSERT_TRUE(solve());
  for (auto i : left) EXPECT_EQ(output[i], -9.);
  EXPECT_GT(output[7], 0.);
  EXPECT_NEAR(output[7], achieved.vel.x(), 1e-10);
  for (auto i : right) EXPECT_LE(std::abs(output[i]), l.accel[i] * l.dt + 1e-9);
  EXPECT_GT(status.scale, 0.);
  EXPECT_LE(status.scale, 1.);
}

TEST_F(Arm, LiveBoundsConstrainOnlyRequestedJoint) {
  ServoBounds b;
  b.interval.fill({-.1, .1});
  b.interval[0] = {-.1, .0008};
  auto with_bounds = [&](bool servo = true) {
    return ik.Solve(q, dq, rest, masked, j, target, Eigen::Vector3d::Zero(),
                    servo, output, achieved, status, &b);
  };
  target.vel = {.04, 0., 0.};
  target.rot = {0., .04, 0.};
  ASSERT_TRUE(with_bounds());
  EXPECT_LE(output[7], .0008 + 1.e-9);
  EXPECT_GT(output[11], .001);
  for (auto i : left) EXPECT_EQ(output[i], -9.);
  dq[7] = .01;
  b.interval[0] = {0., 0.};
  target = {};
  ASSERT_TRUE(with_bounds());
  EXPECT_NEAR(output[7], .007, 1.e-9);
  dq[7] = 0.;
  b.interval[0] = {-.1, .1};
  b.brake[0] = -.4;
  ASSERT_TRUE(with_bounds(false));
  EXPECT_NEAR(output[7], -.003, 1.e-9);
  ASSERT_TRUE(with_bounds());
  EXPECT_NEAR(output[7], 0., 1.e-9);
  const auto saved = output;
  b.interval[5] = {.1, .2};
  EXPECT_FALSE(with_bounds());
  b.interval[5] = {-1., std::numeric_limits<double>::quiet_NaN()};
  EXPECT_FALSE(with_bounds());
  EXPECT_EQ(output, saved);
}

TEST_F(Arm, VelocityModeAndMask) {
  target.vel.x() = 0.001;
  ASSERT_TRUE(solve(false));
  EXPECT_NEAR(achieved.vel.x(), target.vel.x() * status.scale, 1e-9);
  EXPECT_GT(status.scale, 0.);
  masked.insert(7);
  ASSERT_TRUE(solve());
  EXPECT_NEAR(output[7], 0., 1e-9);
}

TEST_F(Arm, ElbowNearZeroOnlyAllowsRetraction) {
  q[10] = rest[10] = -0.01;
  target.rot.x() = 0.02;
  ASSERT_TRUE(solve());
  EXPECT_LE(output[10], 1e-9);
  target.rot.x() = -0.02;
  ASSERT_TRUE(solve());
  EXPECT_LT(output[10], -1e-6);
}

TEST_F(Arm, NearUpperBoundRespectsStoppingDistance) {
  q[7] = rest[7] = 3. - 3. * std::acos(-1.) / 180. - 1.e-6;
  target.vel.x() = 0.1;
  ASSERT_TRUE(solve());
  EXPECT_LE(output[7] * l.dt, 1.e-6 + 1.e-9);
  dq[7] = 0.1;
  const auto before = output;
  EXPECT_FALSE(solve());
  EXPECT_EQ(output, before);
}

TEST_F(Arm, BrakesToZeroAtRankLoss) {
  j.setZero();
  dq[7] = 0.01;
  for (int k = 0; k < 4; ++k) {
    ASSERT_TRUE(solve());
    EXPECT_NEAR(output[7], std::max(0., dq[7] - l.dt * l.accel[7]), 1.e-10);
    EXPECT_EQ(status.scale, 0.);
    EXPECT_EQ(status.sigma_min, 0.);
    dq[7] = output[7];
  }
  EXPECT_EQ(dq[7], 0.);
}

TEST_F(Arm, InvalidSamplesNeverOverwriteJointOutput) {
  auto original = output;
  q[13] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(solve());
  q[13] = 0.;
  target.vel.y() = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(solve());
  target.vel.setZero();
  j(2, 1) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(solve());
  j.resize(6, 8);
  EXPECT_FALSE(solve());
  EXPECT_EQ(output, original);
}
}  // namespace
}  // namespace coarm7_dik
