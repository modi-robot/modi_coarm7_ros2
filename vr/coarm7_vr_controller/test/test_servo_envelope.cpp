#include <gtest/gtest.h>

#include "servo_envelope.hpp"
namespace coarm7_vr_controller {
namespace {
using Arms = ServoEnvelope::Active;
constexpr Arms both{true, true}, none{}, left{true, false}, right{false, true};
struct EnvelopeTest : testing::Test {
  ServoEnvelope e;
  PendingFeedback pending;
  ServoEnvelope::V q = ServoEnvelope::V(14), dq = ServoEnvelope::V(14);
  ServoEnvelope::V measured = ServoEnvelope::V(14), v = ServoEnvelope::V(14);
  ServoEnvelope::V a = ServoEnvelope::V(14, kOsAccel);
  coarm7_kinematics::ServoBounds step(Arms active, Arms released = {}) {
    pending.observe(q, measured, true);
    e.observe(measured, v);
    return e.bounds(active, q, dq, measured, v, a, pending, released);
  }
  void live() {
    step(both);
    for (int t = 1; t < 9; ++t) {
      v[1] = v[8] = .2;
      q[1] = q[8] = t * .004;
      measured[1] = measured[8] = t * .001;
      step(both);
    }
  }
};
TEST(ServoEnvelope, StopPreviewKeepsIndependentCommandsAndReversals) {
  const Eigen::Vector3d x = Eigen::Vector3d::UnitX();
  const Eigen::Vector3d z = Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  coarm7_dik::Twist step(.02 * x, .07 * z);
  ServoEnvelope::project_stop(.08 * x, zero, zero, step);
  EXPECT_TRUE(step.vel.isZero());
  EXPECT_NEAR(step.rot.z(), .07, 1.e-12);
  step = {.02 * x, .07 * z};
  ServoEnvelope::project_stop(zero, .5 * z, zero, step);
  EXPECT_NEAR(step.vel.x(), .02, 1.e-12);
  EXPECT_TRUE(step.rot.isZero());
  step = {-.02 * x, -.07 * z};
  ServoEnvelope::project_stop(.08 * x, .5 * z, zero, step);
  EXPECT_NEAR(step.vel.x(), -.02, 1.e-12);
  EXPECT_NEAR(step.rot.z(), -.07, 1.e-12);
}

TEST(ServoEnvelope, WristSweepUsesOnlyItsOwnProjectedFlangeTravel) {
  const Eigen::Vector3d x = Eigen::Vector3d::UnitX();
  const Eigen::Vector3d y = Eigen::Vector3d::UnitY();
  const Eigen::Vector3d z = Eigen::Vector3d::UnitZ();
  coarm7_dik::Twist step(.02 * y, .07 * z);
  ServoEnvelope::project_stop(.08 * x, Eigen::Vector3d::Zero(), .1 * y, step);
  EXPECT_NEAR(step.vel.y(), .02, 1.e-12);
  EXPECT_TRUE(step.rot.isZero());
  step.rot = -.07 * z;
  ServoEnvelope::project_stop(.08 * x, Eigen::Vector3d::Zero(), .1 * y, step);
  EXPECT_NEAR(step.rot.z(), -.07, 1.e-12);
}

TEST_F(EnvelopeTest, NeedsEncoderProgressAndMatchingVelocity) {
  step(both);
  for (int t = 0; t < 24; ++t) {
    q[0] = q[7] = .035;
    v[0] = .7;
    v[7] = -.2;
    measured[7] = .0005 * t;
    const auto b = step(both);
    EXPECT_DOUBLE_EQ(e.guard()[0], kFollowError);
    EXPECT_DOUBLE_EQ(e.guard()[7], kFollowError);
    EXPECT_LE(b[0].interval[0].second, stop_speed(kPlanLead - .035, kOsAccel));
  }
  v[7] = .2;
  measured[7] += .001;
  step(both);
  EXPECT_DOUBLE_EQ(e.guard()[7], kFollowError);
}
TEST_F(EnvelopeTest, ReleaseTapersTheFinalCorrectionBeforeTheEncoder) {
  live();
  ASSERT_LT(step(left, right)[1].brake[1], 0.);
  const double gap = .0008 + v[8] * (ServoEnvelope::reserve + kTick);
  measured[8] = q[8] - gap - .0004;
  auto b = step(left);
  EXPECT_NEAR(b[1].brake[1], -.0004 / (ServoEnvelope::window * kTick), 1.e-10);
  EXPECT_DOUBLE_EQ(b[0].brake[1], 0.);
  measured[8] += .0005;
  EXPECT_DOUBLE_EQ(step(left)[1].brake[1], 0.);
}

TEST_F(EnvelopeTest, ExplicitOneSidedReleaseAndNoReopening) {
  live();
  auto b = step(left, right);
  EXPECT_LT(b[1].brake[1], 0.);
  EXPECT_DOUBLE_EQ(b[0].brake[1], 0.);
  EXPECT_DOUBLE_EQ(b[1].brake[0], 0.);
  EXPECT_DOUBLE_EQ(e.guard()[1], ServoEnvelope::max_lead);
  measured[8] = q[8];
  b = step(left, right);
  EXPECT_DOUBLE_EQ(b[1].brake[1], 0.);
  measured[8] -= .01;
  b = step(left, right);
  EXPECT_DOUBLE_EQ(b[1].brake[1], 0.);
  e.cancel();
  EXPECT_FALSE(e.engaged());
}
TEST_F(EnvelopeTest, ExpiryCannotInitiateRetraction) {
  live();
  for (int k = 0; k < 30; ++k) {
    auto b = step(none);
    for (auto& arm : b)
      for (double u : arm.brake) EXPECT_DOUBLE_EQ(u, 0.);
  }
}
TEST_F(EnvelopeTest, LossOfLeasePreservesRemainingBrakingDistance) {
  live();
  q[1] = measured[1] + .035;
  dq[1] = .95;
  e.finish(q, dq, a, pending);
  e.cancel();
  EXPECT_DOUBLE_EQ(e.hard(1), ServoEnvelope::max_lead);
  EXPECT_DOUBLE_EQ(e.hard(0), kFollowError);
  const auto b = step(none);
  EXPECT_DOUBLE_EQ(b[0].brake[1], 0.);
}
TEST_F(EnvelopeTest, BoundedReleaseAndReset) {
  live();
  EXPECT_DOUBLE_EQ(e.guard()[0], kFollowError);
  q[1] = .061;
  e.finish(q, dq, a, pending);
  EXPECT_DOUBLE_EQ(e.hard(1), ServoEnvelope::max_lead);
  for (int k = 0; k < ServoEnvelope::brake_ticks + 5; ++k) {
    auto b = step(none, both);
    for (auto& arm : b)
      for (double u : arm.brake)
        EXPECT_LE(std::abs(u), ServoEnvelope::retreat_rate);
    if (k >= ServoEnvelope::brake_ticks) EXPECT_DOUBLE_EQ(b[0].brake[1], 0.);
  }
  EXPECT_FALSE(e.engaged());
  e.reset();
  EXPECT_DOUBLE_EQ(e.hard(1), kFollowError);
}
TEST_F(EnvelopeTest, DriveModeRequiresMotionAndLimitsOneAxisAtATime) {
  const ServoEnvelope::V room(14, .25);
  live();
  auto plan = [&]() {
    pending.observe(q, measured, true);
    e.observe(measured, v);
    return e.bounds(both, q, dq, measured, v, a, pending, {}, &room);
  };
  q[0] = .039;
  measured[1] += .001;
  auto b = plan();
  EXPECT_LE(b[0].interval[0].second,
            stop_speed(kPlanLead - .039, kOsAccel) + 1.e-9);
  EXPECT_GT(b[0].interval[1].second, 3.);
  v[1] = 0.;
  measured[8] += .001;
  b = plan();
  EXPECT_LT(b[0].interval[1].second, 2.);
  EXPECT_GT(b[1].interval[1].second, 3.);
  // A stuck encoder with stale nonzero velocity must not reopen the budget.
  v[1] = 1.;
  for (int i = 0; i < ServoEnvelope::window + 1; ++i) b = plan();
  EXPECT_LT(b[0].interval[1].second, 2.);
}
TEST_F(EnvelopeTest, ReversalMayUnwindButMustReserveBothStops) {
  const ServoEnvelope::V room(14, .25);
  auto plan = [&]() {
    pending.observe(q, measured, true);
    e.observe(measured, v);
    return e.bounds(both, q, dq, measured, v, a, pending, {}, &room);
  };
  plan();
  for (int k = 1; k <= 10; ++k) {
    q[0] = .01 * k;
    q[7] = -q[0];
    v[0] = .4;
    v[7] = -.4;
    measured[0] = .002 * k;
    measured[7] = -measured[0];
    plan();
  }
  // The encoder is still moving out. The old peak is 0.05 rad away.
  // Returning towards the encoder must not be blocked by the startup limit.
  q[0] = .05;
  q[7] = -.05;
  const auto b = plan();
  const double back = -b[0].interval[0].first;
  EXPECT_GT(back, 0.);
  EXPECT_NEAR(back, b[1].interval[0].second, 1.e-10);
  EXPECT_LE(back, stop_speed(kPlanLead + .03, kOsAccel) + 1.e-10);
  EXPECT_LE(back, stop_speed(.25 - .05, kOsAccel) + 1.e-10);
  // A stopped encoder cannot grant unconfirmed travel beyond kPlanLead.
  measured[0] = .02;
  q[0] = .02 - kPlanLead;
  v[0] = 0.;
  EXPECT_NEAR(plan()[0].interval[0].first, 0., 1.e-10);
}

TEST_F(EnvelopeTest, ResponseBudgetContinuousAtNoiseFloor) {
  const ServoEnvelope::V room(14, .25);
  auto plan = [&]() {
    pending.observe(q, measured, true);
    e.observe(measured, v);
    return e.bounds(both, q, dq, measured, v, a, pending, {}, &room);
  };
  for (int k = 0; k < 6; ++k) plan();
  q[0] = measured[0] = .001;
  v[0] = .004;
  const double floor = plan()[0].interval[0].second;
  v[0] += .000001;
  const double near = plan()[0].interval[0].second;
  EXPECT_GE(near, floor);
  EXPECT_LT(near - floor, .001);
}

TEST(ServoEnvelope, StopForecastCountsOnlyRemainingDiscreteSteps) {
  for (double accel : {8., kOsAccel}) {
    const double dv = kTick * accel;
    for (double rate : {0., .3 * dv, dv, 2. * dv, 2.75 * dv, 3.5}) {
      double total = 0.;
      for (double u = rate - dv; u > 0.; u -= dv) total += u * kTick;
      EXPECT_NEAR(ServoEnvelope::remaining_travel(rate, accel), total, 1.e-12);
      EXPECT_NEAR(ServoEnvelope::remaining_travel(-rate, accel), -total, 1.e-12);
    }
  }
}

TEST_F(EnvelopeTest, LateDriveResponseRequiresContinuousProofAndRelease) {
  const ServoEnvelope::V room(14, .25);
  auto plan = [&](Arms active, Arms released = {}) {
    pending.observe(q, measured, true);
    e.observe(measured, v);
    return e.bounds(active, q, dq, measured, v, a, pending, released, &room);
  };
  for (int k = 0; k < 4; ++k) {
    e.reset();
    pending.reset();
    q[0] = measured[0] = v[0] = dq[0] = 0.;
    plan(both);
    q[0] = .035;
    for (int n = 0; n <= ServoEnvelope::startup_ticks; ++n) plan(both);
    EXPECT_DOUBLE_EQ(e.guard()[0], kFollowError);
    v[0] = .2;
    for (int n = 0; n <= ServoEnvelope::window; ++n) {
      if (k != 2) measured[0] += .001;
      dq[0] = k == 1 && n == 2 ? -.1 : .1;
      auto b = plan(both);
      EXPECT_DOUBLE_EQ(b[0].brake[0], 0.);
    }
    measured[0] += .001;
    if (k == 3) e.cancel();
    const auto stop = plan(right, k == 3 ? none : left);
    if (k == 0)
      EXPECT_LT(stop[0].brake[0], 0.);
    else
      EXPECT_DOUBLE_EQ(stop[0].brake[0], 0.);
    EXPECT_DOUBLE_EQ(stop[1].brake[0], 0.);
  }
}

}  // namespace
}  // namespace coarm7_vr_controller
