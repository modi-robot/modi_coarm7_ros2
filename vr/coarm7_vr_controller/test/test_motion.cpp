#include <gtest/gtest.h>

#include <deque>
#include <fstream>
#include <iterator>
#include <limits>
#include <stdexcept>

#include "joint_request.hpp"

namespace coarm7_vr_controller {
namespace {
using namespace std::chrono_literals;
constexpr Flags both{true, true};
constexpr Flags left{true, false};

Frame home(int64_t id, Flags arms = both) {
  Frame f;
  f.home_id = f.stamp = f.source_stamp = id;
  f.deadline = Clock::time_point(std::chrono::nanoseconds(id)) + 50ms;
  f.home = arms;
  for (int i = 0; i < 14; ++i)
    if (arms[i / 7])
      f.home_position[i] = kHomeDegrees[i] * std::acos(-1.) / 180.;
  return f;
}
Frame refresh(int64_t id, int64_t now) {
  Frame f;
  f.home_id = id;
  f.stamp = f.source_stamp = now;
  f.deadline = Clock::time_point(std::chrono::nanoseconds(now)) + 50ms;
  return f;
}
TEST(JointRequest, PermissionOnlyCannotStartOrResume) {
  JointRequest gate;
  const Clock::time_point t = Clock::time_point(1s);
  auto first = home(1000000000);
  auto next = refresh(first.home_id, 1010000000);
  EXPECT_FALSE(gate.accept(next, t, true, both));
  ASSERT_TRUE(gate.accept(first, t, true, both));
  ASSERT_TRUE(gate.accept(next, t + 10ms, true, both));
  EXPECT_EQ(next.home_position, first.home_position);
  EXPECT_EQ(next.home, first.home);
  auto later = refresh(first.home_id, 1020000000);
  gate.cancel();
  EXPECT_FALSE(gate.accept(later, t + 20ms, true, both));
  EXPECT_FALSE(gate.accept(first, t + 20ms, true, both));
}
TEST(JointRequest, RejectsStaleOrReplacedGoalsAndWrongArms) {
  JointRequest gate;
  const Clock::time_point t = Clock::time_point(1s);
  auto first = home(1000000000);
  EXPECT_FALSE(gate.accept(first, t, true, left));
  ASSERT_TRUE(gate.accept(first, t, true, both));
  auto replacement = first;
  replacement.stamp += 10000000;
  replacement.source_stamp = replacement.stamp;
  replacement.home_position[4] = 0.;
  EXPECT_FALSE(gate.accept(replacement, t + 10ms, true, both));
  auto late = refresh(first.home_id, 1050000000);
  EXPECT_FALSE(gate.accept(late, t + 50ms, true, both));
}
std::string model() {
  std::ifstream file(COARM7_TEST_URDF);
  if (!file) throw std::runtime_error("Missing CoArm7 model");
  return std::string(std::istreambuf_iterator<char>(file), {});
}
coarm7_dik::Limits limits() {
  coarm7_dik::Limits l{.005, 5.36733, 18.83315, {}, {}, {}};
  for (int i = 0; i < 14; ++i) {
    l.position.emplace_back(-3., 3.);
    l.speed.push_back(i % 7 < 4 ? 3.560472 : 4.084070);
    l.accel.push_back(kOsAccel);
  }
  return l;
}
struct NativeMotion : testing::Test {
  // The mock xacro has gripper TCPs, so load the OS Fake profile.
  // The bare 14-axis profile runs in the recorded flange replay.
  Motion motion{model(),
                limits(),
                Joints(14, kOsAccel),
                Joints(14, -3.),
                Joints(14, 3.),
                false,
                true,
                both};
  Feedback fb;
  Frame frame;
  Clock::time_point now{1s};
  void SetUp() override {
    fb.position = {0, -.5, 0, -1, 0, .4, 0, 0, .5, 0, 1, 0, -.4, 0};
    motion.reset(1, fb, frame);
  }
  void tick(bool valid = true) {
    ASSERT_TRUE(motion.sample(fb));
    frame.stamp = frame.source_stamp =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            now.time_since_epoch())
            .count();
    frame.deadline = now + 50ms;
    motion.update(frame, fb, now, valid);
    ASSERT_FALSE(motion.fault());
    for (int i = 0; i < 14; ++i) {
      const double v = (motion.command()[i] - fb.position[i]) / .005;
      EXPECT_LE(std::abs(v - fb.velocity[i]), .005 * kOsAccel + 1.e-8);
      fb.velocity[i] = v;
    }
    fb.position = motion.command();
    now += 5ms;
  }
};
TEST_F(NativeMotion, JointRequestSurvivesMeasuredStartNoiseButNotCancel) {
  for (bool cancel : {false, true}) {
    // Exercise the trial code path with an in-memory URDF and feedback only.
    Motion m(model(), limits(), Joints(14, kOsAccel), Joints(14, -3.),
             Joints(14, 3.), true, true, both, false, Joints(14, .3), true, true);
    JointRequest gate;
    auto input = home(1000000000, left);
    auto start = Clock::time_point(1s);
    fb.velocity.assign(14, 0.);
    m.reset(1, fb, Frame{});
    ASSERT_TRUE(gate.accept(input, start, true, both));
    fb.velocity[5] = .002322;
    m.update(input, fb, start, true);
    EXPECT_EQ(m.mode(), Motion::Mode::joint);
    EXPECT_EQ(m.tracking(), Flags{});
    EXPECT_EQ(m.command(), fb.position);
    fb.velocity[5] = 0.;
    for (int i = 1; i <= 2; ++i) {
      m.update(input, fb, start + 5ms * i, !cancel);
      EXPECT_EQ(m.tracking(), Flags{});
      EXPECT_EQ(m.command(), fb.position);
    }
    auto renewal = refresh(input.home_id, input.stamp + 15000000);
    ASSERT_TRUE(gate.accept(renewal, start + 15ms, true, both));
    m.update(renewal, fb, start + 15ms, true);
    EXPECT_FALSE(m.fault());
    EXPECT_EQ(m.tracking(), cancel ? Flags{} : left);
    EXPECT_EQ(m.command() == fb.position, cancel);
  }
}

TEST_F(NativeMotion, OnlyConfirmedServoExpiryIsRecoverable) {
  frame.active = left;
  frame.anchor = {1, 0};
  tick();
  ASSERT_TRUE(motion.tracking()[0]);
  const auto expired = frame.stamp;
  now = frame.deadline;
  motion.update(frame, fb, now, true);
  EXPECT_EQ(motion.expired_target(), expired);
  EXPECT_FALSE(motion.tracking()[0]);
  now += 5ms;
  tick();
  EXPECT_EQ(motion.expired_target(), expired);
  EXPECT_FALSE(motion.tracking()[0]);
  tick(false);  // scene invalidation supersedes the old reason
  EXPECT_EQ(motion.expired_target(), 0);
  tick();
  EXPECT_EQ(motion.expired_target(), 0);
  EXPECT_FALSE(motion.tracking()[0]);
  ++frame.anchor[0];
  tick();
  ASSERT_TRUE(motion.tracking()[0]);
  frame.active = {};
  ++frame.stop_generation;
  tick();
  EXPECT_FALSE(motion.tracking()[0]);
  EXPECT_EQ(motion.expired_target(), 0);
}

TEST_F(NativeMotion, CoalescedGapIsReportedOnlyForContinuousPlausibleHands) {
  for (int reason = 0; reason < 6; ++reason) {
    frame = {};
    frame.active = both;
    frame.anchor = {1, 1};
    frame.client_ms = 100.;
    motion.reset(1, fb, Frame{});
    tick();
    const auto prior = frame.stamp;
    ASSERT_EQ(motion.tracking(), both);
    // Captured Fake incident: late update, intermediate target overwritten.
    now += 47400us;
    frame.client_ms += 41.8;
    if (reason == 1) frame.tcp[0].translation().x() = .16;
    if (reason == 2) frame.client_ms = 90.;
    if (reason == 3) frame.active = {};
    if (reason == 4) now += 50ms;
    tick(reason != 5);
    EXPECT_EQ(motion.expired_target(), reason == 0 ? prior : 0);
    EXPECT_EQ(motion.tracking(), Flags{});
  }
}

TEST_F(NativeMotion, StopAckRequiresThreeBoundedMeasuredSamples) {
  ++frame.stop_generation;
  tick();
  EXPECT_FALSE(motion.settled());
  tick();
  EXPECT_FALSE(motion.settled());
  tick();
  EXPECT_TRUE(motion.settled());
  fb.position[11] += .006;
  motion.update(frame, fb, now, true);
  EXPECT_FALSE(motion.settled());
  fb.position = motion.command();
  fb.velocity[6] = .101;
  motion.update(frame, fb, now + 5ms, true);
  EXPECT_FALSE(motion.settled());
  fb.velocity[6] = .075;
  for (int i = 2; i <= 4; ++i) {
    motion.update(frame, fb, now + i * 5ms, true);
    EXPECT_EQ(motion.settled(), i == 4);
  }
  motion.update(frame, fb, now + 25ms, false);
  EXPECT_FALSE(motion.settled());
  for (int i = 1; i <= 5; ++i) {
    motion.update(frame, fb, now + 25ms + i * 10us, true);
    EXPECT_FALSE(motion.settled());
  }
}

TEST_F(NativeMotion, ARejectedSolveBrakesOnlyThatSideAndWaitsForFreshInput) {
  frame.active = both;
  frame.anchor = {1, 1};
  tick();
  frame.tcp[0].translation().z() = .001;
  frame.tcp[1].translation().z() = .001;
  const auto start = fb.position;
  motion.fail_once(0);
  tick();
  ASSERT_EQ(motion.tracking(), both);
  ASSERT_EQ(motion.report().ik_rejections[0], 1u);
  for (int i=0; i<7; ++i) EXPECT_DOUBLE_EQ(start[i], fb.position[i]);
  EXPECT_NE(start, fb.position);
  for (int repeat=0; repeat<3; ++repeat) {
    ASSERT_TRUE(motion.sample(fb));
    motion.update(frame, fb, now, true);
    for (int i=0; i<7; ++i) EXPECT_DOUBLE_EQ(start[i], motion.command()[i]);
    for (int i=0; i<14; ++i)
      fb.velocity[i] = (motion.command()[i] - fb.position[i]) / .005;
    fb.position = motion.command();
    now += 5ms;
  }
  EXPECT_EQ(motion.report().ik_rejections[0], 1u);
  frame.tcp[0].translation().z() += .001;
  tick();
  EXPECT_EQ(motion.tracking(), both);
  EXPECT_FALSE(std::equal(start.begin(), start.begin()+7, fb.position.begin()));
  EXPECT_EQ(motion.report().ik_rejections[1], 0u);
}

TEST_F(NativeMotion, RepeatedSolveFailuresLatchAndCannotReviveOnFreshPose) {
  frame.active = left;
  frame.anchor = {1, 0};
  tick();
  for (int i=0; i<2; ++i) {
    motion.fail_once(0);
    frame.tcp[0].translation().x() += .001;
    tick();
  }
  motion.fail_once(0);
  frame.tcp[0].translation().x() += .001;
  frame.stamp = frame.source_stamp += 5000000;
  frame.deadline = now + 50ms;
  motion.update(frame, fb, now, true);
  EXPECT_STREQ(motion.report().reason, "position_ik");
  EXPECT_EQ(motion.report().ik_rejections[0], 3u);
  EXPECT_EQ(motion.tracking(), Flags{});
  ++frame.anchor[0];
  frame.stamp = frame.source_stamp += 5000000;
  motion.update(frame, fb, now+5ms, true);
  EXPECT_EQ(motion.tracking(), Flags{});
}

TEST_F(NativeMotion, FailureDoesNotOverrideLeaseOrRelease) {
  for (const bool release : {true, false}) {
    frame.active = left;
    ++frame.anchor[0];
    tick();
    motion.fail_once(0);
    frame.tcp[0].translation().z() += .001;
    tick();
    if (release) {
      frame.active = {};
      tick();
    } else {
      now += 55ms;
      motion.update(frame, fb, now, true);
    }
    EXPECT_EQ(motion.tracking(), Flags{});
    frame.active = left;
    tick();
    EXPECT_EQ(motion.tracking(), Flags{});
  }
}

TEST_F(NativeMotion, CoalescedReleaseWinsOverANewGrip) {
  frame.active = both;
  frame.anchor = {1, 1};
  for (int k = 0; k < 12; ++k) {
    frame.tcp[0].translation().x() = .0015 * k;
    tick();
  }
  ASSERT_EQ(motion.mode(), Motion::Mode::servo);
  ASSERT_GT(std::abs(fb.velocity[3]), .001);
  ++frame.stop_generation;
  ++frame.anchor[0];
  tick();
  EXPECT_EQ(motion.tracking(), Flags{});
  for (int k = 0; k < 32; ++k) tick();
  EXPECT_EQ(motion.mode(), Motion::Mode::hold);
  EXPECT_EQ(motion.tracking(), Flags{});
  ++frame.anchor[0];
  tick();
  EXPECT_EQ(motion.tracking(), left);
}
TEST_F(NativeMotion, CancelledMoveCannotContinueWithSameID) {
  frame = home(1000000000, left);
  const auto right = fb.position[11];
  for (int i = 0; i < 50; ++i) tick();
  ASSERT_EQ(motion.mode(), Motion::Mode::joint);
  ASSERT_GT(fb.position[4], .005);
  EXPECT_EQ(fb.position[11], right);
  tick(false);
  EXPECT_EQ(motion.tracking(), Flags{});
  for (int i = 0; i < 25; ++i) tick();
  EXPECT_EQ(motion.mode(), Motion::Mode::hold);
  const auto held = fb.position;
  for (int i = 0; i < 50; ++i) tick();
  EXPECT_EQ(fb.position, held);
  frame = home(frame.stamp + 5000000, left);
  tick();
  EXPECT_EQ(motion.mode(), Motion::Mode::joint);
}

TEST_F(NativeMotion, WristModeHandsBrakeAndHomeStillUsesJointSpace) {
  EXPECT_THROW(
      Motion(model(), limits(), Joints(14, kOsAccel), Joints(14, -3.),
             Joints(14, 3.), false, false, both, false, {}, true),
      std::invalid_argument);
  Motion wrist(model(), limits(), Joints(14, kOsAccel), Joints(14, -3.),
               Joints(14, 3.), false, true, both, false, {}, true);
  wrist.reset(1, fb, frame);
  auto go = [&](bool valid) {
    ASSERT_TRUE(wrist.sample(fb));
    frame.stamp = frame.source_stamp =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            now.time_since_epoch())
            .count();
    frame.client_ms = frame.stamp * 1.e-6;
    frame.deadline = now + 50ms;
    wrist.update(frame, fb, now, valid);
    ASSERT_FALSE(wrist.fault());
    for (int j = 0; j < 14; ++j) {
      const double speed = (wrist.command()[j] - fb.position[j]) / .005;
      EXPECT_LE(std::abs(speed - fb.velocity[j]), kOsAccel * .005 + 1.e-8);
      fb.velocity[j] = speed;
      if (j >= 7) EXPECT_EQ(wrist.command()[j], fb.position[j]);
    }
    fb.position = wrist.command();
    now += 5ms;
  };
  frame.active = left;
  frame.anchor = {1, 0};
  const auto initial = fb.position;
  for (int k = 0; k < 20; ++k) {
    frame.tcp[0].linear() =
        Eigen::AngleAxisd(.004 * k, Eigen::Vector3d::UnitX())
            .toRotationMatrix();
    go(true);
  }
  EXPECT_EQ(wrist.tracking(), left);
  EXPECT_NE(fb.position, initial);
  for (int j = 7; j < 14; ++j) EXPECT_EQ(fb.position[j], initial[j]);
  for (int k = 0; k < 28; ++k) go(false);
  ASSERT_EQ(wrist.mode(), Motion::Mode::hold);
  const auto held = fb.position;
  for (int k = 0; k < 10; ++k) go(true);
  EXPECT_EQ(fb.position, held);
  frame = home(frame.stamp + 5000000, left);
  go(true);
  EXPECT_EQ(wrist.mode(), Motion::Mode::joint);
  EXPECT_EQ(wrist.tracking(), left);
}

TEST_F(NativeMotion, RelativePoseTracksFromGripAndDoesNotFollowAfterRelease) {
  ASSERT_TRUE(motion.sample(fb));
  const auto start = fb.tcp[0];
  const auto q = fb.position;
  frame.active = left;
  frame.anchor[0] = 1;
  frame.tcp[0].translation() = Eigen::Vector3d(.19, .32, .28);
  frame.tcp[0].linear() =
      Eigen::AngleAxisd(.8, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Pose grip = frame.tcp[0];
  tick();
  for (int i = 0; i < 14; ++i) EXPECT_NEAR(fb.position[i], q[i], 1e-12);
  const Eigen::Vector3d step(.006, .002, -.004);
  for (int k = 1; k <= 180; ++k) {
    const double u = std::min(1., k / 30.);
    frame.tcp[0].translation() = grip.translation() + u * step;
    frame.tcp[0].linear() =
        Eigen::AngleAxisd(.04 * u, Eigen::Vector3d::UnitX()) * grip.linear();
    tick();
  }
  ASSERT_TRUE(motion.sample(fb));
  const auto expected =
      Eigen::AngleAxisd(.04, Eigen::Vector3d::UnitX()) * start.linear();
  EXPECT_LT((fb.tcp[0].translation() - start.translation() - step).norm(),
            .0004);
  EXPECT_LT(
      Eigen::AngleAxisd(fb.tcp[0].linear() * expected.transpose()).angle(),
      .002);
  for (int i = 7; i < 14; ++i) EXPECT_EQ(fb.position[i], q[i]);
  frame.active = {};
  for (int k = 0; k < 30; ++k) tick();
  EXPECT_EQ(motion.mode(), Motion::Mode::hold);
  const auto held = fb.position;
  frame.active = left;
  frame.tcp[0] = Pose::Identity();
  for (int k = 0; k < 20; ++k) tick();
  EXPECT_EQ(fb.position, held);
  ++frame.anchor[0];
  for (int k = 0; k < 15; ++k) tick();
  EXPECT_EQ(motion.tracking(), left);
  for (int i = 0; i < 14; ++i) EXPECT_NEAR(fb.position[i], held[i], 1e-10);
}

TEST_F(NativeMotion, RelativePoseFreshnessAndIndependentArms) {
  frame.active = both;
  frame.anchor = {1, 1};
  for (int k = 0; k < 20; ++k) {
    frame.tcp[0].translation().z() = .001 * k;
    frame.tcp[1].translation().z() = .001 * k;
    tick();
  }
  ASSERT_EQ(motion.tracking(), both);
  // Reject only the jumped arm, brake it while the other side continues.
  frame.tcp[0].translation().x() += .18;
  for (int k = 0; k < 30; ++k) {
    frame.tcp[1].translation().z() += .00035;
    tick();
  }
  EXPECT_EQ(motion.tracking(), (Flags{false, true}));
  const auto stopped = fb.position;
  for (int k = 0; k < 20; ++k) {
    frame.tcp[1].translation().z() += .00035;
    tick();
  }
  for (int j = 0; j < 7; ++j) EXPECT_NEAR(fb.position[j], stopped[j], 1e-12);
  EXPECT_NE(fb.position, stopped);
  // A stale frame never restarts a grip, even when fresh frames resume.
  now += 55ms;
  motion.update(frame, fb, now, true);
  EXPECT_FALSE(motion.fault());
  EXPECT_EQ(motion.tracking(), Flags{});
  for (int i = 0; i < 14; ++i)
    fb.velocity[i] = (motion.command()[i] - fb.position[i]) / .005;
  fb.position = motion.command();
  for (int k = 0; k < 40; ++k) tick();
  EXPECT_EQ(motion.mode(), Motion::Mode::hold);
  EXPECT_EQ(motion.tracking(), Flags{});
  ++frame.anchor[1];
  tick();
  EXPECT_EQ(motion.tracking(), (Flags{false, true}));
  tick(false);
  EXPECT_EQ(motion.tracking(), Flags{});
}

TEST_F(NativeMotion, RelativePoseAnchorRollsOverOnlyAfterBraking) {
  frame.active = left;
  frame.anchor[0] = 1;
  for (int i = 0; i < 20; ++i) {
    frame.tcp[0].translation().z() = .002 * i;
    tick();
  }
  ++frame.stop_generation;
  ++frame.anchor[0];
  frame.tcp[0].translation().z() = .2;
  for (int i = 0; i < 40; ++i) tick();
  EXPECT_EQ(motion.mode(), Motion::Mode::hold);
  EXPECT_EQ(motion.tracking(), Flags{});
  const auto hold = fb.position;
  for (int i = 0; i < 30; ++i) tick();
  EXPECT_EQ(fb.position, hold);
}

TEST_F(NativeMotion, WristPoseReleaseDoesNotPullShoulderToGripOrigin) {
  Motion wrist(model(), limits(), Joints(14, kOsAccel), Joints(14, -3.),
               Joints(14, 3.), false, true, both, false, {}, true);
  wrist.reset(1, fb, frame);
  const auto start = fb.position;
  frame.active = both;
  frame.anchor = {1, 1};
  auto step = [&](bool valid) {
    ASSERT_TRUE(wrist.sample(fb));
    frame.stamp = frame.source_stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
        now.time_since_epoch()).count();
    frame.deadline = now + 50ms;
    wrist.update(frame, fb, now, valid);
    ASSERT_FALSE(wrist.fault());
    for (int i = 0; i < 14; ++i) {
      const double v = (wrist.command()[i] - fb.position[i]) / .005;
      EXPECT_LE(std::abs(v - fb.velocity[i]), .005 * kOsAccel + 1e-8);
      fb.velocity[i] = v;
    }
    fb.position = wrist.command();
    now += 5ms;
  };
  for (int k = 0; k < 80; ++k) {
    frame.tcp[0].translation().z() = k * .0006;
    frame.tcp[1].linear() =
        Eigen::AngleAxisd(k * .003, Eigen::Vector3d::UnitX()).toRotationMatrix();
    step(true);
  }
  const auto moving = fb.position;
  EXPECT_NE(moving, start);
  for (int k = 0; k < 40; ++k) step(false);
  EXPECT_EQ(wrist.tracking(), Flags{});
  const auto stopped = fb.position;
  EXPECT_NE(stopped, start);
  for (int k = 0; k < 40; ++k) step(true);
  EXPECT_EQ(wrist.tracking(), Flags{});
  EXPECT_EQ(fb.position, stopped);
  ++frame.anchor[0];
  ++frame.anchor[1];
  for (int k = 0; k < 15; ++k) step(true);
  EXPECT_EQ(wrist.tracking(), both);
  for (int i = 0; i < 14; ++i) EXPECT_NEAR(fb.position[i], stopped[i], 1.e-10);
}

TEST_F(NativeMotion, RelativePoseStalePacketsNeverReviveReleasedArm) {
  frame.active = left;
  frame.anchor[0] = 1;
  tick();
  frame.tcp[0].translation().x() = std::numeric_limits<double>::quiet_NaN();
  tick();
  EXPECT_EQ(motion.tracking(), Flags{});
  frame.tcp[0] = Pose::Identity();
  frame.tcp[0].translation().z() = -.005;
  tick();
  EXPECT_EQ(motion.tracking(), Flags{});
}

// Exercise the actual drive envelope with the test URDF's gripper frames.
// Only the encoder is delayed. Derive command acceleration from two issued
// commands, never from a command and an older encoder measurement.
struct DriveMotion : testing::Test {
  static constexpr double guard = .3;
  const coarm7_dik::Limits axes = limits();
  Motion motion{model(), axes, axes.accel, Joints(14, -3.), Joints(14, 3.),
                true, false, both, false, Joints(14, guard), true, true};
  Feedback fb;
  Frame frame;
  Clock::time_point now{1s};
  std::deque<Joints> encoder;
  Joints rate = Joints(14);

  void start(int delay) {
    fb.position = {0, -.5, 0, -1, 0, .4, 0, 0, .5, 0, 1, 0, -.4, 0};
    fb.velocity.assign(14, 0.);
    encoder.assign(delay, fb.position);
    motion.reset(1, fb, Frame{});
    frame.active = both;
    frame.anchor = {1, 1};
  }

  void tick(bool fresh = true, bool valid = true) {
    SCOPED_TRACE(now.time_since_epoch().count());
    for (int i = 0; i < 14; ++i)
      fb.velocity[i] = (encoder.front()[i] - fb.position[i]) / kTick;
    fb.position = encoder.front();
    encoder.pop_front();
    ASSERT_TRUE(motion.sample(fb));
    if (fresh) {
      frame.stamp = frame.source_stamp =
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              now.time_since_epoch()).count();
      frame.client_ms = frame.stamp * 1.e-6;
      frame.deadline = now + 50ms;
    }
    const Joints prior = motion.command();
    motion.update(frame, fb, now, valid);
    ASSERT_FALSE(motion.fault()) << motion.report().reason
                                 << " axis " << motion.report().axis;
    const auto &q = motion.command();
    for (int i = 0; i < 14; ++i) {
      SCOPED_TRACE(i);
      const double v = (q[i] - prior[i]) / kTick;
      ASSERT_TRUE(std::isfinite(q[i]));
      EXPECT_GE(q[i], axes.position[i].first);
      EXPECT_LE(q[i], axes.position[i].second);
      EXPECT_LE(std::abs(v), axes.speed[i] + 1.e-8);
      EXPECT_LE(std::abs(v - rate[i]), axes.accel[i] * kTick + 1.e-8);
      EXPECT_LE(std::abs(q[i] - fb.position[i]), guard + 1.e-8);
      rate[i] = v;
    }
    encoder.push_back(q);
    now += 5ms;
  }

  void turn(double angle) {
    for (auto &pose : frame.tcp)
      pose.linear() = Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitX())
                          .toRotationMatrix();
    ASSERT_NO_FATAL_FAILURE(tick());
  }

  // With no valid input or scene there is no permission to retract a lead.
  // Check every tick through zero, including delayed encoder catch-up.
  void brake_without_permission(bool scene) {
    for (int k = 0; k < 32; ++k) {
      const Joints before = rate;
      ASSERT_NO_FATAL_FAILURE(tick(false, scene));
      EXPECT_EQ(motion.tracking(), Flags{});
      for (int i = 0; i < 14; ++i) {
        EXPECT_GE(rate[i] * before[i], -1.e-10);
        EXPECT_LE(std::abs(rate[i]), std::abs(before[i]) + 1.e-8);
      }
    }
    EXPECT_EQ(motion.mode(), Motion::Mode::hold);
    const auto held = motion.command();
    for (int k = 0; k < 4; ++k) {
      // A new timestamp alone cannot reactivate either old grip.
      ASSERT_NO_FATAL_FAILURE(tick());
      EXPECT_EQ(motion.tracking(), Flags{});
      EXPECT_EQ(motion.command(), held);
    }
  }
};

TEST_F(DriveMotion, DelayedReversalRespectsBothArmsDriveLimits) {
  start(8);
  const auto initial = motion.command();
  for (int k = 0; k <= 32; ++k)
    ASSERT_NO_FATAL_FAILURE(turn(.006 * k));
  const auto peak = motion.command();
  for (int k = 31; k >= 0; --k) {
    ASSERT_NO_FATAL_FAILURE(turn(.006 * k));
    ASSERT_EQ(motion.tracking(), both);
  }
  for (int arm = 0; arm < 2; ++arm) {
    double dot = 0.;
    for (int i = 7 * arm; i < 7 * arm + 7; ++i)
      dot += (peak[i] - initial[i]) * (motion.command()[i] - peak[i]);
    EXPECT_LT(dot, -1.e-6) << "No reversal on arm " << arm;
  }
}

TEST_F(DriveMotion, SingleReleaseBrakesOnlyReleasedArmWithoutPullback) {
  start(4);
  for (int k = 0; k <= 32; ++k)
    ASSERT_NO_FATAL_FAILURE(turn(.005 * k));
  ASSERT_EQ(motion.tracking(), both);
  const auto at_release = motion.command();
  int fastest = 7;
  for (int i = 8; i < 14; ++i)
    if (std::abs(rate[i]) > std::abs(rate[fastest])) fastest = i;
  const double initial = rate[fastest];
  ASSERT_GT(std::abs(initial), .05);
  frame.active = left;
  for (int k = 1; k <= 32; ++k) {
    // The inactive pose still changes. It must not become a target.
    ASSERT_NO_FATAL_FAILURE(turn(.005 * (32 + k)));
    ASSERT_EQ(motion.tracking(), left);
    EXPECT_GE(initial * rate[fastest], -1.e-10);
  }
  const auto stopped = motion.command();
  double travel = 0.;
  for (int i = 0; i < 7; ++i) travel += std::abs(stopped[i] - at_release[i]);
  EXPECT_GT(travel, .001);
  for (int k = 1; k <= 12; ++k) {
    ASSERT_NO_FATAL_FAILURE(turn(.005 * (64 + k)));
    for (int i = 7; i < 14; ++i)
      EXPECT_NEAR(motion.command()[i], stopped[i], 1.e-10);
  }
}

TEST_F(DriveMotion, ExpiredTargetCannotRetractOrReengage) {
  start(8);
  for (int k = 0; k <= 32; ++k)
    ASSERT_NO_FATAL_FAILURE(turn(.009 * k));
  while (now < frame.deadline)
    ASSERT_NO_FATAL_FAILURE(tick(false));
  ASSERT_EQ(now, frame.deadline);
  ASSERT_EQ(motion.tracking(), both);
  ASSERT_NO_FATAL_FAILURE(brake_without_permission(true));
}

TEST_F(DriveMotion, LostSceneBrakesMovingJointsWithoutReversing) {
  start(8);
  for (int k = 0; k <= 32; ++k)
    ASSERT_NO_FATAL_FAILURE(turn(.009 * k));
  ASSERT_EQ(motion.tracking(), both);
  ASSERT_TRUE(std::any_of(rate.begin(), rate.end(),
                          [](double v) { return std::abs(v) > .3; }));
  ASSERT_NO_FATAL_FAILURE(brake_without_permission(false));
}

}  // namespace
}  // namespace coarm7_vr_controller
