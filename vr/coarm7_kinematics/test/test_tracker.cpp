#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>

#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

#include "coarm7_kinematics/tracker.hpp"

namespace coarm7_kinematics {
namespace {
const Joints home{0, -.5, 0, -1, 0, .4, 0, 0, .5, 0, 1, 0, -.4, 0};

std::string model() {
  std::ifstream f(COARM7_TEST_URDF);
  if (!f) throw std::runtime_error("Missing expanded robot model");
  return std::string(std::istreambuf_iterator<char>(f), {});
}

coarm7_dik::Limits limits() {
  coarm7_dik::Limits l{.005, .2, .5, {}, {}, {}};
  l.position.assign(14, {-4., 4.});  // Tracker must also respect URDF bounds.
  l.speed.assign(14, .5);
  l.accel.assign(14, .6);
  return l;
}

TEST(Tracker, RequiresCompleteChainsAndLimits) {
  auto urdf = model();
  for (const std::string token : {"L_4C2_ee_link_4", "R_joint3"}) {
    std::string broken = urdf;
    for (size_t p = 0; (p = broken.find(token, p)) != std::string::npos;)
      broken[p] = 'X';
    EXPECT_THROW(Tracker(broken, limits()), std::invalid_argument);
  }
  auto l = limits();
  l.accel.pop_back();
  EXPECT_THROW(Tracker(urdf, l), std::invalid_argument);
}

TEST(Tracker, BothTcpPosesMatchMoveItHome) {
  const auto xml = model();
  const auto urdf = urdf::parseURDF(xml);
  ASSERT_TRUE(urdf);
  const auto srdf = std::make_shared<srdf::Model>();
  ASSERT_TRUE(srdf->initFile(*urdf, COARM7_TEST_SRDF));
  const auto robot = std::make_shared<moveit::core::RobotModel>(urdf, srdf);
  const auto* both_arms = robot->getJointModelGroup("both_arms");
  ASSERT_NE(both_arms, nullptr);
  moveit::core::RobotState reference(robot);
  reference.setToDefaultValues();
  ASSERT_TRUE(reference.setToDefaultValues(both_arms, "home"));
  reference.update();

  Tracker tr(xml, limits());
  Poses p;
  ASSERT_TRUE(tr.fk(home, p));
  for (int arm = 0; arm < 2; ++arm) {
    const std::string side = arm == 0 ? "L" : "R";
    for (int joint = 0; joint < 7; ++joint) {
      EXPECT_NEAR(reference.getVariablePosition(side + "_joint" + std::to_string(joint + 1)),
                  home[arm * 7 + joint], 1.e-9);
    }
    const auto& expected = reference.getGlobalLinkTransform(side + "_4C2_ee_link_4");
    EXPECT_TRUE(p[arm].matrix().isApprox(expected.matrix(), 1.e-9));
  }
}

TEST(Tracker, WorldJacobiansAtBothToolOrigins) {
  Tracker tr(model(), limits());
  auto q = home;
  for (size_t i = 0; i < q.size(); ++i) q[i] += .1 * std::sin(double(i + 1));
  Jacobians j;
  ASSERT_TRUE(tr.jacobians(q, j));
  const double h = 1.e-6;
  for (int i = 0; i < 14; ++i) {
    auto before = q, after = q;
    before[i] -= h;
    after[i] += h;
    Poses a, b;
    ASSERT_TRUE(tr.fk(before, a));
    ASSERT_TRUE(tr.fk(after, b));
    const int arm = i / 7;
    const Eigen::AngleAxisd delta(b[arm].linear() *
                                  a[arm].linear().transpose());
    const Eigen::Vector3d linear =
        (b[arm].translation() - a[arm].translation()) / (2 * h);
    const Eigen::Vector3d angular = delta.angle() * delta.axis() / (2 * h);
    EXPECT_LT((j[arm].col(i % 7).head<3>() - linear).norm(), 1.e-8);
    EXPECT_LT((j[arm].col(i % 7).tail<3>() - angular).norm(), 1.e-8);
    EXPECT_TRUE(a[1 - arm].matrix().isApprox(b[1 - arm].matrix()));
  }
}

TEST(Tracker, AtomicOutputAndInvalidInputs) {
  Tracker tr(model(), limits());
  Poses goal;
  ASSERT_TRUE(tr.fk(home, goal));
  goal[0].translation().x() += .01;
  goal[1].linear()(0, 0) = std::numeric_limits<double>::quiet_NaN();
  Joints q(14, 42.), dq(14, 43.), zero(14, 0.);
  ASSERT_FALSE(tr.step(home, zero, home, goal, {true, true}, q, dq));
  EXPECT_EQ(q, Joints(14, 42.));
  EXPECT_EQ(dq, Joints(14, 43.));
  ASSERT_TRUE(tr.step(home, zero, home, goal, {true, false}, q, dq));
  for (int i = 7; i < 14; ++i) {
    EXPECT_EQ(q[i], home[i]);
    EXPECT_EQ(dq[i], 0.);
  }
  auto bad = home;
  bad[6] = 1.1;  // Joint 7 exceeds the URDF bound.
  EXPECT_FALSE(tr.step(bad, zero, home, goal, {true, false}, q, dq));
  EXPECT_FALSE(tr.step(home, zero, home, goal, {true, false}, q, q));
  EXPECT_FALSE(tr.step(home, Joints(13), home, goal, {true, false}, q, dq));
  EXPECT_FALSE(tr.fk(Joints(13), goal));
}

TEST(Tracker, SeparateBrakeOnlyDeceleratesTheReleasedArm) {
  auto l = limits();
  EXPECT_THROW(Tracker(model(), l, Joints(13, 2.)), std::invalid_argument);
  EXPECT_THROW(Tracker(model(), l, Joints(14, .4)), std::invalid_argument);
  EXPECT_THROW(Tracker(model(), l, Joints(14, INFINITY)),
               std::invalid_argument);
  Tracker reference(model(), l), tr(model(), l, Joints(14, 2.));
  Joints q = home, dq(14), next(14), speed(14), normal(14), normal_speed(14);
  Poses goal;
  ASSERT_TRUE(tr.fk(q, goal));
  goal[1].translation().z() += .02;
  dq[0] = .15;
  for (int tick = 0; tick < 20; ++tick) {
    ASSERT_TRUE(tr.step(q, dq, home, goal, {false, true}, next, speed));
    ASSERT_TRUE(
        reference.step(q, dq, home, goal, {false, true}, normal, normal_speed));
    EXPECT_NEAR(speed[0], std::max(0., dq[0] - .010), 1e-10);
    for (int j = 7; j < 14; ++j) {
      EXPECT_NEAR(speed[j], normal_speed[j], 1e-10);
      EXPECT_LE(std::abs(speed[j] - dq[j]), .003 + 1e-9);
    }
    q.swap(next);
    dq.swap(speed);
  }
  EXPECT_NEAR(dq[0], 0., 1e-12);
  EXPECT_NEAR(q[0] - home[0], .00525, 1e-10);
}

TEST(Tracker, DualPoseTrackingAndIndependentBraking) {
  const auto l = limits();
  Tracker tr(model(), l);
  Joints q = home, dq(14), qn(14), dqn(14), end = home;
  end[0] += .025;
  end[7] -= .025;
  Poses first, goal, actual;
  ASSERT_TRUE(tr.fk(home, first));
  ASSERT_TRUE(tr.fk(end, goal));
  for (int k = 0; k < 200; ++k) {
    ASSERT_TRUE(tr.step(q, dq, home, goal, {k < 15, true}, qn, dqn)) << k;
    for (int i = 0; i < 14; ++i) {
      EXPECT_NEAR(qn[i] - q[i], .005 * dqn[i], 1.e-12);
      EXPECT_LE(std::abs(dqn[i]), l.speed[i] + 1.e-9);
      EXPECT_LE(std::abs(dqn[i] - dq[i]), l.accel[i] * l.dt + 1.e-9);
      if (i < 7 && k >= 15)
        EXPECT_LE(std::abs(dqn[i]), std::abs(dq[i]) + 1.e-10);
      if (i < 7 && k >= 31) EXPECT_DOUBLE_EQ(dqn[i], 0.);
    }
    q.swap(qn);
    dq.swap(dqn);
  }
  ASSERT_TRUE(tr.fk(q, actual));
  EXPECT_GT((actual[0].translation() - first[0].translation()).norm(), 1.e-5);
  EXPECT_LT((actual[1].translation() - goal[1].translation()).norm(),
            .25 * (first[1].translation() - goal[1].translation()).norm());
  EXPECT_LT(Eigen::AngleAxisd(actual[1].linear() * goal[1].linear().transpose())
                .angle(),
            .006);
}

// Sweep both directions about each world axis. The first ramp intentionally
// outruns the configured TCP speed. The second checks small, slow motion.
TEST(Tracker, BoundedApproachInTranslationAndRotation) {
  auto l = limits();
  l.linear = .15;
  l.angular = .65;
  Tracker tr(model(), l);
  Poses start;
  ASSERT_TRUE(tr.fk(home, start));
  for (const bool slow : {false, true}) {
    for (int axis = 0; axis < 6; ++axis) {
      for (double sign : {-1., 1.}) {
        SCOPED_TRACE(::testing::Message() << "slow=" << slow << " axis=" << axis
                                          << " sign=" << sign);
        const bool rotation = axis >= 3;
        const Eigen::Vector3d direction =
            sign * Eigen::Vector3d::Unit(axis % 3);
        const double distance =
            rotation ? (slow ? .03 : .15) : (slow ? .01 : .05);
        const int ramp = slow ? 200 : 48;
        Joints q = home, dq(14), qn(14), dqn(14);
        Poses target = start, actual;
        for (int k = 1; k <= ramp + 400; ++k) {
          const double travel = distance * std::min(1., double(k) / ramp);
          for (int a = 0; a < 2; ++a) {
            if (rotation)
              target[a].linear() =
                  Eigen::AngleAxisd(travel, direction) * start[a].linear();
            else
              target[a].translation() =
                  start[a].translation() + travel * direction;
          }
          ASSERT_TRUE(tr.step(q, dq, home, target, {true, true}, qn, dqn));
          for (int j = 0; j < 14; ++j) {
            ASSERT_LE(std::abs(dqn[j] - dq[j]), l.accel[j] * l.dt + 1.e-9);
            ASSERT_LE(std::abs(dqn[j]), l.speed[j] + 1.e-9);
          }
          q.swap(qn);
          dq.swap(dqn);
          ASSERT_TRUE(tr.fk(q, actual));
          for (int a = 0; a < 2; ++a) {
            Eigen::Vector3d moved =
                actual[a].translation() - start[a].translation();
            if (rotation) {
              const Eigen::AngleAxisd delta(actual[a].linear() *
                                            start[a].linear().transpose());
              moved = delta.angle() * delta.axis();
            }
            ASSERT_LE(direction.dot(moved), distance * 1.02);
            if (slow && k == ramp)
              EXPECT_GT(direction.dot(moved), distance * .85);
          }
        }
        for (int a = 0; a < 2; ++a) {
          EXPECT_LT((target[a].translation() - actual[a].translation()).norm(),
                    .001);
          EXPECT_LT(Eigen::AngleAxisd(target[a].linear() *
                                      actual[a].linear().transpose())
                        .angle(),
                    .004);
        }
      }
    }
  }
}

TEST(Tracker, VelocityFeedforwardIsOptionalBoundedAndPerArm) {
  auto l = limits();
  l.linear = .15;
  l.angular = .65;
  Tracker tr(model(), l, Joints(14, 2.));
  Joints v(14, 0.), qn(14), vn(14), baseq(14), basev(14);
  Poses goal;
  ASSERT_TRUE(tr.fk(home, goal));
  for (auto& arm : goal) arm.translation().z() += .03;
  LinearVelocities hand{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  ASSERT_TRUE(tr.step(home, v, home, goal, {true, true}, baseq, basev));
  ASSERT_TRUE(tr.step(home, v, home, goal, {true, true}, qn, vn, &hand));
  EXPECT_EQ(qn, baseq);
  EXPECT_EQ(vn, basev);
  hand[1] = Eigen::Vector3d(.15, 0., 0.);
  ASSERT_TRUE(tr.step(home, v, home, goal, {true, true}, qn, vn, &hand));
  for (int i = 0; i < 7; ++i) EXPECT_DOUBLE_EQ(vn[i], basev[i]);
  EXPECT_NE(vn, basev);
  hand[1].x() = .151;
  EXPECT_FALSE(tr.step(home, v, home, goal, {true, true}, qn, vn, &hand));
  hand[1].x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(tr.step(home, v, home, goal, {true, true}, qn, vn, &hand));
  ASSERT_TRUE(tr.step(home, v, home, goal, {true, false}, qn, vn, &hand));
  for (int i = 7; i < 14; ++i) EXPECT_DOUBLE_EQ(vn[i], 0.);
}

TEST(Tracker, ReversalAndReleaseRetainJointLimits) {
  auto l = limits();
  l.linear = .15;
  l.angular = .65;
  Tracker tr(model(), l, Joints(14, 2.));
  Joints q = home, dq(14), qn(14), dqn(14);
  Poses start;
  ASSERT_TRUE(tr.fk(home, start));
  LinearVelocities hand;
  for (int k = 0; k < 380; ++k) {
    Poses goal = start;
    const bool hold = k < 250;
    for (int a = 0; a < 2; ++a) {
      const double sign = a == 0 ? 1. : -1.;
      goal[a].translation().z() += sign * .0006 * std::min(k, 220 - k);
      hand[a] = Eigen::Vector3d(0., 0., sign * (k < 110 ? .12 : -.12));
    }
    ASSERT_TRUE(tr.step(q, dq, home, goal, {hold, hold}, qn, dqn, &hand));
    for (int j = 0; j < 14; ++j) {
      EXPECT_LE(std::abs(dqn[j]), l.speed[j] + 1.e-9);
      EXPECT_LE(std::abs(dqn[j] - dq[j]),
                (hold ? l.accel[j] : 2.) * l.dt + 1.e-9);
      if (!hold) EXPECT_LE(std::abs(dqn[j]), std::abs(dq[j]) + 1.e-9);
    }
    q.swap(qn);
    dq.swap(dqn);
  }
  for (auto x : dq) EXPECT_DOUBLE_EQ(x, 0.);
}

coarm7_dik::Limits os_profile() {
  auto l = limits();
  l.linear = 5.36733;
  l.angular = 18.83315;
  l.accel.assign(14, 51.8362787842);
  for (int i = 0; i < 14; ++i) l.speed[i] = i % 7 < 4 ? 3.560472 : 4.084070;
  return l;
}

TEST(Tracker, DirectTwistNoPoseChaseAndAtomicRejection) {
  const auto l = os_profile();
  Tracker tr(model(), l, Joints(14, 8.));
  EXPECT_THROW(Tracker(model(), l, Joints(14, 7.9)), std::invalid_argument);
  std::array<coarm7_dik::Twist, 2> rates{};
  Joints q = home, dq(14), qn(14), vn(14);
  Poses initial, moved;
  ASSERT_TRUE(tr.fk(q, initial));
  rates[0].vel.z() = .018;
  rates[1].vel.z() = -.018;
  for (int k = 0; k < 40; ++k) {
    ASSERT_TRUE(tr.step_velocity(q, dq, home, rates, {true, true}, qn, vn));
    for (int j = 0; j < 14; ++j) {
      EXPECT_NEAR(qn[j] - q[j], l.dt * vn[j], 1.e-12);
      EXPECT_LE(std::abs(vn[j]), l.speed[j] + 1.e-9);
      EXPECT_LE(std::abs(vn[j] - dq[j]), l.accel[j] * l.dt + 1.e-9);
    }
    q.swap(qn);
    dq.swap(vn);
  }
  ASSERT_TRUE(tr.fk(q, moved));
  EXPECT_GT(moved[0].translation().z() - initial[0].translation().z(), .002);
  EXPECT_LT(moved[1].translation().z() - initial[1].translation().z(), -.002);

  // A zero twist at a displaced configuration must not return toward rest.
  rates = {};
  Joints zero(14);
  ASSERT_TRUE(tr.step_velocity(q, zero, home, rates, {true, true}, qn, vn));
  EXPECT_EQ(qn, q);
  EXPECT_EQ(vn, zero);
  rates[0].vel.x() = .02;
  rates[1].rot.y() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(tr.step_velocity(q, zero, home, rates, {true, true}, qn, vn));
  EXPECT_EQ(qn, q);
  EXPECT_EQ(vn, zero);
  ASSERT_TRUE(tr.step_velocity(q, zero, home, rates, {true, false}, qn, vn));
  for (int j = 7; j < 14; ++j) EXPECT_EQ(qn[j], q[j]);
}

TEST(Tracker, ReleaseUsesReservedBrakeAndZeroRateUsesTrackingLimit) {
  const auto l = os_profile();
  Tracker tr(model(), l, Joints(14, 8.));
  Joints q = home, dq(14), qn(14), vn(14);
  dq[0] = dq[7] = .4;
  for (int k = 0; k < 12; ++k) {
    ASSERT_TRUE(tr.step_velocity(q, dq, home, {}, {false, true}, qn, vn));
    EXPECT_NEAR(vn[0], std::max(0., dq[0] - 8. * l.dt), 1.e-10);
    EXPECT_NEAR(vn[7], std::max(0., dq[7] - l.accel[7] * l.dt), 1.e-10);
    q.swap(qn);
    dq.swap(vn);
  }
  EXPECT_NEAR(q[0] - home[0], .009, 1.e-10);
  EXPECT_EQ(dq, Joints(14));
}

TEST(Tracker, ToolRotationAlsoLimitsVelocityAtLink8) {
  auto l = os_profile();
  // A low limit makes the 147 mm offset observable with small joint speeds.
  l.linear = .01;
  Tracker tr(model(), l, Joints(14, 8.));
  Joints q = home, dq(14), qn(14), vn(14);
  Poses pose;
  Jacobians jac;
  std::array<coarm7_dik::Twist, 2> rates{};
  for (int k = 0; k < 20; ++k) {
    ASSERT_TRUE(tr.fk(q, pose));
    ASSERT_TRUE(tr.jacobians(q, jac));
    for (int a = 0; a < 2; ++a) rates[a].rot = .5 * pose[a].linear().col(0);
    ASSERT_TRUE(tr.step_velocity(q, dq, home, rates, {true, true}, qn, vn));
    for (int a = 0; a < 2; ++a) {
      const Eigen::Matrix<double, 6, 1> twist =
          jac[a] *
          Eigen::Map<const Eigen::Matrix<double, 7, 1>>(vn.data() + 7 * a);
      const Eigen::Vector3d offset =
          -.147469863647503 * pose[a].linear().col(2);
      const Eigen::Vector3d wrist =
          twist.head<3>() + twist.tail<3>().cross(offset);
      EXPECT_LE(twist.head<3>().norm(), l.linear + 1.e-9);
      EXPECT_LE(wrist.norm(), l.linear + 1.e-9);
      EXPECT_LE(twist.tail<3>().norm(), l.angular + 1.e-9);
    }
    q.swap(qn);
    dq.swap(vn);
  }
}

TEST(Tracker, WristTurnsUseDistalAxesOnBothSides) {
  const auto l = os_profile();
  Tracker tr(model(), l, l.accel);
  Jacobians jac;
  Joints q = home, dq(14), next(14), v(14);
  // A bent last joint catches the common mistake of treating J6 as a
  // point rigidly attached to Link8.
  q[6] = .37;
  q[13] = -.37;
  ASSERT_TRUE(tr.jacobians(q, jac));
  for (int axis = 4; axis < 7; ++axis) {
    std::array<coarm7_dik::Twist, 2> cmd{};
    for (int a = 0; a < 2; ++a) cmd[a].rot = .20 * jac[a].col(axis).tail<3>();
    ASSERT_TRUE(
        tr.step_wrist_velocity(q, dq, q, cmd, {true, true}, next, v, nullptr));
    for (int a = 0; a < 2; ++a) {
      const Eigen::Map<const Eigen::Matrix<double, 7, 1>> rate(v.data() +
                                                               7 * a);
      EXPECT_LT(rate.head<4>().norm(), .01);
      EXPECT_GT(rate[axis], .18);
      EXPECT_LT((jac[a].bottomRows<3>() * rate - cmd[a].rot).norm(), .002);
      // Actual tool motion must remain visible when the wrist turns.
      if (axis == 6) EXPECT_GT((jac[a].topRows<3>() * rate).norm(), .01);
    }
  }
}

TEST(Tracker, WristPreservesTranslationsReleaseAndAtomicRejection) {
  const auto l = os_profile();
  Tracker tr(model(), l, Joints(14, 8.));
  Joints zero(14), dq(14), oldq(14), oldv(14), qn(14), vn(14);
  std::array<coarm7_dik::Twist, 2> cmd{};
  cmd[0].vel.z() = .03;
  cmd[1].vel.y() = .04;
  ASSERT_TRUE(
      tr.step_velocity(home, zero, home, cmd, {true, true}, oldq, oldv));
  ASSERT_TRUE(tr.step_wrist_velocity(home, zero, home, cmd, {true, true}, qn,
                                     vn, nullptr));
  EXPECT_EQ(qn, oldq);
  EXPECT_EQ(vn, oldv);
  cmd[0].rot.x() = .6;
  cmd[1].rot.y() = std::numeric_limits<double>::quiet_NaN();
  ASSERT_FALSE(tr.step_wrist_velocity(home, zero, home, cmd, {true, true}, qn,
                                      vn, nullptr));
  EXPECT_EQ(qn, oldq);
  EXPECT_EQ(vn, oldv);
  dq[13] = .4;
  ASSERT_TRUE(tr.step_wrist_velocity(home, dq, home, cmd, {true, false}, qn, vn,
                                     nullptr));
  EXPECT_NEAR(vn[13], .4 - 8. * l.dt, 1.e-10);
  for (int j = 7; j < 13; ++j) EXPECT_DOUBLE_EQ(vn[j], 0.);
  ASSERT_TRUE(tr.step_wrist_velocity(home, zero, home, {}, {true, true}, qn, vn,
                                     nullptr));
  EXPECT_EQ(qn, home);
  EXPECT_EQ(vn, zero);
}

TEST(Tracker, VirtualPivotCannotBypassPhysicalToolVelocityLimit) {
  auto l = os_profile();
  l.linear = .01;
  Tracker tr(model(), l, l.accel);
  Jacobians jac;
  ASSERT_TRUE(tr.jacobians(home, jac));
  std::array<coarm7_dik::Twist, 2> cmd{};
  cmd[0].rot = jac[0].col(6).tail<3>();
  Joints zero(14), qn(14), vn(14);
  ASSERT_TRUE(tr.step_wrist_velocity(home, zero, home, cmd, {true, false}, qn,
                                     vn, nullptr));
  Eigen::Map<const Eigen::Matrix<double, 7, 1>> rate(vn.data());
  EXPECT_LE((jac[0].topRows<3>() * rate).norm(), l.linear + 1.e-9);
  for (int j = 7; j < 14; ++j) EXPECT_DOUBLE_EQ(qn[j], home[j]);
}

TEST(Tracker, WristNearLimitCanRecruitOtherJoints) {
  const auto l = os_profile();
  Tracker tr(model(), l, l.accel);
  Jacobians jac;
  Joints q = home, zero(14), next(14), v(14);
  q[6] = 1.082104 - .025;  // inside J7's three-degree planning margin
  q[13] = -q[6];
  ASSERT_TRUE(tr.jacobians(q, jac));
  std::array<coarm7_dik::Twist, 2> cmd{};
  for (int a = 0; a < 2; ++a)
    cmd[a].rot = (a ? -.15 : .15) * jac[a].col(6).tail<3>();
  ASSERT_TRUE(
      tr.step_wrist_velocity(q, zero, q, cmd, {true, true}, next, v, nullptr));
  for (int a = 0; a < 2; ++a) {
    const Eigen::Map<const Eigen::Matrix<double, 7, 1>> rate(v.data() + a * 7);
    EXPECT_LE((a ? -1. : 1.) * rate[6], 1.e-9);
    EXPECT_GT(rate.head<4>().norm(), .001);
    EXPECT_GT((jac[a].bottomRows<3>() * rate).dot(cmd[a].rot), .001);
    for (int j = 0; j < 7; ++j)
      EXPECT_LE(std::abs(rate[j]), l.accel[j + a * 7] * l.dt + 1.e-9);
  }
}

}  // namespace
}  // namespace coarm7_kinematics
