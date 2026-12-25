#pragma once

#include <Eigen/Geometry>
#include <array>
#include <memory>
#include <string>
#include <vector>

#include "coarm7_dik/differential_ik.hpp"

namespace coarm7_kinematics {

using Joints = std::vector<double>;              // L_joint1..7 then R_joint1..7
using Poses = std::array<Eigen::Isometry3d, 2>;  // left, right in the URDF root
using LinearVelocities = std::array<Eigen::Vector3d, 2>;
using ServoBounds = std::array<coarm7_dik::ServoBounds, 2>;
using Jacobians = std::array<Eigen::Matrix<double, 6, 7>, 2>;

// Construct at configuration time with a fully expanded fixed-base URDF.
// Each instance owns a mutable workspace. Do not share across threads.
class Tracker {
 public:
  Tracker(const std::string& urdf, const coarm7_dik::Limits& limits);
  // A release may use a separate bounded deceleration without increasing
  // acceleration during active following. Empty preserves the two-arg API.
  Tracker(const std::string& urdf, const coarm7_dik::Limits& limits,
          const Joints& brake_accel);
  enum class Endpoint { Gripper, Flange };
  Tracker(const std::string& urdf, const coarm7_dik::Limits& limits,
          const Joints& brake_accel, Endpoint endpoint);
  ~Tracker();

  bool fk(const Joints& q, Poses& tcp);
  // Geometric Jacobians at the TCP origins, world axes, linear rows first.
  bool jacobians(const Joints& q, Jacobians& result);

  // All points are expressed in the URDF root. The J6 origin does not
  // rotate with the tool. Optional Jacobians are evaluated at the TCP.
  struct Geometry {
    Poses tcp;
    std::array<Eigen::Vector3d, 2> wrist, flange;
  };
  bool geometry(const Joints& q, Geometry& result,
                Jacobians* jacobians = nullptr);
  const coarm7_dik::Limits& effective_limits() const;

  // All joint vectors have 14 entries. Input is the last accepted command
  // and the rest posture at engagement. Inactive arms ignore their goal and
  // brake. Both outputs are written only after both FK checks pass.
  bool step(const Joints& q, const Joints& dq, const Joints& rest,
            const Poses& goal, const std::array<bool, 2>& active,
            Joints& q_next, Joints& dq_next);

  // Optional mapped world-frame linear velocities, one per arm, in m/s.
  // The original overload retains position-only behavior and ABI.
  bool step(const Joints& q, const Joints& dq, const Joints& rest,
            const Poses& goal, const std::array<bool, 2>& active,
            Joints& q_next, Joints& dq_next,
            const LinearVelocities* feedforward);

  // Direct world-aligned TCP twist (m/s, rad/s). No position target,
  // feedforward or accumulated pose error. Inactive arms brake independently.
  // The configured velocity limits apply at both the TCP and rigid Link8.
  bool step_velocity(const Joints& q, const Joints& dq, const Joints& rest,
                     const std::array<coarm7_dik::Twist, 2>& rates,
                     const std::array<bool, 2>& active, Joints& q_next,
                     Joints& dq_next);
  bool step_velocity(const Joints& q, const Joints& dq, const Joints& rest,
                     const std::array<coarm7_dik::Twist, 2>& rates,
                     const std::array<bool, 2>& active, Joints& q_next,
                     Joints& dq_next, const ServoBounds* bounds);

  // Hand rotation uses the J6 origin for translation and the physical TCP
  // for orientation. The point blends back to the TCP during translation.
  // FK, published state, and physical TCP/flange checks never change frame.
  bool step_wrist_velocity(const Joints& q, const Joints& dq,
                           const Joints& rest,
                           const std::array<coarm7_dik::Twist, 2>& rates,
                           const std::array<bool, 2>& active, Joints& q_next,
                           Joints& dq_next, const ServoBounds* bounds);

 private:
  bool step_impl(const Joints& q, const Joints& dq, const Joints& rest,
                 const Poses* targets, const std::array<bool, 2>& active,
                 Joints& q_next, Joints& dq_next,
                 const LinearVelocities* feedforward,
                 const std::array<coarm7_dik::Twist, 2>* rates,
                 const ServoBounds* bounds = nullptr, bool wrist = false);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace coarm7_kinematics
