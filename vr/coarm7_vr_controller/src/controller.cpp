#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <coarm7_kinematics/tracker.hpp>
#include <vr_teleop_msgs/msg/state.hpp>
#include <vr_teleop_msgs/msg/recovery_status.hpp>
#include <vr_teleop_msgs/msg/target.hpp>
#include <controller_interface/controller_interface.hpp>
#include <memory>
#include <pluginlib/class_list_macros.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/header.hpp>
#include <stdexcept>

#include "drive_trace.hpp"
#include "gripper_relay.hpp"
#include "joint_request.hpp"
#include <urdf_parser/urdf_parser.h>

namespace coarm7_vr_controller {
using namespace coarm7_kinematics;
using controller_interface::CallbackReturn;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;
using Target = vr_teleop_msgs::msg::Target;
using State = vr_teleop_msgs::msg::State;
using Recovery = vr_teleop_msgs::msg::RecoveryStatus;
using Guard = std_msgs::msg::Header;
using LifeState = rclcpp_lifecycle::State;
namespace {
constexpr int64_t kGuardAge = 250000000;

// DriveTrace v2. Reject events are ORed across callbacks between two RT
// samples, even if a newer accepted target replaces the rejected one.
enum TraceEvent : uint32_t {
  replay = 1u << 12, wrong_stream = 1u << 13, target_future = 1u << 14,
  target_stale = 1u << 15, invalid_source = 1u << 16, bad_pose = 1u << 17,
  bad_home = 1u << 18, wrong_scene = 1u << 19, scene_future = 1u << 20,
  scene_stale = 1u << 21,
};
static_assert(std::atomic<uint32_t>::is_always_lock_free);

constexpr char kOsClaim[] = "coarm7_vr/os_limits";
int64_t ns(const builtin_interfaces::msg::Time& t) {
  return int64_t(t.sec) * 1000000000LL + t.nanosec;
}

bool readPose(const geometry_msgs::msg::Pose& p, Pose& out) {
  const auto& r = p.orientation;
  Eigen::Quaterniond q(r.w, r.x, r.y, r.z);
  Eigen::Vector3d t(p.position.x, p.position.y, p.position.z);
  if (!t.allFinite() || !q.coeffs().allFinite() ||
      std::abs(q.squaredNorm() - 1.) > .01)
    return false;
  out.translation() = t;
  out.linear() = q.normalized().toRotationMatrix();
  return true;
}
void writePose(const Pose& p, geometry_msgs::msg::Pose& out) {
  const Eigen::Quaterniond r(p.linear());
  out.position.x = p.translation().x();
  out.position.y = p.translation().y();
  out.position.z = p.translation().z();
  out.orientation.x = r.x();
  out.orientation.y = r.y();
  out.orientation.z = r.z();
  out.orientation.w = r.w();
}
std::vector<std::string> interfaces(bool state) {
  std::vector<std::string> keys;
  for (auto side : {"L", "R"})
    for (int i = 1; i <= 7; ++i) {
      auto name = std::string(side) + "_joint" + std::to_string(i);
      keys.push_back(name + "/position");
      if (state) keys.push_back(name + "/velocity");
    }
  return keys;
}
}  // namespace

class Controller : public controller_interface::ControllerInterface {
 protected:
  explicit Controller(bool real)
      : real_(real) {}

 public:
  Controller() : Controller(false) {}
  CallbackReturn on_init() override {
    auto_declare<std::string>("real_arm", "");
    auto_declare<std::string>("vr_limits_file", "");
    auto_declare<bool>("vr_streamed_commands", false);
    // Opt in at configuration only. Existing sessions and MoveIt are unchanged.
    auto_declare<bool>("dynamic_follow", false);
    auto_declare<bool>("drive_follow", false);
    auto_declare<bool>("vr_eg2", false);
    auto_declare<bool>("wrist_control", false);
    auto_declare<bool>("os_profile", false);
    auto_declare<std::string>("tracking_mode", "");
    auto_declare<int>("pose_format", 0);
    auto_declare<bool>("responsive_fake", false);
    auto_declare<std::string>("model_xml", "");
    auto_declare<std::vector<double>>("reviewed_home_deg", std::vector<double>{});
    auto_declare<double>("translation_velocity_limit", 5.36733);
    auto_declare<double>("rotation_velocity_limit", 18.83315);
    for (auto key : {"lower", "upper", "speed", "accel", "brake_accel"})
      auto_declare<std::vector<double>>(key, std::vector<double>{});
    return CallbackReturn::SUCCESS;
  }
  InterfaceConfiguration command_interface_configuration() const override {
    auto keys = interfaces(false);
    if (os_profile_) keys.emplace_back(kOsClaim);
    return {interface_configuration_type::INDIVIDUAL, keys};
  }
  InterfaceConfiguration state_interface_configuration() const override {
    return {interface_configuration_type::INDIVIDUAL, interfaces(true)};
  }

  CallbackReturn on_configure(const LifeState&) override {
    auto node = get_node();
    try {
      os_profile_ = node->get_parameter("os_profile").as_bool();
      const auto tracking_mode = node->get_parameter("tracking_mode").as_string();
      if (tracking_mode != "relative_pose" ||
          node->get_parameter("pose_format").as_int() != Target::POSE_V1)
        throw std::invalid_argument("VR requires a matching relative pose session");
      const auto urdf = node->get_parameter("model_xml").as_string();
      const auto model = urdf::parseURDF(urdf);
      if (!model || !model->getRoot())
        throw std::invalid_argument("Missing root frame");
      frame_id_ = model->getRoot()->name;
      const auto model_name = model->getName();
      if (frame_id_ != model_name + "_root")
        throw std::invalid_argument("Model and root frame mismatch");
      const bool bare_fake = !real_ &&
          urdf.find("name=\"arm_only\">true</param>") != std::string::npos;
      if (get_update_rate() != 200)
        throw std::invalid_argument("VR requires a 200 Hz controller manager");
      const auto side = node->get_parameter("real_arm").as_string();
      const bool trial = node->get_parameter("drive_follow").as_bool();
      if (trial && (!real_ || side != "both" ||
                    node->get_parameter("dynamic_follow").as_bool()))
        throw std::invalid_argument(
            "Drive follow requires exclusive dual-arm VR");
      const bool tools = node->get_parameter("vr_eg2").as_bool();
      if (tools && (!real_ || !trial || side != "both"))
        throw std::invalid_argument("EG2 needs the dual-arm trial profile");
      const bool wrist = node->get_parameter("wrist_control").as_bool();
      if (real_ && wrist != trial)
        throw std::invalid_argument("Real wrist pivot requires a matching trial profile");
      Joints drive_limits;
      std::string trace_file;
      if (node->get_parameter("vr_streamed_commands").as_bool() != real_)
        throw std::invalid_argument("Mismatched VR streaming profile");
      if (real_) {
        if (urdf.find("name=\"CoArm7Hardware\"") == std::string::npos ||
            urdf.find("coarm7_hardware/CoArm7System") == std::string::npos ||
            urdf.find("CoArm7HardwareOffline") != std::string::npos ||
            (urdf.find("name=\"arm_only\">true</param>") == std::string::npos) != tools ||
            (urdf.find("4C2_") != std::string::npos) != tools ||
            urdf.find("os_limits") != std::string::npos || os_profile_ ||
            node->get_parameter("responsive_fake").as_bool() ||
            (side != "left" && side != "right" && side != "both"))
          throw std::invalid_argument(
              "Real VR requires the SDK model and an explicit arm selection");
        allowed_ = {side != "right", side != "left"};
      } else if (!side.empty() ||
                 urdf.find("CoArm7HardwareOffline") == std::string::npos) {
        throw std::invalid_argument("Requires the CoArm7 offline model");
      }
      auto limitsFor = [&](const char* key) {
        auto v = node->get_parameter(key).as_double_array();
        if (v.size() != 14)
          throw std::invalid_argument("Expected 14 axis limits");
        return v;
      };
      auto low = limitsFor("lower"), high = limitsFor("upper");
      home_degrees_ = kHomeDegrees;
      const auto home = node->get_parameter("reviewed_home_deg").as_double_array();
      if (real_ && model_name != "coarm7") {
        if (tools || home.size() != home_degrees_.size())
          throw std::invalid_argument("Missing model-specific arm-only home preset");
        for (int i = 0; i < 14; ++i) {
          const auto rad = home[i] * std::acos(-1.) / 180.;
          if (!(low[i] < rad && rad < high[i]))
            throw std::invalid_argument("Invalid reviewed home angle");
          home_degrees_[i] = home[i];
        }
      } else if (!home.empty()) {
        throw std::invalid_argument("Unexpected home override");
      }
      // Only the independent, offline VR launch opts into this preset.
      const bool responsive = node->get_parameter("responsive_fake").as_bool();
      coarm7_dik::Limits l{.005, responsive ? .60 : .15, responsive ? 2. : .65,
                           {},   limitsFor("speed"),     limitsFor("accel")};
      if (os_profile_) {
        if (responsive || urdf.find("os_limits") == std::string::npos)
          throw std::invalid_argument("Missing exclusive offline VR resource");
      }
      if (os_profile_ || real_) {
        l.linear = node->get_parameter("translation_velocity_limit").as_double();
        l.angular = node->get_parameter("rotation_velocity_limit").as_double();
        if (!(l.linear > 0. && l.linear <= 5.36733 &&
              l.angular > 0. && l.angular <= 18.83315))
          throw std::invalid_argument("Invalid Cartesian speed envelope");
      }
      for (int i = 0; i < 14; ++i) l.position.emplace_back(low[i], high[i]);
      auto brake = limitsFor("brake_accel");
      for (int i = 0; i < 14; ++i) {
        if (real_) {
          if (!(std::isfinite(low[i]) && std::isfinite(high[i]) &&
                low[i] < high[i] && l.speed[i] > 0. &&
                l.speed[i] <= (i % 7 < 4 ? 3.560472 : 4.084070) &&
                l.accel[i] > 0. && l.accel[i] <= kOsAccel &&
                brake[i] == l.accel[i]))
            throw std::invalid_argument("Invalid real commissioning envelope");
          continue;
        }
        if (os_profile_) {
          const double speed = i % 7 < 4 ? 3.560472 : 4.084070;
          if (!(l.speed[i] > 0. && l.speed[i] <= speed &&
                l.accel[i] == 51.8362787842 && brake[i] == l.accel[i]))
            throw std::invalid_argument("Invalid OS joint limits");
          continue;
        }
        if (!(l.accel[i] > 0. && l.accel[i] <= brake[i] &&
              brake[i] <= (responsive ? 16. : 2.) && l.speed[i] > 0. &&
              l.speed[i] <= (responsive ? 2. : .5)))
          throw std::invalid_argument(
              "Invalid offline velocity or acceleration envelope");
      }
      if (real_) {
        // One read at configure, never on the 200 Hz thread. The staged
        // launcher also checks this snapshot against the SDK device report.
        const auto file = node->get_parameter("vr_limits_file").as_string();
        if (file.empty() || urdf.find("name=\"effective_limits_file\">" + file +
                                      "</param>") == std::string::npos)
          throw std::invalid_argument("Wrong VR session limits file");
        const auto doc = YAML::LoadFile(file);
        if (doc["schema"].as<int>() != 1 ||
            doc["component"].as<std::string>() != "CoArm7Hardware" ||
            doc["coordinate_system"].as<std::string>() != "ros_joint_radians" ||
            doc["axes"].size() != 14)
          throw std::invalid_argument("Wrong VR session limits schema");
        if (trial) {
          const auto path = doc["config_file"].as<std::string>();
          if (path.empty() || urdf.find("name=\"config_file\">" + path +
                                        "</param>") == std::string::npos)
            throw std::invalid_argument("Unmatched drive configuration");
          const auto cfg = YAML::LoadFile(path);
          if (cfg["arm_only"].as<bool>() == tools ||
              cfg["gripper_read_only"].as<bool>() == tools ||
              cfg["vr_eg2"].as<bool>(false) != tools || cfg["axes"].size() != 14)
            throw std::invalid_argument("Drive/tool configuration mismatch");
          for (int i = 0; i < 14; ++i) {
            const std::string name =
                std::string(i < 7 ? "L_joint" : "R_joint") +
                std::to_string(i % 7 + 1);
            if (cfg["axes"][i]["name"].as<std::string>() != name)
              throw std::invalid_argument("Unexpected drive order");
            drive_limits.push_back(
                cfg["axes"][i]["following_error"].as<double>());
          }
          trace_file = file;
        }
        for (int i = 0; i < 14; ++i) {
          const auto name = std::string(i < 7 ? "L_joint" : "R_joint") +
                            std::to_string(i % 7 + 1);
          const auto entry = doc["axes"][name];
          const double speed = entry["speed"].as<double>(),
                       accel = entry["accel"].as<double>();
          if (!(std::abs(entry["lower"].as<double>() - low[i]) < 1.e-10 &&
                std::abs(entry["upper"].as<double>() - high[i]) < 1.e-10 &&
                speed > 0. && speed <= l.speed[i] && accel > 0. &&
                accel <= l.accel[i]))
            throw std::invalid_argument("Invalid VR effective limits on " +
                                        name);
          l.speed[i] = speed;
          brake[i] = l.accel[i] = accel;
        }
      }
      RCLCPP_INFO(
          node->get_logger(),
          "%s VR %s: TCP %.2f m/s, %.2f rad/s, joint 1 %.2f rad/s, "
          "tracking %.2f, braking %.2f rad/s^2",
          real_ ? "SDK" : "Fake",
          real_ ? side.c_str()
                : (os_profile_ ? "os"
                                : (responsive ? "responsive" : "standard")),
          l.linear, l.angular, l.speed[0], l.accel[0], brake[0]);
      const bool dynamic = node->get_parameter("dynamic_follow").as_bool();
      if (dynamic && !real_)
        throw std::invalid_argument(
            "Dynamic following requires the 14-axis flange model");
      if (dynamic)
        RCLCPP_WARN(node->get_logger(),
                    "Dynamic VR candidate: per-axis lead %.3f .. %.3f rad; "
                    "active release damping",
                    kFollowError, ServoEnvelope::max_lead);
      motion_ = std::make_unique<Motion>(urdf, l, brake, low, high, real_,
                                         os_profile_, allowed_,
                                         dynamic, drive_limits, wrist, tools, bare_fake, home_degrees_);
      if (os_profile_ || real_)
        RCLCPP_INFO(node->get_logger(), "%s VR tracking_mode=%s, pivot=%s",
                    real_ ? "SDK" : "Fake", tracking_mode.c_str(),
                    wrist ? "wrist" : "flange");
      relays_ = {};
      if (tools) {
        relays_[0] = GripperRelay::create(node, "/left_gripper_controller/gripper_cmd");
        relays_[1] = GripperRelay::create(node, "/right_gripper_controller/gripper_cmd");
      }
      if (wrist)
        RCLCPP_INFO(node->get_logger(),
                    "VR wrist control active, J6 pivot and J5-J7 preference");
      trace_.reset();
      if (trial) {
        trace_ = std::make_unique<DriveTrace>();
        trace_->configure(trace_file);
        RCLCPP_INFO(node->get_logger(),
                    "VR trial: relative pose IK, following_error from drive "
                    "configuration, command trace enabled");
      }
      pub_ = node->create_publisher<State>(
          real_ ? "/coarm7_vr/real_state" : "/coarm7_vr/state",
          rclcpp::QoS(1).best_effort());
      rt_ = std::make_unique<realtime_tools::RealtimePublisher<State>>(pub_);
      rt_->msg_.header.frame_id = frame_id_;
      recovery_pub_ = node->create_publisher<Recovery>(
          std::string(pub_->get_topic_name()) + "/recovery",
          rclcpp::QoS(1).best_effort());
      recovery_ = std::make_unique<realtime_tools::RealtimePublisher<Recovery>>(recovery_pub_);
      recovery_->msg_.header.frame_id = frame_id_;
      recovery_->msg_.real_control = real_;
      // Prepare the dynamic ROS layout before entering the 200 Hz loop.
      auto& state = rt_->msg_;
      state.real_control = real_;
      state.joint_names = interfaces(false);
      for (auto& name : state.joint_names) name.resize(name.rfind('/'));
      state.position.resize(feedback_.position.size());
      state.velocity.resize(feedback_.velocity.size());
      target_ = node->create_subscription<Target>(
          real_ ? "/coarm7_vr/real_target" : "/coarm7_vr/target",
          rclcpp::QoS(1), [this](const Target& msg) { receive(msg); });
      guard_ = node->create_subscription<Guard>(
          real_ ? "/coarm7_vr/real_scene_check" : "/coarm7_vr/scene_check",
          rclcpp::QoS(1), [this](const Guard& g) {
            const auto age = get_node()->now().nanoseconds() - ns(g.stamp);
            const auto max_age = real_ ? 150000000LL : kGuardAge;
            guard_until_ = g.frame_id == frame_id_ && age >= 0 && age < max_age
                               ? monotonic() + max_age - age
                               : 0;
            if (g.frame_id != frame_id_) trace_event(wrong_scene);
            if (age < 0) trace_event(scene_future);
            if (age >= max_age) trace_event(scene_stale);
          });
    } catch (const std::exception& e) {
      RCLCPP_ERROR(node->get_logger(), "Cannot configure VR tracking: %s",
                   e.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const LifeState&) override {
    if (command_interfaces_.size() != (os_profile_ ? 15u : 14u) ||
        (os_profile_ && command_interfaces_.back().get_name() != kOsClaim) ||
        state_interfaces_.size() != 28 || !sample())
      return CallbackReturn::FAILURE;
    for (auto v : feedback_.velocity)
      if (std::abs(v) > (real_ ? .002 : .01)) return CallbackReturn::FAILURE;
    motion_->reset(get_node()->now().nanoseconds(), feedback_,
                   *input_.readFromRT());
    write_command();
    pub_->on_activate();
    recovery_pub_->on_activate();
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_cleanup(const LifeState&) override {
    trace_.reset();
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_deactivate(const LifeState&) override {
    if (real_) {
      const auto& r = motion_->report();
      RCLCPP_INFO(get_node()->get_logger(),
                  "VR stop: reason=%s axis=%d (1..14) q_cmd=%.7f "
                  "q_feedback=%.7f peak_abs_error=%.7f lead_limited_ticks=%lu "
                  "ik_rejected_left=%lu ik_rejected_right=%lu",
                  r.reason ? r.reason : "normal", r.axis + 1, r.command,
                  r.measured, r.peak_error,
                  static_cast<unsigned long>(r.limited),
                  static_cast<unsigned long>(r.ik_rejections[0]),
                  static_cast<unsigned long>(r.ik_rejections[1]));
    }
    for (auto& tool : relays_) if (tool) tool->grant(0);
    recovery_pub_->on_deactivate();
    pub_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  return_type update(const rclcpp::Time& now,
                     const rclcpp::Duration&) override {
    if (!sample()) {
      for (auto& tool : relays_) if (tool) tool->grant(0);
      return return_type::ERROR;
    }
    const auto guard_tick = monotonic();
    const auto guard_deadline = guard_until_.load();
    const bool valid = guard_tick < guard_deadline;
    const auto& frame = *input_.readFromRT();
    const auto tick = Clock::now();
    motion_->update(frame, feedback_, tick, valid);
    if (relays_[0]) {
      const bool live = valid && !motion_->fault() && tick < frame.deadline &&
                        !frame.home_id && motion_->mode() == Motion::Mode::servo;
      for (int i = 0; i < 2; ++i)
        relays_[i]->grant(live && frame.active[i] && motion_->tracking()[i] ? frame.stamp : 0);
    }
    write_command();
    if (trace_) {
      const auto& active = motion_->tracking();
      const uint32_t remaining_ms = valid
          ? std::min<int64_t>(255, (guard_deadline - guard_tick) / 1000000) : 0;
      // Keep the original low six bits. Home renewals include the arms
      // recovered by JointRequest, even when the wire message has only an ID.
      const uint32_t flags =
          unsigned(active[0]) | (unsigned(active[1]) << 1) |
          (unsigned(motion_->fault()) << 2) | (unsigned(valid) << 3) |
          (unsigned(motion_->mode()) << 4) |
          (unsigned(frame.active[0]) << 6) | (unsigned(frame.active[1]) << 7) |
          (unsigned(frame.home[0]) << 8) | (unsigned(frame.home[1]) << 9) |
          (unsigned(frame.stamp && tick >= frame.deadline) << 10) |
          (unsigned(!frame.stamp) << 11) |
          trace_events_.exchange(0, std::memory_order_relaxed) |
          (unsigned(frame.stop_generation != trace_stop_) << 22) |
          (unsigned(frame.stamp && frame.stamp != trace_stamp_) << 23) |
          (remaining_ms << 24);
      trace_stop_ = frame.stop_generation;
      trace_stamp_ = frame.stamp;
      trace_->record(now.nanoseconds(), flags, motion_->command(),
                     feedback_.position);
    }
    // No allocations or blocking publication on the control thread. Only
    // send during a lease loss or for one second after an explicit stop.
    const bool ack = valid && !motion_->fault() && frame.stamp > 0 &&
                     !frame.home_id && !frame.active[0] && !frame.active[1] &&
                     motion_->mode() == Motion::Mode::hold &&
                     tick < frame.deadline + std::chrono::milliseconds(950);
    if ((motion_->expired_target() || ack) && recovery_->trylock()) {
      auto& event = recovery_->msg_;
      event.header.stamp = now;
      event.expired_target_ns = motion_->expired_target();
      event.stop_ns = ack ? frame.stamp : 0;
      event.settled = ack && motion_->settled();
      recovery_->unlockAndPublish();
    }
    if (rt_->trylock()) {
      auto& s = rt_->msg_;
      s.header.stamp = now;
      for (int i = 0; i < 14; ++i) {
        s.position[i] = feedback_.position[i];
        s.velocity[i] = feedback_.velocity[i];
      }
      for (int a = 0; a < 2; ++a) writePose(feedback_.tcp[a], s.tcp[a]);
      s.tracking = motion_->tracking();
      s.fault = motion_->fault() || !valid;
      rt_->unlockAndPublish();
    }
    return return_type::OK;
  }

 private:
  static int64_t monotonic() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               Clock::now().time_since_epoch())
        .count();
  }
  void write_command() {
    const auto& q = motion_->command();
    for (int i = 0; i < 14; ++i) command_interfaces_[i].set_value(q[i]);
  }
  bool sample() {
    for (int i = 0; i < 14; ++i) {
      feedback_.position[i] = state_interfaces_[2 * i].get_value();
      feedback_.velocity[i] = state_interfaces_[2 * i + 1].get_value();
      if (!std::isfinite(feedback_.position[i]) ||
          !std::isfinite(feedback_.velocity[i]))
        return false;
    }
    return motion_->sample(feedback_);
  }
  void trace_event(TraceEvent event) noexcept {
    trace_events_.fetch_or(event, std::memory_order_relaxed);
  }
  void receive(const Target& msg) {
    Frame f;
    const auto now = get_node()->now().nanoseconds();
    f.stamp = ns(msg.header.stamp);
    // Reject replay, including packets that predate controller activation.
    if (f.stamp <= received_) {
      trace_event(replay);
      return;
    }
    if (f.stamp <= now) received_ = f.stamp;
    const auto ttl = std::min(ns(msg.expires) - now, kMaxAge - (now - f.stamp));
    // expires = frame receipt + fixed lease. Its difference cancels the
    // lease duration and excludes ROS publication jitter from the derivative.
    f.source_stamp = ns(msg.expires) - kMaxAge;
    f.client_ms = msg.client_time_ms;
    bool ok = msg.real_control == real_ && msg.pose_format == Target::POSE_V1 &&
              msg.header.frame_id == frame_id_ && f.stamp <= now && ttl > 0 &&
              f.source_stamp <= f.stamp;
    if (!ok) {
      if (msg.real_control != real_ || msg.pose_format != Target::POSE_V1 ||
          msg.header.frame_id != frame_id_) trace_event(wrong_stream);
      if (f.stamp > now) trace_event(target_future);
      if (ttl <= 0) trace_event(target_stale);
      if (f.source_stamp > f.stamp) trace_event(invalid_source);
    }
    for (int a = 0; a < 2; ++a) {
      if (msg.active[a] && !readPose(msg.tcp[a], f.tcp[a])) {
        ok = false;
        trace_event(bad_pose);
      }
    }
    const bool valid_input = ok;
    const auto tick = Clock::now();
    if (ok) f.deadline = tick + std::chrono::nanoseconds(ttl);
    if (msg.home_id || msg.home[0] || msg.home[1]) {
      f.home_id = msg.home_id;
      f.home = msg.home;
      if (msg.home[0] || msg.home[1]) {
        if (msg.home_position.size() != f.home_position.size())
          ok = false;
        else
          std::copy(msg.home_position.begin(), msg.home_position.end(),
                    f.home_position.begin());
      } else if (!msg.home_position.empty()) {
        ok = false;
      }
      ok = ok && (real_ || os_profile_) && !msg.active[0] && !msg.active[1] &&
           !msg.reanchor[0] && !msg.reanchor[1] &&
           joint_request_.accept(f, tick, real_, allowed_, home_degrees_);
    } else {
      if (!msg.home_position.empty()) ok = false;
      joint_request_.cancel();
    }
    if (valid_input && !ok) trace_event(bad_home);
    if (ok) {
      f.active = msg.active;
      if (real_)
        for (int a = 0; a < 2; ++a) f.active[a] = f.active[a] && allowed_[a];
      for (int a = 0; a < 2; ++a)
        if (msg.reanchor[a] && f.active[a]) ++anchors_[a];
    } else {
      joint_request_.cancel();
      f = Frame{};
    }
    if (!f.home_id && !f.active[0] && !f.active[1]) ++stops_;
    f.stop_generation = stops_;
    f.anchor = anchors_;
    if (relays_[0]) {
      for (int a = 0; a < 2; ++a) {
        const auto end = ns(msg.gripper_expires[a]);
        const bool usable = ok && f.active[a] && !f.home_id && end > now &&
                            end <= ns(msg.expires) && msg.gripper_expires[a].nanosec < 1000000000;
        relays_[a]->observe(usable ? f.stamp : 0, msg.gripper_position[a],
            usable ? tick + std::chrono::nanoseconds(std::min(ttl, end - now)) : tick,
            msg.reanchor[a]);
      }
    }
    input_.writeFromNonRT(f);
  }

  std::array<std::shared_ptr<GripperRelay>, 2> relays_{};
  std::string frame_id_;
  HomePath::Axis home_degrees_ = kHomeDegrees;
  std::unique_ptr<Motion> motion_;
  std::unique_ptr<DriveTrace> trace_;
  std::atomic<uint32_t> trace_events_{0};
  uint64_t trace_stop_ = 0;
  int64_t trace_stamp_ = 0;
  Feedback feedback_;
  JointRequest joint_request_;
  const bool real_;
  Flags allowed_{};
  bool os_profile_ = false;
  int64_t received_ = 0;
  uint64_t stops_ = 0;
  std::array<uint64_t, 2> anchors_{};
  std::atomic<int64_t> guard_until_{0};
  realtime_tools::RealtimeBuffer<Frame> input_{Frame{}};
  rclcpp::Subscription<Target>::SharedPtr target_;
  rclcpp::Subscription<Guard>::SharedPtr guard_;
  rclcpp_lifecycle::LifecyclePublisher<State>::SharedPtr pub_;
  rclcpp_lifecycle::LifecyclePublisher<Recovery>::SharedPtr recovery_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<State>> rt_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Recovery>> recovery_;
};
}  // namespace coarm7_vr_controller
PLUGINLIB_EXPORT_CLASS(coarm7_vr_controller::Controller,
                       controller_interface::ControllerInterface)
