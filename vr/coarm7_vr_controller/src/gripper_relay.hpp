#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <control_msgs/action/gripper_command.hpp>
#include <memory>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <string>

namespace coarm7_vr_controller {

// One board-local action client per hand. Only grant() runs at servo rate.
// The node's default mutually exclusive callback group owns all other state.
// In particular, an action goal cannot survive loss of the VM input lease
// just because cancellation from the VM could not cross a broken tunnel.
class GripperRelay : public std::enable_shared_from_this<GripperRelay> {
  using Clock = std::chrono::steady_clock;
  using Action = control_msgs::action::GripperCommand;
  using Client = rclcpp_action::Client<Action>;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  using Node = rclcpp_lifecycle::LifecycleNode;

public:
  static std::shared_ptr<GripperRelay> create(const Node::SharedPtr &node,
                                              const std::string &name) {
    auto relay = std::make_shared<GripperRelay>();
    relay->name_ = name;
    if (node->get_node_topics_interface()->resolve_topic_name(name) != name)
      throw std::invalid_argument("EG2 action remapping is not permitted");
    relay->client_ = rclcpp_action::create_client<Action>(node, name);
    relay->timer_ = node->create_wall_timer(std::chrono::milliseconds(5),
                                            [weak = relay->weak_from_this()] {
                                              if (auto p = weak.lock())
                                                p->tick();
                                            });
    return relay;
  }

  // A zero stamp revokes the permit. No ROS or action calls from update().
  void grant(int64_t stamp) noexcept { approved_.store(stamp); }

  void observe(int64_t stamp, double position, Clock::time_point until,
               bool reanchor) {
    const auto now = Clock::now();
    if (!stamp || until <= now || !std::isfinite(position) || position < 0. ||
        position > .864) {
      first_ = 0;
      expires_ = {};
      cancel();
      return;
    }
    if (!first_ || now >= expires_ || reanchor) {
      cancel();
      first_ = stamp;
      sent_ = -1.;
      failed_ = false;
    }
    desired_ = position;
    expires_ = until;
  }

private:
  void cancel() {
    if (pending_)
      revoke_pending_ = true;
    if (goal_ && !canceling_) {
      canceling_ = true;
      client_->async_cancel_goal(goal_);
    }
  }

  bool live() const {
    return first_ && approved_.load() >= first_ && Clock::now() < expires_;
  }

  void tick() {
    const auto now = Clock::now();
    if (!live()) {
      cancel();
      return;
    }
    const double change = std::abs(desired_ - sent_);
    if (goal_ || pending_) {
      // The ROS endpoint accepts only one goal. Wait for the stop ACK/result
      // before replacing it and coalesce intermediate trigger positions.
      if (change > .04)
        cancel();
      return;
    }
    if (failed_ || change <= .01 || now < next_ ||
        !client_->action_server_is_ready())
      return;
    Action::Goal cmd;
    cmd.command.position = desired_;
    cmd.command.max_effort = 0.;
    Client::SendGoalOptions opts;
    auto weak = weak_from_this();
    opts.goal_response_callback = [weak](Handle::SharedPtr h) {
      auto p = weak.lock();
      if (!p)
        return;
      p->pending_ = false;
      p->goal_ = std::move(h);
      if (!p->goal_) {
        p->failed_ = true;
        RCLCPP_WARN(rclcpp::get_logger("vr_eg2"),
                    "%s goal rejected, release grip", p->name_.c_str());
      } else if (p->revoke_pending_ || !p->live()) {
        p->cancel();
      }
    };
    opts.result_callback = [weak](const Handle::WrappedResult &result) {
      if (auto p = weak.lock()) {
        p->goal_.reset();
        p->canceling_ = false;
        if (result.code == rclcpp_action::ResultCode::CANCELED) {
          p->sent_ = -1.;
        } else if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
          p->failed_ = true;
          RCLCPP_WARN(rclcpp::get_logger("vr_eg2"),
                      "%s goal stopped, release grip", p->name_.c_str());
        }
      }
    };
    pending_ = true;
    revoke_pending_ = false;
    sent_ = desired_;
    next_ = now + std::chrono::milliseconds(50);
    client_->async_send_goal(cmd, opts);
  }

  std::string name_;
  std::atomic<int64_t> approved_{0};
  int64_t first_ = 0;
  Clock::time_point expires_{}, next_{};
  double desired_ = 0., sent_ = -1.;
  bool failed_ = false, pending_ = false, revoke_pending_ = false,
       canceling_ = false;
  Client::SharedPtr client_;
  Handle::SharedPtr goal_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace coarm7_vr_controller
