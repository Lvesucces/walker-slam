#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <behaviortree_cpp_v3/decorator_node.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

namespace walker_navigation {
class RefreshPath final : public BT::DecoratorNode {
  using Clock = std::chrono::steady_clock;
  using Path = nav_msgs::msg::Path;
public:
  RefreshPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config) {
    const auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    node->get_parameter_or("walker_recovery_seconds", recovery_s_, 15.);
    double hz = 1.;
    getInput("hz", hz);
    if (!std::isfinite(hz) || hz <= 0. || !std::isfinite(recovery_s_) || recovery_s_ <= 0.) {
      throw BT::RuntimeError("Invalid Walker planner retry timing");
    }
    interval_ = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1. / hz));
  }
  static BT::PortsList providedPorts() {
    return {BT::InputPort<double>("hz", 1., "Global planning rate"),
      BT::InputPort<Path>("candidate"), BT::OutputPort<Path>("accepted")};
  }
  void halt() override {
    resetTransaction();
    BT::DecoratorNode::halt();
  }
  BT::NodeStatus tick() override {
    // BT.CPP resets SUCCESS nodes to IDLE without invoking their halt().
    // First tick of every new mission must obtain its own candidate.
    if (status() == BT::NodeStatus::IDLE) {
      haltChild();
      resetTransaction();
      setOutput("accepted", Path{});
    }
    const auto now = Clock::now();
    if (now >= deadline_) {
      return BT::NodeStatus::FAILURE;
    }
    if (child_node_->status() == BT::NodeStatus::RUNNING || now >= next_) {
      if (deadline_ == Clock::time_point::max()) {
        deadline_ = now + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(recovery_s_));
      }
      const auto state = child_node_->executeTick();
      if (state != BT::NodeStatus::RUNNING) {
        next_ = now + interval_;
        Path candidate;
        if (state == BT::NodeStatus::SUCCESS && getInput("candidate", candidate) && !candidate.poses.empty()) {
          setOutput("accepted", candidate);
          have_path_ = true;
          deadline_ = Clock::time_point::max();
        }
        haltChild();
      }
    }
    // PipelineSequence keeps ticking FollowPath once this child has succeeded once.
    // Its input is the last successful plan even when the candidate action clears its output.
    return have_path_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }
private:
  void resetTransaction() {
    have_path_ = false;
    next_ = Clock::time_point::min();
    deadline_ = Clock::time_point::max();
  }
  bool have_path_{false};
  double recovery_s_{15.};
  Clock::duration interval_{};
  Clock::time_point next_{Clock::time_point::min()}, deadline_{Clock::time_point::max()};
};

class GoalScope final : public BT::DecoratorNode {
  using Pose = geometry_msgs::msg::PoseStamped;
public:
  GoalScope(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<Pose>("goal")};}
  BT::NodeStatus tick() override {
    Pose goal;
    if (!getInput("goal", goal)) {throw BT::RuntimeError("Missing Walker navigation goal");}
    // Humble can preempt an active NavigateToPose on the same tree without
    // halting it. Stop both the old ComputePath and FollowPath before ticking
    // the new goal. A normal 1Hz refresh has the same stamped goal.
    if (goal_ && *goal_ != goal) {haltChild();}
    goal_ = goal;
    return child_node_->executeTick();
  }
  void halt() override {goal_.reset(); BT::DecoratorNode::halt();}
private:
  std::optional<Pose> goal_;
};
}
BT_REGISTER_NODES(factory) {
  factory.registerNodeType<walker_navigation::GoalScope>("WalkerGoalScope");
  factory.registerNodeType<walker_navigation::RefreshPath>("WalkerRefreshPath");
}
