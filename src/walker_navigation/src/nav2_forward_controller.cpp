#include "nav2_evidence_layer.hpp"
#include "nav2_forward_mppi.hpp"
#include <nav2_core/controller.hpp>
#include <nav2_mppi_controller/tools/path_handler.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/msg/string.hpp>
#include <atomic>
#include <mutex>

namespace walker_navigation {
namespace core = walker_mppi;

class ForwardController final : public nav2_core::Controller {
  using Twist = geometry_msgs::msg::TwistStamped;
  using StampedPose = geometry_msgs::msg::PoseStamped;
  using Path = nav_msgs::msg::Path;
  using Node = rclcpp_lifecycle::LifecycleNode;
  using Output = std_msgs::msg::String;
public:
  void configure(const Node::WeakPtr & weak, std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override {
    auto node = weak.lock();
    logger_ = node->get_logger();
    clock_ = node->get_clock();
    tf_ = tf;
    cm_ = costmap;
    auto get = [&](const std::string & suffix) {
      std::string key = name + "." + suffix;
      nav2_util::declare_parameter_if_not_declared(node, key, rclcpp::ParameterValue(std::string("")));
      return node->get_parameter(key).as_string();
    };
    instance_ = get("instance_id");
    motion_ = std::make_unique<core::Motion>(core::J::parse(get("profile_motion")));
    params_ = std::make_unique<mppi::ParametersHandler>(weak);
    opt_ = std::make_unique<core::PreviewOptimizer>();
    opt_->initialize(weak, name, cm_, params_.get());
    opt_->boundModel(*motion_);
    path_.initialize(weak, name, cm_, tf_, params_.get());
    output_ = node->create_publisher<Output>("control_cycle", rclcpp::QoS(1).reliable());
    // Controller Server publishes zero on cancel, terminal success and failure.
    // Its callback only revokes cached state; it never supplies a speed command.
    stop_events_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "controller_twist", rclcpp::QoS(10), [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
        if (message->linear.x == 0. && message->angular.z == 0.) {stop_requested_.store(true);}
      });
    for (const auto & plugin : *cm_->getLayeredCostmap()->getPlugins()) {
      if (auto source = std::dynamic_pointer_cast<EvidenceLayer>(plugin)) {evidence_ = source; break;}
    }
    if (!evidence_ || instance_.empty()) {throw std::runtime_error("Missing native evidence layer or instance");}
  }
  void activate() override {params_->start(); output_->on_activate();}
  void deactivate() override {stop_requested_.store(true); output_->on_deactivate();}
  void cleanup() override {
    stop_events_.reset(); evidence_.reset(); opt_.reset(); params_.reset(); output_.reset(); tf_.reset(); cm_.reset();
  }
  void setPlan(const Path & p) override {
    std::lock_guard<std::mutex> guard(lock_);
    plan_stamp_ = rclcpp::Time(p.header.stamp).nanoseconds();
    if (p.poses.empty() || plan_stamp_ <= 0 || p.header.frame_id != "walker_prior_map") {
      throw std::runtime_error("Invalid global plan identity");
    }
    const auto & next = p.poses.back().pose;
    if (goal_.header.frame_id.empty() ||
        std::hypot(next.position.x-goal_.pose.position.x, next.position.y-goal_.pose.position.y) > 1e-6 ||
        std::abs(core::angle(tf2::getYaw(next.orientation)-tf2::getYaw(goal_.pose.orientation))) > 1e-6) {
      resetStartup();
    }
    goal_ = p.poses.back();
    goal_.header = p.header;
    path_.setPath(p);
  }
  void setSpeedLimit(const double & limit, const bool & percentage) override {
    std::lock_guard<std::mutex> guard(lock_);
    // No-limit (=0 in Humble) restores the configured cap. External limits may only reduce it.
    const double cap = limit == 0. ? motion_->v : percentage ? motion_->v*limit/100. : limit;
    const double active = std::isfinite(cap) && cap >= 0. ? std::min(motion_->v,cap) : 0.;
    if (cap_ != active) {resetStartup();}
    cap_ = active;
    if (cap_ > 0.) {opt_->setSpeedLimit(cap_, false);}
  }
  Twist computeVelocityCommands(const StampedPose & pose, const geometry_msgs::msg::Twist & measured,
                               nav2_core::GoalChecker * checker) override {
    std::lock_guard<std::mutex> guard(lock_);
    std::lock_guard<std::mutex> parameters(*params_->getLock());
    const auto begin = clock_->now();
    if (stop_requested_.exchange(false)) {resetStartup();}
    Twist cmd;
    cmd.header.frame_id = cm_->getBaseFrameID();
    cmd.header.stamp = begin;
    std::vector<core::Pose> trajectory;
    std::string state = "waiting";
    int64_t input = 0;
    try {
      if (!checker || plan_stamp_ <= 0 || pose.header.frame_id != cm_->getGlobalFrameID()) {
        throw std::runtime_error("Missing pose, plan or goal checker");
      }
      const auto ref = path_.transformPath(pose);
      auto goal = goal_;
      goal.header.stamp = pose.header.stamp;
      StampedPose local_goal = tf_->transform(goal, cm_->getGlobalFrameID(), tf2::durationFromSec(.1));
      const core::Pose end{local_goal.pose.position.x,local_goal.pose.position.y,tf2::getYaw(local_goal.pose.orientation)};
      // Humble computes one final control before checking for goal success.
      // A fresh goal already inside both tolerances should immediately hold.
      if (std::hypot(pose.pose.position.x-end[0],pose.pose.position.y-end[1]) <= motion_->pos_tol &&
          std::abs(core::angle(tf2::getYaw(pose.pose.orientation)-end[2])) <= motion_->yaw_tol) {
        resetStartup();
        return publishCycle(cmd, evidence_->appliedStamp(), trajectory, state);
      }
      auto map = cm_->getCostmap();
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costs(*map->getMutex());
      input = evidence_->appliedStamp();
      if (input <= 0 || begin.nanoseconds() < input || begin.nanoseconds()-input >= 1000000000LL ||
          ref.poses.empty() || !std::isfinite(measured.linear.x) || !std::isfinite(measured.angular.z)) {
        throw std::runtime_error("Stale evidence or absent velocity/reference");
      }
      auto active = *motion_;
      if (cap_ < active.v) {
        if (cap_ <= 0. || measured.linear.x > cap_ + 1e-5) {
          throw std::runtime_error("Waiting for effective speed limit");
        }
        active.w = floatFloor(active.w * cap_ / active.v);
        active.v = floatFloor(cap_);
      }
      // Project gait oscillation into the forward model, preserving the measured pose for every sweep.
      auto speed = measured;
      speed.linear.x = startupReference(measured.linear.x, begin.nanoseconds(),
        std::hypot(pose.pose.position.x-end[0], pose.pose.position.y-end[1]));
      speed.linear.x = std::clamp(speed.linear.x, 0., active.v);
      const auto max_w = active.allow_in_place
        ? active.w
        : std::min(active.w, speed.linear.x / active.radius);
      speed.angular.z = std::clamp(speed.angular.z, -max_w, max_w);
      speed.linear.y = 0.;
      std::vector<core::XY> poly;
      for (const auto & point : cm_->getRobotFootprint()) {poly.push_back({point.x, point.y});}
      if (poly.size()<3) {throw std::runtime_error("No feasible footprint");}
      // Inflation is a soft optimization cost. The hard sweep uses original lethal
      // and unknown cells, the full padded polygon including its interior and half-cell sampling.
      const auto expanded_poly = core::expandPolygon(poly, map->getResolution()/2.);
      const core::Grid sweep_grid(*map, evidence_->rawCosts());
      std::pair<std::vector<core::Pose>, core::J> result;
      double first_v = 0., first_w = 0.;
      bool need_fallback = false;
      std::string primary_error;
      try {
        result = opt_->compute(pose, speed, ref, *checker, active, end, true);
        if (result.second.empty()) {throw std::runtime_error("No feasible control");}
        first_v = result.second.front().at(0).get<double>();
        first_w = result.second.front().at(1).get<double>();
        if (first_v > cap_ || !std::isfinite(first_v) || !std::isfinite(first_w)) {
          throw std::runtime_error("Control exceeds effective speed limit");
        }
        core::sweep(result.first, expanded_poly, sweep_grid);
      } catch (const core::RejectedSweep & e) {
        need_fallback = true;
        primary_error = e.what();
      } catch (const std::exception & e) {
        const std::string msg = e.what();
        if (msg.find("Optimizer fail") != std::string::npos || msg == "No feasible control") {
          opt_->reset();
          need_fallback = true;
          primary_error = msg;
        } else {
          throw;
        }
      }
      if (need_fallback) {
        // When MPPI's stochastic rollout either fails internally or grazes a tight
        // bend while the global blue path itself is collision-free, evaluate
        // deterministic blue-line arcs through the exact same hard core::sweep
        // before falling back to hold.
        bool rescued = false;
        const double x0 = pose.pose.position.x;
        const double y0 = pose.pose.position.y;
        const double th0 = tf2::getYaw(pose.pose.orientation);
        const double c0 = std::cos(th0), s0 = std::sin(th0);
        const double max_k = 1. / active.radius;
        const double goal_dist = std::hypot(end[0] - x0, end[1] - y0);
        if (active.allow_in_place) {
          double align_err = 0.;
          bool want_turn = false;
          if (goal_dist <= active.pos_tol) {
            align_err = core::angle(end[2] - th0);
            want_turn = std::abs(align_err) > active.yaw_tol * 0.5;
          } else if (!ref.poses.empty()) {
            size_t pick = ref.poses.size() - 1;
            for (size_t idx = 0; idx < ref.poses.size(); ++idx) {
              const auto & rp = ref.poses[idx].pose.position;
              if (std::hypot(rp.x - x0, rp.y - y0) >= 0.45) {pick = idx; break;}
            }
            const auto & tp = ref.poses[pick].pose.position;
            const double d = std::hypot(tp.x - x0, tp.y - y0);
            const double tgt_th = d > 0.08 ? std::atan2(tp.y - y0, tp.x - x0) : tf2::getYaw(ref.poses[pick].pose.orientation);
            align_err = core::angle(tgt_th - th0);
            want_turn = std::abs(align_err) > 0.70;
          }
          if (want_turn) {
            const double w_try = std::clamp(1.6 * align_err, -active.w, active.w);
            const double dt = 0.1;
            const int steps = std::max(2, std::min(15, int(std::ceil(std::abs(align_err) / (std::max(0.05, std::abs(w_try)) * dt)))));
            std::vector<core::Pose> cand;
            cand.reserve(steps + 1);
            double cth = th0;
            cand.push_back({x0, y0, cth});
            for (int st = 0; st < steps; ++st) {
              cth = core::angle(cth + w_try * dt);
              cand.push_back({x0, y0, cth});
            }
            try {
              core::sweep(cand, expanded_poly, sweep_grid);
              result.first = std::move(cand);
              first_v = 0.;
              first_w = w_try;
              rescued = true;
            } catch (const core::RejectedSweep &) {}
          }
        }
        const double v_base = std::min({cap_, active.v, std::max(.15, std::min(.20, goal_dist))});
        if (!rescued && v_base > 1e-4 && !ref.poses.empty()) {
          const double lookaheads[3] = {0.45, 0.75, 1.15};
          const double k_offsets[7] = {0.0, 0.25, -0.25, 0.55, -0.55, 1.1, -1.1};
          for (double lh : lookaheads) {
            if (rescued) {break;}
            // Pick first pose along ref at distance >= lh from current pose (or path end).
            size_t pick = ref.poses.size() - 1;
            for (size_t idx = 0; idx < ref.poses.size(); ++idx) {
              const auto & rp = ref.poses[idx].pose.position;
              if (std::hypot(rp.x - x0, rp.y - y0) >= lh) {pick = idx; break;}
            }
            const auto & tp = ref.poses[pick].pose.position;
            const double dx = tp.x - x0, dy = tp.y - y0;
            const double lx = c0 * dx + s0 * dy;
            const double ly = -s0 * dx + c0 * dy;
            const double dist2 = lx * lx + ly * ly;
            if (dist2 < 1e-4) {continue;}
            const double k_base = (lx > 0.05)
              ? std::clamp(2.0 * ly / dist2, -max_k, max_k)
              : (ly >= 0.0 ? max_k : -max_k);
            for (double dk : k_offsets) {
              const double k = std::clamp(k_base + dk, -max_k, max_k);
              // Slow slightly on sharp bends so |k|*v stays within active.w without losing radius.
              const double v_cap_turn = (std::abs(k) > 1e-3) ? (active.w / std::abs(k)) : v_base;
              const double v_try = std::min(v_base, std::max(0.15, v_cap_turn));
              double w_try = std::clamp(k * v_try, -active.w, active.w);
              const double w_lim = v_try / active.radius;
              w_try = std::clamp(w_try, -w_lim, w_lim);
              std::vector<core::Pose> cand;
              cand.reserve(16);
              double cx = x0, cy = y0, cth = th0;
              cand.push_back({cx, cy, cth});
              const double dt = 0.1;
              const int max_steps = std::max(5, std::min(15, int(std::ceil(std::max(0.45, goal_dist) / (v_try * dt)))));
              for (int st = 0; st < max_steps; ++st) {
                cx += v_try * std::cos(cth + 0.5 * w_try * dt) * dt;
                cy += v_try * std::sin(cth + 0.5 * w_try * dt) * dt;
                cth = core::angle(cth + w_try * dt);
                cand.push_back({cx, cy, cth});
                if (st >= 3 && std::hypot(cx - end[0], cy - end[1]) <= motion_->pos_tol * 0.75) {break;}
              }
              try {
                core::sweep(cand, expanded_poly, sweep_grid);
                result.first = std::move(cand);
                first_v = v_try;
                first_w = w_try;
                rescued = true;
                break;
              } catch (const core::RejectedSweep &) {
                continue;
              }
            }
          }
        }
        if (!rescued) {throw std::runtime_error(primary_error.empty() ? "No feasible control" : primary_error);}
      }
      const auto finish = clock_->now().nanoseconds();
      if (finish < begin.nanoseconds() || finish-begin.nanoseconds() > 300000000LL ||
          finish-input >= 1000000000LL) {throw std::runtime_error("Late controller solve");}
      trajectory = std::move(result.first);
      cmd.twist.linear.x = first_v;
      cmd.twist.angular.z = first_w;
      state = "tracking";
      if (first_v > 0.) {
        last_v_ = first_v;
        last_cycle_ns_ = begin.nanoseconds();
      } else {resetStartup();}
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "Holding native control: %s", error.what());
      // Controller Server continues at its own rate. Its progress checker bounds waits.
      resetStartup();
      opt_->reset();
    }
    return publishCycle(cmd, input, trajectory, state);
  }
private:
  Twist publishCycle(const Twist & cmd, int64_t input, const std::vector<core::Pose> & trajectory,
                     const std::string & state) {
    Output msg;
    msg.data = core::J{{"instance_id",instance_},{"sequence",++sequence_},{"stamp_ns",rclcpp::Time(cmd.header.stamp).nanoseconds()},
      {"input_stamp_ns",input},{"path_stamp_ns",plan_stamp_},{"frame_id",cm_->getGlobalFrameID()},
      {"control",{cmd.twist.linear.x,cmd.twist.angular.z}},{"trajectory",trajectory},{"state",state}}.dump();
    output_->publish(msg);
    return cmd;
  }
  // MPPI stores controls as float. Choose the nearest representable value
  // below a reduced double-precision speed limit for the entire rollout.
  static double floatFloor(double value) {
    const float rounded = static_cast<float>(value);
    return rounded > value ? std::nextafter(rounded, 0.f) : rounded;
  }
  void resetStartup() {
    last_cycle_ns_ = 0;
    startup_ns_ = 0;
    last_v_ = 0.;
    startup_complete_ = false;
  }
  // The gait board may report zero until its commanded reference crosses
  // the walking deadband. Seed MPPI with its last swept forward reference
  // during that transition only. Actual odometry still anchors every pose.
  double startupReference(double measured, int64_t now, double distance) {
    const auto threshold = std::min({.20, motion_->v, cap_});
    if (last_cycle_ns_ && (now <= last_cycle_ns_ || now-last_cycle_ns_ > 250000000LL)) {resetStartup();}
    if (measured >= threshold || measured < -.01 || distance <= motion_->pos_tol + .20) {
      startup_complete_ = true;
    }
    if (startup_complete_) {return measured;}
    if (startup_ns_ == 0) {startup_ns_ = now;}
    // After a bounded launch window, a physically stalled plant reverts to
    // measured velocity until a new start or an explicit hold/stop.
    if (now-startup_ns_ > 2500000000LL) {startup_complete_ = true; return measured;}
    if (last_cycle_ns_ == 0) {return measured;}
    const double elapsed = (now-last_cycle_ns_)*1e-9;
    // The bounded model can add a*model_dt to this seed on its first step.
    const double reference = last_v_ + motion_->a * (elapsed - .1);
    return std::max(measured, std::clamp(reference, 0., threshold));
  }
  int64_t last_cycle_ns_{0}, startup_ns_{0};
  double last_v_{0.};
  bool startup_complete_{false};
  std::atomic_bool stop_requested_{false};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr stop_events_;
  std::mutex lock_;
  int64_t plan_stamp_{0};
  uint64_t sequence_{0};
  double cap_{std::numeric_limits<double>::infinity()};
  std::string instance_;
  StampedPose goal_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("walker_native_control")};
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> cm_;
  std::shared_ptr<EvidenceLayer> evidence_;
  std::unique_ptr<core::Motion> motion_;
  std::unique_ptr<mppi::ParametersHandler> params_;
  std::unique_ptr<core::PreviewOptimizer> opt_;
  mppi::PathHandler path_;
  rclcpp_lifecycle::LifecyclePublisher<Output>::SharedPtr output_;
};
}
PLUGINLIB_EXPORT_CLASS(walker_navigation::ForwardController, nav2_core::Controller)
