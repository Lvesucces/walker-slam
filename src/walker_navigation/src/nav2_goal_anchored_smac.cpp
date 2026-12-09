#include "nav2_dubins.hpp"
#include "nav2_evidence_layer.hpp"
#include <chrono>
#include <memory>
#include <thread>
#include <nav2_smac_planner/smac_planner_2d.hpp>
#include <nav2_smac_planner/smac_planner_hybrid.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace walker_navigation {
namespace core = walker_mppi;
class GoalAnchoredSmac final : public nav2_smac_planner::SmacPlannerHybrid {
  using Pose = geometry_msgs::msg::PoseStamped;
  using Node = rclcpp_lifecycle::LifecycleNode;
public:
  void configure(const Node::WeakPtr & weak, std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> cm) override {
    cm_ = cm;
    auto node = weak.lock();
    const auto key = name + ".profile_motion";
    nav2_util::declare_parameter_if_not_declared(node, key, rclcpp::ParameterValue(std::string("")));
    motion_ = std::make_unique<core::Motion>(core::J::parse(node->get_parameter(key).as_string()));
    clock_ = node->get_clock();
    {
      // StaticLayer can resize its master while Smac configures in another
      // callback. All three metric-to-cell conversions must use one resolution.
      auto map = cm_->getCostmap();
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*map->getMutex());
      if (motion_->allow_in_place) {
        planner_2d_ = std::make_unique<nav2_smac_planner::SmacPlanner2D>();
        planner_2d_->configure(weak, name, tf, cm);
      } else {
        SmacPlannerHybrid::configure(weak, name, tf, cm);
      }
      model_resolution_ = map->getResolution();
    }
    for (auto & layer : *cm->getLayeredCostmap()->getPlugins()) {
      if (auto source = std::dynamic_pointer_cast<EvidenceLayer>(layer)) {evidence_ = source; break;}
    }
    if (!evidence_) {throw std::runtime_error("Missing global Walker evidence");}
  }
  void activate() override {
    if (planner_2d_) {planner_2d_->activate();} else {SmacPlannerHybrid::activate();}
  }
  void deactivate() override {
    if (planner_2d_) {planner_2d_->deactivate();} else {SmacPlannerHybrid::deactivate();}
  }
  void cleanup() override {
    if (planner_2d_) {planner_2d_->cleanup(); planner_2d_.reset();} else {SmacPlannerHybrid::cleanup();}
  }
  nav_msgs::msg::Path createPlan(const Pose & start, const Pose & goal) override {
    std::lock_guard<std::mutex> plan_guard(request_lock_);
    auto map = cm_->getCostmap();
    if (!planner_2d_) {refreshModelResolution(*map);}
    const auto first = planar(start);
    const auto end = planar(goal);
    const double dist = std::hypot(first[0]-end[0],first[1]-end[1]);
    const double yaw_err = core::angle(end[2]-first[2]);
    const bool already_reached = dist <= motion_->pos_tol && std::abs(yaw_err) <= motion_->yaw_tol;
    const bool in_place_only = planner_2d_ && !already_reached && dist <= motion_->pos_tol;
    nav_msgs::msg::Path plan;
    if (already_reached || in_place_only) {
      // The start and target can quantize to the same Smac search node.
      plan.header.frame_id = goal.header.frame_id;
      plan.header.stamp = clock_->now();
    } else if (planner_2d_) {
      plan = planner_2d_->createPlan(start, goal);
      if (plan.poses.empty()) {return plan;}
    } else {
      plan = SmacPlannerHybrid::createPlan(start, goal);
      if (plan.poses.empty()) {return plan;}
    }
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*map->getMutex());
    if (!planner_2d_ && !matchesResolution(map->getResolution())) {
      throw std::runtime_error("Costmap resolution changed during the global solve");
    }
    const auto age = clock_->now().nanoseconds() - evidence_->appliedStamp();
    if (age < 0 || age >= 1000000000LL) {throw std::runtime_error("Stale global obstacle evidence");}
    core::Grid grid(*map, evidence_->rawCosts());
    std::vector<core::XY> poly;
    for (const auto & p : cm_->getRobotFootprint()) {poly.push_back({p.x, p.y});}
    poly = core::expandPolygon(poly, map->getResolution()/2.);
    std::vector<core::Pose> route;
    for (const auto & p:plan.poses) {route.push_back(planar(p));}
    core::sweep({first}, poly, grid, "start");
    core::sweep({end}, poly, grid, "goal");
    // Smac quantizes x/y/yaw at the goal. Controller Server uses the last
    // path pose for its goal checker, so bind that pose to the user's actual goal.
    if (already_reached) {
      route = {end};
    } else if (in_place_only) {
      const int steps = std::max(2, int(std::ceil(std::abs(yaw_err) / 0.15)));
      route.clear();
      for (int k = 0; k < steps; ++k) {
        const double f = double(k) / steps;
        route.push_back({first[0], first[1], core::angle(first[2] + f * yaw_err)});
      }
      route.push_back(end);
    } else if (planner_2d_) {
      if (route.empty() || std::hypot(route.front()[0]-first[0], route.front()[1]-first[1]) > 1e-3) {
        route.insert(route.begin(), first);
      }
      if (std::hypot(route.back()[0]-end[0], route.back()[1]-end[1]) > 1e-3) {
        route.push_back(end);
      } else {
        route.back() = end;
      }
      // Assign smooth forward tangent headings along the 2D centerline so MPPI
      // PathAlign/PathAngle critics align naturally with the path direction.
      for (size_t i = 0; i + 1 < route.size(); ++i) {
        size_t j = i + 1;
        while (j + 1 < route.size() && std::hypot(route[j][0]-route[i][0], route[j][1]-route[i][1]) < 0.20) {++j;}
        const double dx = route[j][0] - route[i][0], dy = route[j][1] - route[i][1];
        if (std::hypot(dx, dy) > 1e-4) {
          route[i][2] = std::atan2(dy, dx);
        } else if (i > 0) {
          route[i][2] = route[i-1][2];
        }
      }
      route.back() = end;
    } else {
      bool connected = false;
      double arc = std::hypot(route.back()[0]-end[0],route.back()[1]-end[1]);
      for (size_t i=route.size(); i-- > 0;) {
        if (i+1<route.size()) {arc += std::hypot(route[i][0]-route[i+1][0],route[i][1]-route[i+1][1]);}
        if (arc>2.5) {break;}
        const auto anchor = i == 0 ? first : route[i];
        auto tail=core::directDubins(anchor,end,*motion_,grid,poly,arc+.25);
        if (tail.empty()) {continue;}
        route.resize(i);
        route.insert(route.end(),tail.begin(),tail.end());
        connected = true;
        break;
      }
      if (!connected) {throw std::runtime_error("No feasible connector to the requested terminal pose");}
    }
    core::sweep(route, poly, grid);
    plan.poses.clear();
    for (const auto & p:route) {
      Pose item;
      item.header = plan.header;
      item.pose.position.x = p[0]; item.pose.position.y = p[1];
      item.pose.orientation.z = std::sin(p[2]/2.); item.pose.orientation.w = std::cos(p[2]/2.);
      plan.poses.push_back(item);
    }
    plan.poses.back().pose = goal.pose;
    return plan;
  }
private:
  void refreshModelResolution(nav2_costmap_2d::Costmap2D & map) {
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*map.getMutex());
      const double resolution = map.getResolution();
      if (matchesResolution(resolution)) {return;}
      const auto node = _node.lock();
      if (!node) {throw std::runtime_error("Planner node unavailable");}
      // Humble's reconfiguration routine reconstructs the Dubins model, A*
      // heuristic table and footprint checker. Reapply the same metric values.
      RCLCPP_INFO(node->get_logger(), "Rebuilding Smac metric model at %.6f m/cell (was %.6f)",
        resolution, model_resolution_);
      const auto params = node->get_parameters({_name + ".minimum_turning_radius",
        _name + ".analytic_expansion_max_length", _name + ".angle_quantization_bins"});
      if (!dynamicParametersCallback(params).successful) {
        throw std::runtime_error("Could not update Smac for current map resolution");
      }
      model_resolution_ = resolution;
    }
    // A rare table rebuild can span an evidence update. Give the independent
    // costmap thread one bounded opportunity to apply current observations.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (std::chrono::steady_clock::now() < deadline) {
      const auto age = clock_->now().nanoseconds()-evidence_->appliedStamp();
      if (age >= 0 && age < 500000000LL) {break;}
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  bool matchesResolution(double resolution) const {
    // OccupancyGrid transmits a float32; the configure parameter is a double.
    return static_cast<float>(resolution) == static_cast<float>(model_resolution_);
  }
  std::mutex request_lock_;
  double model_resolution_{0.};
  static core::Pose planar(const Pose & p) {return {p.pose.position.x,p.pose.position.y,tf2::getYaw(p.pose.orientation)};}
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> cm_;
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<EvidenceLayer> evidence_;
  std::unique_ptr<core::Motion> motion_;
  std::unique_ptr<nav2_smac_planner::SmacPlanner2D> planner_2d_;
};
}
PLUGINLIB_EXPORT_CLASS(walker_navigation::GoalAnchoredSmac, nav2_core::GlobalPlanner)
