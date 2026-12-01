#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <vector>
#include <nav2_costmap_2d/layer.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

namespace walker_navigation {
class EvidenceLayer final : public nav2_costmap_2d::Layer {
public:
  void onInitialize() override;
  void reset() override;
  bool isClearable() override {return false;}
  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override;
  // The caller holds the layered master costmap mutex used by updateCosts.
  const std::vector<unsigned char> & rawCosts() const {return raw_costs_;}
  int64_t appliedStamp() const {return applied_.load();}
private:
  using Grid = nav_msgs::msg::OccupancyGrid;
  std::mutex lock_;
  std::vector<unsigned char> raw_costs_;
  std::vector<unsigned char> static_baseline_;
  Grid::ConstSharedPtr pending_;
  std::atomic<int64_t> applied_{0};
  rclcpp::Subscription<Grid>::SharedPtr subscription_;
};
}
