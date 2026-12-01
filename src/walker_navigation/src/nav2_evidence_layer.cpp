#include "nav2_evidence_layer.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <nav2_costmap_2d/costmap_layer.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace walker_navigation {
void EvidenceLayer::onInitialize() {
  auto node = node_.lock();
  declareParameter("topic", rclcpp::ParameterValue(std::string("")));
  std::string topic = node->get_parameter(name_ + ".topic").as_string();
  if (topic.empty()) {throw std::runtime_error("Missing Walker evidence grid topic");}
  enabled_ = true;
  current_ = true;  // Missing or stale evidence is represented conservatively in updateCosts.
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  subscription_ = node->create_subscription<Grid>(topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](Grid::ConstSharedPtr grid) {
      const auto & info = grid->info;
      const auto & q = info.origin.orientation;
      bool valid = grid->header.frame_id == layered_costmap_->getGlobalFrameID() &&
        rclcpp::Time(grid->header.stamp).nanoseconds() > 0 && info.width > 0 && info.height > 0 &&
        info.width <= 800 && info.height <= 800 && info.width * info.height == grid->data.size() &&
        std::isfinite(info.resolution) && info.resolution >= .01999 && info.resolution <= .5 &&
        std::isfinite(info.origin.position.x) && std::isfinite(info.origin.position.y) &&
        std::abs(q.x) < 1e-8 && std::abs(q.y) < 1e-8 && std::abs(q.z) < 1e-8 && std::abs(std::abs(q.w)-1.) < 1e-8 &&
        std::all_of(grid->data.begin(), grid->data.end(), [](auto v){return v == 0 || v == 100;});
      std::lock_guard<std::mutex> guard(lock_);
      if (!valid) {pending_.reset(); return;}
      if (!pending_ || rclcpp::Time(grid->header.stamp) > rclcpp::Time(pending_->header.stamp)) {
        pending_ = std::move(grid);
      }
    }, options);
}

void EvidenceLayer::reset() {
  std::lock_guard<std::mutex> guard(lock_);
  pending_.reset();
  static_baseline_.clear();
  applied_.store(0);
}

void EvidenceLayer::updateBounds(double, double, double, double * minx, double * miny,
                                 double * maxx, double * maxy) {
  auto master = layered_costmap_->getCostmap();
  // Complete replacement includes previous hits that expired in the new grid.
  *minx = std::min(*minx, master->getOriginX());
  *miny = std::min(*miny, master->getOriginY());
  *maxx = std::max(*maxx, master->getOriginX() + master->getSizeInCellsX() * master->getResolution());
  *maxy = std::max(*maxy, master->getOriginY() + master->getSizeInCellsY() * master->getResolution());
}

void EvidenceLayer::updateCosts(nav2_costmap_2d::Costmap2D & master, int x0, int y0, int x1, int y1) {
  // On non-rolling costmaps (global_costmap), StaticLayer only copies static_map
  // once when a new map arrives, so expired dynamic obstacles and prior inflation
  // would otherwise stick in master forever. Capture the pristine StaticLayer map
  // on the first full-size tick (before EvidenceLayer or InflationLayer ever
  // writes to master) and restore it before stamping only current fresh evidence.
  if (!layered_costmap_->isRolling()) {
    const size_t stride = master.getSizeInCellsX();
    const size_t total = stride * master.getSizeInCellsY();
    unsigned char * dst = master.getCharMap();
    if (dst && total > 0) {
      if (static_baseline_.size() != total) {
        bool has_static = false;
        for (size_t k = 0; k < total; ++k) {
          if (dst[k] == nav2_costmap_2d::FREE_SPACE || dst[k] == nav2_costmap_2d::LETHAL_OBSTACLE) {
            has_static = true;
            break;
          }
        }
        if (has_static) {
          static_baseline_.assign(dst, dst + total);
        }
      } else {
        const size_t width = size_t(std::max(0, x1 - x0));
        if (width > 0) {
          for (int j = y0; j < y1; ++j) {
            std::memcpy(dst + size_t(j) * stride + size_t(x0),
                        static_baseline_.data() + size_t(j) * stride + size_t(x0), width);
          }
        }
      }
    }
  }
  Grid::ConstSharedPtr grid;
  {std::lock_guard<std::mutex> guard(lock_); grid = pending_;}
  const int64_t stamp = grid ? rclcpp::Time(grid->header.stamp).nanoseconds() : 0;
  const auto age = clock_->now().nanoseconds() - stamp;
  const bool fresh = stamp > 0 && age >= 0 && age < 1000000000LL;
  for (int j = y0; j < y1; ++j) {
    for (int i = x0; i < x1; ++i) {
      if (!fresh) {master.setCost(i, j, nav2_costmap_2d::NO_INFORMATION); continue;}
      const auto & info = grid->info;
      double wx, wy;
      master.mapToWorld(i, j, wx, wy);
      // For fractional offsets and differing resolutions use every cell touched
      // by this master cell; an occupied sliver must not vanish on resampling.
      double half = master.getResolution()/2.;
      int sx = std::floor((wx-half-info.origin.position.x)/info.resolution+1e-7);
      int sy = std::floor((wy-half-info.origin.position.y)/info.resolution+1e-7);
      int ex = std::ceil((wx+half-info.origin.position.x)/info.resolution-1e-7);
      int ey = std::ceil((wy+half-info.origin.position.y)/info.resolution-1e-7);
      if (sx < 0 || sy < 0 || ex > int(info.width) || ey > int(info.height)) {
        master.setCost(i, j, nav2_costmap_2d::NO_INFORMATION);
        continue;
      }
      for (int y = sy; y < ey; ++y) {
        for (int x = sx; x < ex; ++x) {
          if (grid->data[size_t(y)*info.width+x] == 100) {
            master.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
          }
        }
      }
    }
  }
  // Capture static + recent evidence *before* InflationLayer runs: inflation
  // can assign 253 to unknown cells adjacent to obstacles. Soft costs must
  // neither hide an unknown cell nor be interpreted as a new physical wall.
  auto cells = master.getCharMap();
  raw_costs_.assign(cells, cells + size_t(master.getSizeInCellsX()) * master.getSizeInCellsY());
  applied_.store(fresh ? stamp : 0);
}
}
PLUGINLIB_EXPORT_CLASS(walker_navigation::EvidenceLayer, nav2_costmap_2d::Layer)
