// Strict footprint checking for K9's State Lattice planner.
//
// Nav2's optimized footprint check rejects lethal cells but permits overlap
// with inflated (non-lethal) cost cells.  The stock lattice search also checks
// intermediate primitive poses only at grid spacing.  This planner delegates
// search to SmacPlannerLattice or SmacPlannerHybrid while temporarily giving
// the search a dense scanline footprint, then verifies the entire returned
// path with the unpadded rectangular footprint at dense interpolated poses.
// A failed replan can reuse the last validated path for the same goal only
// when it remains clear within the configured scan-jitter tolerance.  A path
// is never published without passing the strict original-costmap check.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_smac_planner/smac_planner_hybrid.hpp"
#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"
#include "tf2/utils.hpp"

#ifdef __has_include
#if __has_include(<nav2_ros_common/lifecycle_node.hpp>)
#define K9_NAV2_LYRICAL 1
#endif
#endif

namespace k9_ros2_nav
{

template<typename BasePlannerT>
class SafeSmacPlanner : public BasePlannerT
{
public:
  using Base = BasePlannerT;

#ifdef K9_NAV2_LYRICAL
  void configure(
    const nav2::LifecycleNode::WeakPtr & parent,
    std::string name, nav2::TransformBuffer::SharedPtr tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    Base::configure(parent, name, tf, costmap_ros);
    auto node = parent.lock();
    if (!node) {
      throw std::runtime_error("SafeSmacPlanner parent node expired");
    }
    clearance_margin_ = node->declare_or_get_parameter(
      name + ".clearance_margin", 0.015);
    fallback_tolerance_ = node->declare_or_get_parameter(
      name + ".fallback_tolerance", 0.05);
    max_search_attempts_ = node->declare_or_get_parameter(
      name + ".max_search_attempts", 12);
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::vector<geometry_msgs::msg::PoseStamped> & viapoints,
    std::function<bool()> cancel_checker) override
  {
    return createSafePlan(start, goal, [&]() {
      return Base::createPlan(start, goal, viapoints, cancel_checker);
    }, cancel_checker);
  }
#else
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    Base::configure(parent, name, tf, costmap_ros);
    auto node = parent.lock();
    if (!node) {
      throw std::runtime_error("SafeSmacPlanner parent node expired");
    }
    clearance_margin_ = node->declare_parameter(
      name + ".clearance_margin", clearance_margin_);
    fallback_tolerance_ = node->declare_parameter(
      name + ".fallback_tolerance", fallback_tolerance_);
    max_search_attempts_ = node->declare_parameter(
      name + ".max_search_attempts", max_search_attempts_);
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override
  {
    return createSafePlan(start, goal, [&]() {
      return Base::createPlan(start, goal, cancel_checker);
    }, cancel_checker);
  }
#endif

private:
  struct Sample
  {
    double x;
    double y;
    double yaw;
    double distance_from_start;
  };

  struct Point
  {
    double x;
    double y;
  };

  bool insideExpandedFootprint(
    const Sample & sample, double wx, double wy, double margin) const
  {
    const double dx = wx - sample.x;
    const double dy = wy - sample.y;
    const double c = std::cos(sample.yaw);
    const double s = std::sin(sample.yaw);
    const double lx = c * dx + s * dy;
    const double ly = -s * dx + c * dy;
    return std::abs(lx) <= half_x_ + margin &&
           std::abs(ly) <= half_y_ + margin;
  }

  // Return the centres of all interpolated path poses whose unpadded footprint
  // encounters an occupied costmap cell (with the requested extra margin).
  std::vector<Sample> conflictingSamples(
    const nav_msgs::msg::Path & path,
    nav2_costmap_2d::Costmap2D & costmap,
    const std::unordered_map<unsigned int, unsigned char> & transient,
    double margin_override = std::numeric_limits<double>::quiet_NaN()) const
  {
    std::vector<Sample> conflicts;
    if (path.poses.empty()) {
      return conflicts;
    }
    const auto & raw = physical_footprint_;
    if (raw.empty() || this->_costmap_ros->getUseRadius()) {
      throw nav2_core::PlannerException(
              "SafeSmacPlanner requires an unpadded polygon footprint");
    }
    double min_lx = std::numeric_limits<double>::infinity();
    double max_lx = -min_lx;
    double min_ly = min_lx;
    double max_ly = -min_lx;
    for (const auto & point : raw) {
      min_lx = std::min(min_lx, point.x);
      max_lx = std::max(max_lx, point.x);
      min_ly = std::min(min_ly, point.y);
      max_ly = std::max(max_ly, point.y);
    }
    if (std::abs(min_lx + max_lx) > 1e-3 ||
      std::abs(min_ly + max_ly) > 1e-3)
    {
      throw nav2_core::PlannerException(
              "SafeSmacPlanner expects a footprint centred on the robot");
    }
    if (std::abs(std::abs(min_lx) - half_x_) > 1e-3 ||
      std::abs(std::abs(min_ly) - half_y_) > 1e-3)
    {
      throw nav2_core::PlannerException(
              "SafeSmacPlanner footprint changed without updating dimensions");
    }

    const double resolution = costmap.getResolution();
    const unsigned int size_x = costmap.getSizeInCellsX();
    const unsigned int size_y = costmap.getSizeInCellsY();

    double path_length = 0.0;
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      path_length += std::hypot(b.x - a.x, b.y - a.y);
    }

    auto checkPose = [&](const Sample & sample) {
      // The optional extra margin is tapered into both endpoints.  A fixed
      // start or goal pose near a wall must not become an unreachable marked
      // obstacle; physical contact is still rejected everywhere.
      const double remaining = std::max(0.0, path_length - sample.distance_from_start);
      const double extra = std::min({
        clearance_margin_,
        std::max(0.0, sample.distance_from_start * 0.25),
        std::max(0.0, remaining * 0.25)});
      const double margin = std::isfinite(margin_override) ? margin_override :
        std::max(0.0, clearance_margin_ + extra);
      const double reach_x = std::max(std::abs(min_lx), std::abs(max_lx)) + margin;
      const double reach_y = std::max(std::abs(min_ly), std::abs(max_ly)) + margin;
      const double world_reach = std::hypot(reach_x, reach_y);
      unsigned int x0, y0, x1, y1;
      if (!costmap.worldToMap(
          sample.x - world_reach, sample.y - world_reach, x0, y0) ||
        !costmap.worldToMap(
          sample.x + world_reach, sample.y + world_reach, x1, y1))
      {
        return true;
      }
      x1 = std::min(x1, size_x - 1);
      y1 = std::min(y1, size_y - 1);
      for (unsigned int my = y0; my <= y1; ++my) {
        for (unsigned int mx = x0; mx <= x1; ++mx) {
          const unsigned int index = my * size_x + mx;
          if (costmap.getCost(mx, my) != nav2_costmap_2d::LETHAL_OBSTACLE ||
            transient.find(index) != transient.end())
          {
            continue;
          }
          double wx, wy;
          costmap.mapToWorld(mx, my, wx, wy);
          // mapToWorld returns the cell corner; obstacle marks live at the
          // cell centre used by Costmap2D's own footprint checker.
          wx += resolution * 0.5;
          wy += resolution * 0.5;
          if (insideExpandedFootprint(sample, wx, wy, margin)) {
            return true;
          }
        }
      }
      return false;
    };

    Sample previous{};
    bool have_previous = false;
    double travelled = 0.0;
    for (std::size_t i = 0; i < path.poses.size(); ++i) {
      const auto & pose = path.poses[i].pose;
      Sample current{
        pose.position.x, pose.position.y, tf2::getYaw(pose.orientation), 0.0};
      if (!have_previous) {
        current.distance_from_start = 0.0;
        if (checkPose(current)) {
          conflicts.push_back(current);
        }
        previous = current;
        have_previous = true;
        continue;
      }
      const double dx = current.x - previous.x;
      const double dy = current.y - previous.y;
      const double distance = std::hypot(dx, dy);
      const double angle = std::atan2(
        std::sin(current.yaw - previous.yaw),
        std::cos(current.yaw - previous.yaw));
      const double steps = std::max(
        1.0, std::ceil(std::max(distance / 0.01, std::abs(angle) / 0.02)));
      for (double step = 1.0; step <= steps; step += 1.0) {
        const double fraction = step / steps;
        Sample sample{
          previous.x + fraction * dx,
          previous.y + fraction * dy,
          previous.yaw + fraction * angle,
          0.0};
        travelled += distance / steps;
        sample.distance_from_start = travelled;
        if (checkPose(sample)) {
          conflicts.push_back(sample);
        }
      }
      previous = current;
    }
    return conflicts;
  }

  template<typename PlanCallback>
  nav_msgs::msg::Path createSafePlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    PlanCallback && plan,
    const std::function<bool()> & cancel_checker)
  {
    auto * costmap = this->_costmap_ros->getCostmap();
    if (has_last_safe_path_ && has_last_goal_) {
      // Compare against the requested goal, not the lattice-snapped heading at
      // the end of the cached path.
      const double dg = std::hypot(
        last_goal_.position.x - goal.pose.position.x,
        last_goal_.position.y - goal.pose.position.y);
      const double ag = std::abs(std::atan2(
        std::sin(tf2::getYaw(last_goal_.orientation) - tf2::getYaw(goal.pose.orientation)),
        std::cos(tf2::getYaw(last_goal_.orientation) - tf2::getYaw(goal.pose.orientation))));
      if (dg > 0.05 || ag > 0.10) {
        has_last_safe_path_ = false;
      }
    }
    if (costmap == nullptr) {
      throw nav2_core::PlannerException("SafeSmacPlanner has no costmap");
    }
    const auto footprint = this->_costmap_ros->getUnpaddedRobotFootprint();
    double min_x = 0.0, max_x = 0.0, min_y = 0.0, max_y = 0.0;
    for (const auto & point : footprint) {
      max_x = std::max(max_x, point.x);
      min_x = std::min(min_x, point.x);
      max_y = std::max(max_y, point.y);
      min_y = std::min(min_y, point.y);
    }
    // K9's footprint is symmetric around base_link.  Keep this invariant
    // explicit so a future geometry change cannot silently weaken the check.
    if (std::abs(min_x + max_x) > 1e-3 || std::abs(min_y + max_y) > 1e-3 ||
      std::abs(max_x - 0.525) > 1e-3 || std::abs(max_y - 0.245) > 1e-3)
    {
      throw nav2_core::PlannerException(
              "SafeSmacPlanner footprint does not match the configured K9 bounds");
    }
    half_x_ = max_x;
    half_y_ = max_y;

    physical_footprint_ = footprint;
    const double resolution = costmap->getResolution();
    const double cell_margin = resolution * std::sqrt(2.0) / 2.0;
    const double padding = std::max(
      0.0, std::max(
        [&]() {
          double value = 0.0;
          for (auto point : this->_costmap_ros->getRobotFootprint()) {
            value = std::max(value, std::abs(point.x) - max_x);
            value = std::max(value, std::abs(point.y) - max_y);
          }
          return value;
        }(), 0.0));
    const int attempts = std::max(1, static_cast<int>(max_search_attempts_));
    struct FootprintGuard
    {
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros;
      std::vector<geometry_msgs::msg::Point> original;
      ~FootprintGuard()
      {
        costmap_ros->setRobotFootprint(original);
      }
    };
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(
      *costmap->getMutex());
    FootprintGuard restore_footprint{this->_costmap_ros, footprint};

    // A rectangle's stock Lattice footprint check only rasterizes its outline.
    // Replace the delegated planner's temporary footprint with horizontal
    // scanlines covering the whole rectangle.  GridCollisionChecker rotates
    // and rasterizes the polyline at every orientation, so occupied cells in
    // the interior are rejected during the search itself.
    auto scanlineFootprint = [&](double extra_margin) {
      // Search with a slightly larger margin than the final validator so
      // rasterization rounding cannot leave a boundary cell unchecked.
      const double tx = half_x_ + clearance_margin_ + cell_margin + extra_margin;
      const double ty = half_y_ + clearance_margin_ + cell_margin + extra_margin;
      const double x = tx - padding;
      auto padded = [&](double value) {
        if (value > 0.0) {
          return value - padding;
        }
        if (value < 0.0) {
          return value + padding;
        }
        return 0.0;
      };
      std::vector<double> rows;
      rows.push_back(0.0);
      const double step = resolution * 0.25;
      // Values inside the padding band would be moved to the wrong side by
      // costmap_ros::setRobotFootprint; skipping that narrow band leaves a
      // gap smaller than the costmap resolution.
      for (double y = padding + 0.001; y <= ty; y += step) {
        rows.push_back(y);
        rows.push_back(-y);
      }
      std::sort(rows.begin(), rows.end());
      std::vector<geometry_msgs::msg::Point> points;
      points.reserve(rows.size() * 2);
      bool left_to_right = true;
      for (double y : rows) {
        const double pre_y = padded(y);
        geometry_msgs::msg::Point a, b;
        a.x = left_to_right ? -x : x;
        a.y = pre_y;
        b.x = left_to_right ? x : -x;
        b.y = pre_y;
        points.push_back(a);
        points.push_back(b);
        left_to_right = !left_to_right;
      }
      return points;
    };

    std::unordered_map<unsigned int, unsigned char> transient;
    for (int attempt = 0; attempt < attempts; ++attempt) {
      if (cancel_checker && cancel_checker()) {
        throw nav2_core::PlannerException("SafeSmacPlanner canceled");
      }
      const double extra_margin = attempt * resolution * 0.5;
      this->_costmap_ros->setRobotFootprint(scanlineFootprint(extra_margin));
      nav_msgs::msg::Path path;
      bool plan_failed = false;
      try {
        path = plan();
      } catch (const nav2_core::PlannerException & ex) {
        plan_failed = true;
        RCLCPP_WARN(
          this->_logger, "SafeSmacPlanner search failed at attempt %d: %s",
          attempt + 1, ex.what());
      }
      if (!plan_failed && path.poses.empty()) {
        return path;
      }
      if (!plan_failed) {
        std::vector<Sample> conflicts = conflictingSamples(
          path, *costmap, transient);
        if (conflicts.empty()) {
          if (attempt > 0) {
            RCLCPP_INFO(
              this->_logger,
              "SafeSmacPlanner found a clear path after %d margin increases",
              attempt);
          }
          last_safe_path_ = path;
          last_goal_ = goal.pose;
          has_last_safe_path_ = true;
          has_last_goal_ = true;
          return path;
        }
        auto & first = conflicts.front();
        if (first.distance_from_start < 0.02) {
          RCLCPP_WARN(
            this->_logger,
            "SafeSmacPlanner rejects start-colliding plan at (%.3f, %.3f)",
            first.x, first.y);
          break;
        }
        RCLCPP_WARN(
          this->_logger,
          "SafeSmacPlanner rejected path with %zu conflicting samples "
          "(first %.1f m, last %.1f m from start), increasing margin (%d/%d)",
          conflicts.size(), first.distance_from_start,
          conflicts.back().distance_from_start, attempt + 1, attempts);
        continue;
      }
      break;
    }
    if (has_last_safe_path_) {
      std::unordered_map<unsigned int, unsigned char> none;
      const double tolerance = std::max(0.0, fallback_tolerance_);
      if (conflictingSamples(
          last_safe_path_, *costmap, none, -tolerance).empty())
      {
        RCLCPP_WARN(
          this->_logger,
          "SafeSmacPlanner reusing the last validated clear path "
          "(%.3f m fallback tolerance)", tolerance);
        return last_safe_path_;
      }
    }
    throw nav2_core::PlannerException(
            "SafeSmacPlanner could not find a footprint-clear path");
  }

  std::vector<geometry_msgs::msg::Point> physical_footprint_;
  double clearance_margin_{0.015};
  double fallback_tolerance_{0.05};
  int max_search_attempts_{10};
  double half_x_{0.525};
  double half_y_{0.245};
  bool has_last_safe_path_{false};
  bool has_last_goal_{false};
  geometry_msgs::msg::Pose last_goal_;
  nav_msgs::msg::Path last_safe_path_;
};

}  // namespace k9_ros2_nav

namespace k9_ros2_nav
{
class SafeLatticePlanner
  : public SafeSmacPlanner<nav2_smac_planner::SmacPlannerLattice>
{
};

class SafeHybridPlanner
  : public SafeSmacPlanner<nav2_smac_planner::SmacPlannerHybrid>
{
};
}  // namespace k9_ros2_nav

PLUGINLIB_EXPORT_CLASS(
  k9_ros2_nav::SafeLatticePlanner,
  nav2_core::GlobalPlanner)
PLUGINLIB_EXPORT_CLASS(
  k9_ros2_nav::SafeHybridPlanner,
  nav2_core::GlobalPlanner)
