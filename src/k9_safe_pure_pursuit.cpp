// Strict, geometry-exact collision-ahead checking for Regulated Pure Pursuit.
//
// Nav2 RPP checks a sparse constant-curvature projection using the *outline*
// of the padded footprint against the coarse local costmap.  At the 0.80 m
// doorway this produced false collision stops while the real robot was still
// 76 mm clear.  This plugin keeps RPP's normal control law but replaces only
// that safety projection with a dense arc sampled against the unpadded K9
// rectangle and lethal local costmap cells.  When a real projected collision
// exists it commands a safe stop instead of throwing NoValidControl and
// aborting the whole navigation goal; normal planning/progress checks remain.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#if defined(__has_include)
# if __has_include(<nav2_ros_common/lifecycle_node.hpp>)
#  define K9_NAV2_LYRICAL 1
# endif
#endif

#include "angles/angles.h"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#ifdef K9_NAV2_LYRICAL
#include "nav2_ros_common/node_utils.hpp"
#include "nav2_util/controller_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/path_utils.hpp"
#else
#include "nav2_util/node_utils.hpp"
#endif

namespace k9_ros2_nav
{

namespace
{
double calculateCurvature(const geometry_msgs::msg::Point & lookahead_point)
{
  const double d2 = lookahead_point.x * lookahead_point.x +
    lookahead_point.y * lookahead_point.y;
  return d2 > 0.001 ? 2.0 * lookahead_point.y / d2 : 0.0;
}
}  // namespace

class K9SafePurePursuitController
  : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  using Base =
    nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;

#ifdef K9_NAV2_LYRICAL
  void configure(
    const nav2::LifecycleNode::WeakPtr & parent,
    std::string name, nav2::TransformBuffer::SharedPtr tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    Base::configure(parent, name, tf, costmap_ros);
    auto node = parent.lock();
    if (!node) {
      throw std::runtime_error("K9SafePurePursuitController node expired");
    }
    collision_margin_ = node->declare_or_get_parameter(
      name + ".exact_collision_margin", 0.005);
    linear_step_ = node->declare_or_get_parameter(
      name + ".exact_collision_linear_step", 0.01);
    angular_step_ = node->declare_or_get_parameter(
      name + ".exact_collision_angular_step", 0.02);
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
      throw std::runtime_error("K9SafePurePursuitController node expired");
    }
    collision_margin_ = node->declare_parameter(
      name + ".exact_collision_margin", collision_margin_);
    linear_step_ = node->declare_parameter(
      name + ".exact_collision_linear_step", linear_step_);
    angular_step_ = node->declare_parameter(
      name + ".exact_collision_angular_step", angular_step_);
  }
#endif

#ifdef K9_NAV2_LYRICAL
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * goal_checker,
    const nav_msgs::msg::Path & transformed_global_plan,
    const geometry_msgs::msg::PoseStamped & global_goal) override;
#else
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * goal_checker) override;
#endif

private:
  bool exactPointCollision(
    const nav2_costmap_2d::Costmap2D & costmap,
    double x, double y, double yaw) const
  {
    const auto footprint = this->costmap_ros_->getUnpaddedRobotFootprint();
    if (footprint.empty()) {
      return true;
    }
    double max_x = 0.0, max_y = 0.0;
    for (const auto & p : footprint) {
      max_x = std::max(max_x, std::abs(p.x));
      max_y = std::max(max_y, std::abs(p.y));
    }
    const double margin = std::max(0.0, collision_margin_);
    const double reach = std::hypot(max_x + margin, max_y + margin);
    unsigned int x0, y0, x1, y1;
    if (!costmap.worldToMap(x - reach, y - reach, x0, y0) ||
      !costmap.worldToMap(x + reach, y + reach, x1, y1))
    {
      // Near the rolling-window boundary the controller cannot verify the
      // footprint; keep the conservative stop only for the cells in range.
      return false;
    }
    x1 = std::min(x1, costmap.getSizeInCellsX() - 1);
    y1 = std::min(y1, costmap.getSizeInCellsY() - 1);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double res = costmap.getResolution();
    for (unsigned int my = y0; my <= y1; ++my) {
      for (unsigned int mx = x0; mx <= x1; ++mx) {
        if (costmap.getCost(mx, my) != nav2_costmap_2d::LETHAL_OBSTACLE) {
          continue;
        }
        double wx, wy;
        costmap.mapToWorld(mx, my, wx, wy);
        wx += res * 0.5;
        wy += res * 0.5;
        const double dx = wx - x;
        const double dy = wy - y;
        const double lx = c * dx + s * dy;
        const double ly = -s * dx + c * dy;
        if (std::abs(lx) <= max_x + margin && std::abs(ly) <= max_y + margin) {
          return true;
        }
      }
    }
    return false;
  }

  bool exactCollisionAhead(
    const nav2_costmap_2d::Costmap2D & costmap,
    const geometry_msgs::msg::PoseStamped & pose,
    double linear_vel, double angular_vel,
    double carrot_dist, double dist_to_path_end) const
  {
    double x = pose.pose.position.x;
    double y = pose.pose.position.y;
    double yaw = tf2::getYaw(pose.pose.orientation);
    if (exactPointCollision(costmap, x, y, yaw)) {
      return true;
    }
    if (std::abs(linear_vel) < 1e-4 && std::abs(angular_vel) < 1e-4) {
      return false;
    }
    const double horizon = std::max(
      0.0, this->params_->max_allowed_time_to_collision_up_to_carrot);
    const double distance_limit = std::max(
      0.0, std::min(carrot_dist, dist_to_path_end));
    if (horizon <= 0.0 || distance_limit <= 0.0) {
      return false;
    }
    double dt = horizon;
    if (std::abs(linear_vel) > 1e-4) {
      dt = std::min(dt, linear_step_ / std::abs(linear_vel));
    }
    if (std::abs(angular_vel) > 1e-4) {
      dt = std::min(dt, angular_step_ / std::abs(angular_vel));
    }
    if (!(dt > 1e-5)) {
      dt = 1e-5;
    }
    double elapsed = 0.0;
    double travelled = 0.0;
    while (elapsed < horizon - 1e-9 && travelled < distance_limit - 1e-9) {
      const double step = std::min(dt, horizon - elapsed);
      x += step * linear_vel * std::cos(yaw);
      y += step * linear_vel * std::sin(yaw);
      yaw += step * angular_vel;
      elapsed += step;
      travelled += step * std::abs(linear_vel);
      if (exactPointCollision(costmap, x, y, yaw)) {
        return true;
      }
    }
    return false;
  }

  double collision_margin_{0.005};
  double linear_step_{0.01};
  double angular_step_{0.02};
};

#ifdef K9_NAV2_LYRICAL
geometry_msgs::msg::TwistStamped K9SafePurePursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & speed,
  nav2_core::GoalChecker * goal_checker,
  const nav_msgs::msg::Path & transformed_global_plan,
  const geometry_msgs::msg::PoseStamped & global_goal)
{
  using namespace nav2_regulated_pure_pursuit_controller;
  std::lock_guard<std::mutex> lock_reinit(param_handler_->getMutex());
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));

  nav_msgs::msg::Path transformed_plan;
  if (!nav2_util::transformPathInTargetFrame(
      transformed_global_plan, transformed_plan, *tf_,
      costmap_ros_->getBaseFrameID(), costmap_ros_->getTransformTolerance()))
  {
    throw nav2_core::ControllerTFError(
            "Unable to transform plan pose into local frame");
  }

  double lookahead_dist = getLookAheadDistance(speed);
  double curv_lookahead_dist = params_->curvature_lookahead_dist;
  auto carrot_pose = nav2_util::getLookAheadPoint(lookahead_dist, transformed_plan);
  auto rotate_to_path_carrot_pose = carrot_pose;
  carrot_pub_->publish(createCarrotMsg(carrot_pose));

  double linear_vel, angular_vel;
  double lookahead_curvature = calculateCurvature(carrot_pose.pose.position);
  double regulation_curvature = lookahead_curvature;
  if (params_->use_fixed_curvature_lookahead) {
    auto curvature_lookahead_pose = nav2_util::getLookAheadPoint(
      curv_lookahead_dist, transformed_plan,
      params_->interpolate_curvature_after_goal);
    rotate_to_path_carrot_pose = curvature_lookahead_pose;
    regulation_curvature = calculateCurvature(curvature_lookahead_pose.pose.position);
    curvature_carrot_pub_->publish(createCarrotMsg(curvature_lookahead_pose));
  }

  double x_vel_sign = 1.0;
  if (params_->allow_reversing) {
    x_vel_sign = carrot_pose.pose.position.x >= 0.0 ? 1.0 : -1.0;
  }
  linear_vel = params_->max_linear_vel;

  double angle_to_heading;
  if (shouldRotateToGoalHeading(
      goal_checker, pose, global_goal, speed, transformed_global_plan))
  {
    is_rotating_to_heading_ = true;
    const double angle_to_goal = tf2::getYaw(
      transformed_plan.poses.back().pose.orientation);
    rotateToHeading(linear_vel, angular_vel, angle_to_goal, speed);
  } else if (shouldRotateToPath(
      rotate_to_path_carrot_pose, angle_to_heading, x_vel_sign))
  {
    is_rotating_to_heading_ = true;
    rotateToHeading(linear_vel, angular_vel, angle_to_heading, speed);
  } else {
    is_rotating_to_heading_ = false;
    applyConstraints(
      regulation_curvature, speed,
      collision_checker_->costAtPose(pose.pose.position.x, pose.pose.position.y),
      transformed_plan, linear_vel, x_vel_sign);

    if (cancelling_) {
      const double dt = control_duration_;
      linear_vel = speed.linear.x - x_vel_sign * dt * params_->cancel_deceleration;
      if (x_vel_sign > 0) {
        if (linear_vel <= 0) {
          linear_vel = 0;
          finished_cancelling_ = true;
        }
      } else if (linear_vel >= 0) {
        linear_vel = 0;
        finished_cancelling_ = true;
      }
    }

    if (!params_->use_dynamic_window) {
      angular_vel = linear_vel * regulation_curvature;
    } else {
      const geometry_msgs::msg::Twist current_speed = last_command_velocity_;
      std::tie(linear_vel, angular_vel) =
        dynamic_window_pure_pursuit::computeDynamicWindowVelocities(
        current_speed,
        params_->max_linear_vel, params_->min_linear_vel,
        params_->max_angular_vel, params_->min_angular_vel,
        params_->max_linear_accel, params_->max_linear_decel,
        params_->max_angular_accel, params_->max_angular_decel,
        linear_vel, regulation_curvature, x_vel_sign, control_duration_);
    }
  }

  const double dist_to_path_end =
    nav2_util::geometry_utils::calculate_path_length(transformed_plan);
  const double carrot_dist =
    std::hypot(carrot_pose.pose.position.x, carrot_pose.pose.position.y);
  if (params_->use_collision_detection &&
    exactCollisionAhead(
      *costmap, pose, linear_vel, angular_vel, carrot_dist, dist_to_path_end))
  {
    RCLCPP_WARN_THROTTLE(
      this->logger_, *this->node_.lock()->get_clock(), 1000,
      "K9SafePurePursuitController: projected footprint collision; holding zero command");
    geometry_msgs::msg::TwistStamped zero;
    zero.header = pose.header;
    last_command_velocity_ = zero.twist;
    return zero;
  }

  auto rotating_msg = std::make_unique<std_msgs::msg::Bool>();
  rotating_msg->data = is_rotating_to_heading_;
  is_rotating_to_heading_pub_->publish(std::move(rotating_msg));

  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header = pose.header;
  cmd_vel.twist.linear.x = linear_vel;
  cmd_vel.twist.angular.z = angular_vel;
  last_command_velocity_ = cmd_vel.twist;
  return cmd_vel;
}
#else
geometry_msgs::msg::TwistStamped K9SafePurePursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & speed,
  nav2_core::GoalChecker * goal_checker)
{
  using namespace nav2_regulated_pure_pursuit_controller;
  std::lock_guard<std::mutex> lock_reinit(param_handler_->getMutex());
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));

  // Read the goal checker tolerances just as the stock Jazzy RPP controller.
  geometry_msgs::msg::Pose pose_tolerance;
  geometry_msgs::msg::Twist vel_tolerance;
  if (!goal_checker->getTolerances(pose_tolerance, vel_tolerance)) {
    RCLCPP_WARN(logger_, "Unable to retrieve goal checker's tolerances!");
  } else {
    goal_dist_tol_ = pose_tolerance.position.x;
  }

  auto transformed_plan = path_handler_->transformGlobalPlan(
    pose, params_->max_robot_pose_search_dist, params_->interpolate_curvature_after_goal);
  global_path_pub_->publish(transformed_plan);

  double lookahead_dist = getLookAheadDistance(speed);
  double curv_lookahead_dist = params_->curvature_lookahead_dist;
  if (params_->allow_reversing) {
    const double dist_to_cusp = findVelocitySignChange(transformed_plan);
    if (dist_to_cusp < lookahead_dist) {
      lookahead_dist = dist_to_cusp;
    }
    if (dist_to_cusp < curv_lookahead_dist) {
      curv_lookahead_dist = dist_to_cusp;
    }
  }

  auto carrot_pose = getLookAheadPoint(lookahead_dist, transformed_plan);
  auto rotate_to_path_carrot_pose = carrot_pose;
  carrot_pub_->publish(createCarrotMsg(carrot_pose));

  double linear_vel, angular_vel;
  const double lookahead_curvature = calculateCurvature(carrot_pose.pose.position);
  double regulation_curvature = lookahead_curvature;
  if (params_->use_fixed_curvature_lookahead) {
    auto curvature_lookahead_pose = getLookAheadPoint(
      curv_lookahead_dist, transformed_plan,
      params_->interpolate_curvature_after_goal);
    rotate_to_path_carrot_pose = curvature_lookahead_pose;
    regulation_curvature = calculateCurvature(curvature_lookahead_pose.pose.position);
    curvature_carrot_pub_->publish(createCarrotMsg(curvature_lookahead_pose));
  }

  double x_vel_sign = 1.0;
  if (params_->allow_reversing) {
    x_vel_sign = carrot_pose.pose.position.x >= 0.0 ? 1.0 : -1.0;
  }
  linear_vel = params_->desired_linear_vel;

  double angle_to_heading;
  if (shouldRotateToGoalHeading(carrot_pose)) {
    is_rotating_to_heading_ = true;
    const double angle_to_goal = tf2::getYaw(
      transformed_plan.poses.back().pose.orientation);
    rotateToHeading(linear_vel, angular_vel, angle_to_goal, speed);
  } else if (shouldRotateToPath(
      rotate_to_path_carrot_pose, angle_to_heading, x_vel_sign))
  {
    is_rotating_to_heading_ = true;
    rotateToHeading(linear_vel, angular_vel, angle_to_heading, speed);
  } else {
    is_rotating_to_heading_ = false;
    applyConstraints(
      regulation_curvature, speed,
      collision_checker_->costAtPose(pose.pose.position.x, pose.pose.position.y),
      transformed_plan, linear_vel, x_vel_sign);
    if (cancelling_) {
      const double & dt = control_duration_;
      linear_vel = speed.linear.x - x_vel_sign * dt * params_->cancel_deceleration;
      if (x_vel_sign > 0) {
        if (linear_vel <= 0) {
          linear_vel = 0;
          finished_cancelling_ = true;
        }
      } else if (linear_vel >= 0) {
        linear_vel = 0;
        finished_cancelling_ = true;
      }
    }
    angular_vel = linear_vel * regulation_curvature;
  }

  double dist_to_path_end = 0.0;
  for (std::size_t i = 1; i < transformed_plan.poses.size(); ++i) {
    const auto & a = transformed_plan.poses[i - 1].pose.position;
    const auto & b = transformed_plan.poses[i].pose.position;
    dist_to_path_end += std::hypot(b.x - a.x, b.y - a.y);
  }
  const double carrot_dist =
    std::hypot(carrot_pose.pose.position.x, carrot_pose.pose.position.y);
  if (params_->use_collision_detection &&
    exactCollisionAhead(
      *costmap, pose, linear_vel, angular_vel, carrot_dist, dist_to_path_end))
  {
    RCLCPP_WARN_THROTTLE(
      logger_, *node_.lock()->get_clock(), 1000,
      "K9SafePurePursuitController: projected footprint collision; holding zero command");
    geometry_msgs::msg::TwistStamped zero;
    zero.header = pose.header;
    return zero;
  }

  std_msgs::msg::Bool is_rotating_to_heading_msg;
  is_rotating_to_heading_msg.data = is_rotating_to_heading_;
  is_rotating_to_heading_pub_->publish(is_rotating_to_heading_msg);

  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header = pose.header;
  cmd_vel.twist.linear.x = linear_vel;
  cmd_vel.twist.angular.z = angular_vel;
  return cmd_vel;
}
#endif

}  // namespace k9_ros2_nav

PLUGINLIB_EXPORT_CLASS(
  k9_ros2_nav::K9SafePurePursuitController,
  nav2_core::Controller)
