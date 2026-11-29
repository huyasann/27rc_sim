#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_navfn_planner/navfn_planner.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "yaml-cpp/yaml.h"

namespace fishbot_terrain_planner
{
class TerrainNavfnPlanner : public nav2_navfn_planner::NavfnPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    nav2_navfn_planner::NavfnPlanner::configure(parent, name, tf, costmap);
    auto node = parent.lock();
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".terrain_file", rclcpp::ParameterValue(std::string("")));
    std::string path;
    node->get_parameter(name + ".terrain_file", path);
    const auto document = YAML::LoadFile(path);
    surfaces_.clear();
    for (const auto & item : document["surfaces"]) {
      Surface surface;
      for (std::size_t i = 0; i < 4; ++i) {surface.bounds[i] = item["bounds"][i].as<double>();}
      for (std::size_t i = 0; i < 3; ++i) {surface.plane[i] = item["plane"][i].as<double>();}
      surfaces_.push_back(surface);
    }
    if (surfaces_.empty()) {throw std::runtime_error("No known terrain surfaces loaded");}
    RCLCPP_INFO(node->get_logger(), "Loaded %zu drivable surfaces for path heights", surfaces_.size());
  }

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    auto path = nav2_navfn_planner::NavfnPlanner::createPlan(start, goal);
    for (auto & stamped : path.poses) {
      const double x = stamped.pose.position.x;
      const double y = stamped.pose.position.y;
      double height = 0.01;
      for (const auto & surface : surfaces_) {
        if (x >= surface.bounds[0] && x <= surface.bounds[1] &&
          y >= surface.bounds[2] && y <= surface.bounds[3])
        {
          height = std::max(height, surface.plane[0] * x + surface.plane[1] * y + surface.plane[2]);
        }
      }
      stamped.pose.position.z = height + 0.001;
    }
    return path;
  }

private:
  struct Surface {std::array<double, 4> bounds; std::array<double, 3> plane;};
  std::vector<Surface> surfaces_;
};
}  // namespace fishbot_terrain_planner

PLUGINLIB_EXPORT_CLASS(fishbot_terrain_planner::TerrainNavfnPlanner, nav2_core::GlobalPlanner)
