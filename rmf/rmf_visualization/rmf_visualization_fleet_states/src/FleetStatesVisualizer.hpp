#ifndef SRC__FLEETSTATESVISUALIZER_HPP
#define SRC__FLEETSTATESVISUALIZER_HPP

#include <rclcpp/rclcpp.hpp>

#include <rmf_visualization_msgs/msg/rviz_param.hpp>
#include <rmf_fleet_msgs/msg/fleet_state.hpp>

#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <unordered_map>
#include <unordered_set>
#include <string>
#include <vector>

//==============================================================================
class FleetStatesVisualizer : public rclcpp::Node
{
public:
  using RvizParam = rmf_visualization_msgs::msg::RvizParam;
  using FleetState = rmf_fleet_msgs::msg::FleetState;
  using Marker = visualization_msgs::msg::Marker;
  using MarkerArray = visualization_msgs::msg::MarkerArray;
  using Color = std_msgs::msg::ColorRGBA;

  /// Constructor
  FleetStatesVisualizer(
    const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  void publish_markers() const;

  // Store current active level (map name)
  std::string _current_level;

  // ROS2 subscriptions and publisher
  rclcpp::Subscription<RvizParam>::SharedPtr _param_sub;
  rclcpp::Subscription<FleetState>::SharedPtr _fleet_sub;
  rclcpp::Publisher<MarkerArray>::SharedPtr _marker_pub;

  // Map robot name to a unique marker ID
  std::unordered_map<std::string, std::size_t> _ids;

  // Track which fleet names have a declared parameter radius
  std::unordered_set<std::string> _declared_radius;

  // Control size of the nose marker
  double _nose_scale;

  // Auto-incrementing ID generator for markers
  std::size_t _next_available_id;

  // -------------------- Added for Robot Color Management --------------------

  // Map from robot name to assigned color (r,g,b)
  std::unordered_map<std::string, std::tuple<float, float, float>> _robot_colors;

  // Predefined color palette
  std::vector<std::tuple<float, float, float>> _color_palette = {
    {1.0f, 0.0f, 0.0f},   // Red
    {0.0f, 1.0f, 0.0f},   // Green
    {0.0f, 0.0f, 1.0f},   // Blue
    {1.0f, 1.0f, 0.0f},   // Yellow
    {1.0f, 0.0f, 1.0f},   // Magenta
    {0.0f, 1.0f, 1.0f},   // Cyan
    {1.0f, 0.5f, 0.0f},   // Orange
    {0.5f, 0.0f, 1.0f},   // Violet
    {0.3f, 0.9f, 0.2f},   // Lime
    {0.6f, 0.2f, 0.7f}    // Purple
  };

  // Track which index of color palette to assign next
  std::size_t _color_index = 0;

  // Assign a unique color for a robot if not already assigned
  std::tuple<float, float, float> get_or_assign_color(const std::string& robot_name)
  {
    auto it = _robot_colors.find(robot_name);
    if (it != _robot_colors.end())
      return it->second;

    auto color = _color_palette[_color_index % _color_palette.size()];
    _robot_colors[robot_name] = color;
    ++_color_index;
    return color;
  }
};

#endif // SRC__FLEETSTATESVISUALIZER_HPP
