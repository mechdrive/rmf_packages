#include "FleetStatesVisualizer.hpp"

#include <rmf_fleet_msgs/msg/robot_state.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <unordered_map>
#include <cmath>

FleetStatesVisualizer::FleetStatesVisualizer(const rclcpp::NodeOptions& options)
: Node("fleet_states_visualizer", options),
  _next_available_id(0)
{
  RCLCPP_INFO(this->get_logger(), "Configuring fleet_states_visualizer...");

  _current_level = this->declare_parameter("initial_map_name", "L1");
  _nose_scale = this->declare_parameter("fleet_state_nose_scale", 0.5);

  _param_sub = this->create_subscription<RvizParam>(
    "rmf_visualization/parameters",
    rclcpp::SystemDefaultsQoS(),
    [=](RvizParam::ConstSharedPtr msg)
    {
      if (!msg->map_name.empty() && msg->map_name != _current_level)
      {
        _current_level = msg->map_name;
        publish_markers();
      }
    });

  const auto qos = rclcpp::SystemDefaultsQoS().reliable().keep_last(100);
  _fleet_sub = this->create_subscription<FleetState>(
    "/fleet_states",
    qos,
    [=](FleetState::ConstSharedPtr msg)
    {
      using RobotState = rmf_fleet_msgs::msg::RobotState;
      using Location = rmf_fleet_msgs::msg::Location;

      auto set_pose = [](const Location& loc, Marker& marker, double dx=0, double dy=0)
      {
        marker.pose.position.x = loc.x + dx;
        marker.pose.position.y = loc.y + dy;
        marker.pose.position.z = 0.0;
        marker.pose.orientation.w = 1.0;
      };

      auto fill_markers = [&](const RobotState& state, double radius, std::size_t id, MarkerArray& marker_array)
      {
        const auto& loc = state.location;
        Marker body_marker;
        body_marker.header.frame_id = "map";
        body_marker.header.stamp = loc.t;
        body_marker.ns = "body";
        body_marker.id = id;
        body_marker.type = Marker::CUBE;
        body_marker.action = Marker::MODIFY;
        set_pose(loc, body_marker);
        body_marker.scale.x = 2.0 * radius;
        body_marker.scale.y = 2.0 * radius;
        body_marker.scale.z = 2.0 * radius;
        body_marker.lifetime = rclcpp::Duration::from_seconds(1.0);

        // Assign color based on name
        static const std::unordered_map<std::string, std::tuple<float, float, float>> robot_color_map = {
          {"rgv1", {1.0f, 0.0f, 0.0f}}, // red
          {"rgv2", {0.0f, 1.0f, 0.0f}}, // green
          {"rgv3", {0.0f, 0.0f, 1.0f}}, // blue
          {"rgv4", {1.0f, 1.0f, 0.0f}}, // yellow
          {"rgv5", {1.0f, 0.0f, 1.0f}}, // magenta
          {"rgv6", {0.0f, 1.0f, 1.0f}}, // cyan
          {"asrsRobot7", {1.0f, 0.5f, 0.0f}}, // orange
          {"asrsRobot8", {0.5f, 0.0f, 1.0f}}, // violet
          {"asrsRrobot9", {0.3f, 0.9f, 0.2f}}, // lime
          {"asrsRobot10", {0.6f, 0.2f, 0.7f}} // purple
        };

        auto [r, g, b] = robot_color_map.count(state.name)
                          ? robot_color_map.at(state.name)
                          : std::make_tuple(1.0f, 1.0f, 1.0f); // default white

        body_marker.color.r = r;
        body_marker.color.g = g;
        body_marker.color.b = b;
        body_marker.color.a = 1.0;

        Marker nose_marker = body_marker;
        nose_marker.ns = "nose";
        nose_marker.type = Marker::CUBE;
        set_pose(loc, nose_marker, radius * std::cos(loc.yaw), radius * std::sin(loc.yaw));
        nose_marker.scale.x = _nose_scale * radius;
        nose_marker.scale.y = _nose_scale * radius;
        nose_marker.scale.z = _nose_scale * radius;

        Marker text_marker = body_marker;
        text_marker.ns = "name";
        text_marker.type = Marker::TEXT_VIEW_FACING;
        set_pose(loc, text_marker, 2.0 * radius * std::cos(loc.yaw - 0.7853), 2.0 * radius * std::sin(loc.yaw - 0.7853));
        text_marker.text = state.name;
        text_marker.scale.z = 0.3;

        marker_array.markers.push_back(body_marker);
        marker_array.markers.push_back(nose_marker);
        marker_array.markers.push_back(text_marker);
      };

      if (msg->robots.empty())
        return;

      auto marker_array = std::make_unique<MarkerArray>();
      for (const auto& robot : msg->robots)
      {
        if (robot.name.empty() || robot.location.level_name != _current_level)
          continue;

        if (_ids.find(robot.name) == _ids.end())
        {
          _ids[robot.name] = _next_available_id++;
          if (_declared_radius.find(msg->name) == _declared_radius.end())
          {
            declare_parameter(msg->name + "_radius", 0.5);
            _declared_radius.insert(msg->name);
          }
        }

        double radius = 0.5;
        get_parameter(msg->name + "_radius", radius);
        fill_markers(robot, radius, _ids[robot.name], *marker_array);
      }

      if (!marker_array->markers.empty())
        _marker_pub->publish(std::move(marker_array));
    });

  _marker_pub = this->create_publisher<MarkerArray>("/fleet_markers", qos);
  RCLCPP_INFO(this->get_logger(), "Running fleet_states_visualizer...");
}

void FleetStatesVisualizer::publish_markers() const
{
  // currently not implemented
}

RCLCPP_COMPONENTS_REGISTER_NODE(FleetStatesVisualizer)
