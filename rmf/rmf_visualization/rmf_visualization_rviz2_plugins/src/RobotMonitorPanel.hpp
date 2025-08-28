/*
 * Copyright (C) 2020 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/

#ifndef RMF_VISUALIZATION_RVIZ2_PLUGINS__SRC__ROBOTMONITORPANEL_HPP
#define RMF_VISUALIZATION_RVIZ2_PLUGINS__SRC__ROBOTMONITORPANEL_HPP

#include <mutex>
#include <thread>
#include <unordered_map>
#include <string>
#include <vector>

#include <QTableWidget>
#include <QHeaderView>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QGroupBox>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>
#include <rmf_fleet_msgs/msg/fleet_state.hpp>
#include <rmf_task_msgs/msg/task_summary.hpp>

#include <rviz_common/panel.hpp>

namespace rmf_visualization_rviz2_plugins {

struct RobotInfo {
    std::string robot_name;
    std::string fleet_name;
    double initial_x;
    double initial_y;
    double current_x;
    double current_y;
    std::string pickup_location;
    std::string drop_location;
    double battery_percent;
    std::string mode;
    std::string task_id;
    std::string task_type;
    std::string task_status;
    bool has_initial_position;
};

class RobotMonitorPanel : public rviz_common::Panel
{
    Q_OBJECT

public:
    using FleetState = rmf_fleet_msgs::msg::FleetState;
    using TaskSummary = rmf_task_msgs::msg::TaskSummary;

    RobotMonitorPanel(QWidget* parent = 0);
    ~RobotMonitorPanel();

    virtual void load(const rviz_common::Config& config);
    virtual void save(rviz_common::Config config) const;

protected Q_SLOTS:
    void update_table();
    void refresh_data();

private:
    void create_layout();
    void create_connections();
    void setup_table();
    
    QGroupBox* create_control_group_box();
    QGroupBox* create_table_group_box();

    void fleet_state_callback(FleetState::UniquePtr msg);
    void task_summary_callback(TaskSummary::UniquePtr msg);
    
    std::string get_mode_string(uint8_t mode) const;

    // UI Components
    QTableWidget* _robot_table;
    QLabel* _status_label;
    QTimer* _update_timer;
    
    // ROS Components
    rclcpp::Node::SharedPtr _node;
    rclcpp::Subscription<FleetState>::SharedPtr _fleet_state_sub;
    rclcpp::Subscription<TaskSummary>::SharedPtr _task_summary_sub;
    
    // Data storage
    std::thread _thread;
    std::mutex _data_mutex;
    std::unordered_map<std::string, RobotInfo> _robot_data;
    std::unordered_map<std::string, std::unordered_map<std::string, TaskSummary>> _task_assignments;
    
    // Table column indices
    static const int COL_ROBOT = 0;
    static const int COL_INITIAL_POS = 1;
    static const int COL_CURRENT_POS = 2;
    static const int COL_PICKUP = 3;
    static const int COL_DROP = 4;
    static const int COL_BATTERY = 5;
    static const int COL_MODE = 6;
    static const int COL_TASK_STATUS = 7;
};

} // namespace rmf_visualization_rviz2_plugins

#endif // RMF_VISUALIZATION_RVIZ2_PLUGINS__SRC__ROBOTMONITORPANEL_HPP 