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

#include <QHBoxLayout>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QPushButton>
#include <QMessageBox>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QTime>
#include <QColor>

#include "RobotMonitorPanel.hpp"
#include "StandardNames.hpp"

namespace rmf_visualization_rviz2_plugins {

//==============================================================================

RobotMonitorPanel::RobotMonitorPanel(QWidget* parent)
: rviz_common::Panel(parent)
{
    const auto default_qos =
        rclcpp::SystemDefaultsQoS().durability_volatile().keep_last(100).reliable();
    
    _node = std::make_shared<rclcpp::Node>("robot_monitor_panel_node");
    
    // Subscribe to fleet states
    _fleet_state_sub = _node->create_subscription<FleetState>(
        "/fleet_states", default_qos, [&](FleetState::UniquePtr msg)
        {
            fleet_state_callback(std::move(msg));
        });
    
    // Subscribe to task summaries
    _task_summary_sub = _node->create_subscription<TaskSummary>(
        "/task_summary", default_qos, [&](TaskSummary::UniquePtr msg)
        {
            task_summary_callback(std::move(msg));
        });
    
    create_layout();
    create_connections();
    
    // Start ROS thread
    _thread = std::thread([&]()
        {
            rclcpp::spin(_node);
        });
    
    _status_label->setText("Robot Monitor Panel running...");
}

//==============================================================================

RobotMonitorPanel::~RobotMonitorPanel()
{
    if (_thread.joinable())
    {
        _thread.join();
        rclcpp::shutdown();
    }
}

//==============================================================================

void RobotMonitorPanel::load(const rviz_common::Config& config)
{
    rviz_common::Panel::load(config);
}

//==============================================================================

void RobotMonitorPanel::save(rviz_common::Config config) const
{
    rviz_common::Panel::save(config);
}

//==============================================================================

void RobotMonitorPanel::create_layout()
{
    QVBoxLayout* main_layout = new QVBoxLayout;
    
    // Control group
    main_layout->addWidget(create_control_group_box());
    
    // Table group
    main_layout->addWidget(create_table_group_box());
    
    setLayout(main_layout);
}

//==============================================================================

QGroupBox* RobotMonitorPanel::create_control_group_box()
{
    QGroupBox* control_group = new QGroupBox("Controls");
    QHBoxLayout* control_layout = new QHBoxLayout;
    
    QPushButton* refresh_button = new QPushButton("Refresh");
    connect(refresh_button, &QPushButton::clicked, this, &RobotMonitorPanel::refresh_data);
    
    _status_label = new QLabel("Initializing...");
    _status_label->setStyleSheet("color: blue; font-weight: bold;");
    
    control_layout->addWidget(refresh_button);
    control_layout->addWidget(_status_label);
    control_layout->addStretch();
    
    control_group->setLayout(control_layout);
    return control_group;
}

//==============================================================================

QGroupBox* RobotMonitorPanel::create_table_group_box()
{
    QGroupBox* table_group = new QGroupBox("Robot Task Monitor");
    QVBoxLayout* table_layout = new QVBoxLayout;
    
    setup_table();
    table_layout->addWidget(_robot_table);
    
    table_group->setLayout(table_layout);
    return table_group;
}

//==============================================================================

void RobotMonitorPanel::setup_table()
{
    _robot_table = new QTableWidget;
    
    // Set up table headers
    QStringList headers;
    headers << "Robot" << "Initial Position" << "Current Position" << "Pickup" << "Drop" 
            << "Battery %" << "Mode" << "Task Status";
    
    _robot_table->setColumnCount(headers.size());
    _robot_table->setHorizontalHeaderLabels(headers);
    
    // Set table properties
    _robot_table->setAlternatingRowColors(true);
    _robot_table->setSelectionBehavior(QAbstractItemView::SelectRows);
    _robot_table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    _robot_table->horizontalHeader()->setStretchLastSection(true);
    _robot_table->horizontalHeader()->setSectionResizeMode(QHeaderView::Interactive);
    
    // Set column widths
    _robot_table->setColumnWidth(COL_ROBOT, 80);
    _robot_table->setColumnWidth(COL_INITIAL_POS, 120);
    _robot_table->setColumnWidth(COL_CURRENT_POS, 120);
    _robot_table->setColumnWidth(COL_PICKUP, 100);
    _robot_table->setColumnWidth(COL_DROP, 100);
    _robot_table->setColumnWidth(COL_BATTERY, 80);
    _robot_table->setColumnWidth(COL_MODE, 100);
    _robot_table->setColumnWidth(COL_TASK_STATUS, 100);
    
    // Set up update timer
    _update_timer = new QTimer(this);
    connect(_update_timer, &QTimer::timeout, this, &RobotMonitorPanel::update_table);
    _update_timer->start(1000); // Update every second
}

//==============================================================================

void RobotMonitorPanel::create_connections()
{
    // Connections are set up in setup_table() and create_control_group_box()
}

//==============================================================================

void RobotMonitorPanel::fleet_state_callback(FleetState::UniquePtr msg)
{
    std::unique_lock<std::mutex> lock(_data_mutex);
    
    for (const auto& robot_state : msg->robots)
    {
        std::string robot_name = robot_state.name;
        
        // Initialize robot data if not exists
        if (_robot_data.find(robot_name) == _robot_data.end())
        {
            _robot_data[robot_name] = RobotInfo();
            _robot_data[robot_name].robot_name = robot_name;
            _robot_data[robot_name].fleet_name = msg->name;
            _robot_data[robot_name].has_initial_position = false;
        }
        
        RobotInfo& robot_info = _robot_data[robot_name];
        
        // Store initial position on first update
        if (!robot_info.has_initial_position)
        {
            robot_info.initial_x = robot_state.location.x;
            robot_info.initial_y = robot_state.location.y;
            robot_info.has_initial_position = true;
        }
        
        // Update current position and status
        robot_info.current_x = robot_state.location.x;
        robot_info.current_y = robot_state.location.y;
        robot_info.battery_percent = robot_state.battery_percent;
        robot_info.mode = get_mode_string(robot_state.mode.mode);
    }
}

//==============================================================================

void RobotMonitorPanel::task_summary_callback(TaskSummary::UniquePtr msg)
{
    std::unique_lock<std::mutex> lock(_data_mutex);
    
    std::string task_id = msg->task_id;
    std::string robot_name = msg->robot_name;
    
    // Store task assignment
    if (_task_assignments.find(robot_name) == _task_assignments.end())
    {
        _task_assignments[robot_name] = std::unordered_map<std::string, TaskSummary>();
    }
    
    _task_assignments[robot_name][task_id] = *msg;
    
    // Update robot data if robot exists
    if (_robot_data.find(robot_name) != _robot_data.end())
    {
        RobotInfo& robot_info = _robot_data[robot_name];
        robot_info.task_id = task_id;
        robot_info.task_status = msg->status;
        
        // Parse task description for pickup/drop locations
        if (msg->task_profile.description.task_type.type == 2) // DELIVERY
        {
            robot_info.pickup_location = msg->task_profile.description.delivery.pickup_place_name;
            robot_info.drop_location = msg->task_profile.description.delivery.dropoff_place_name;
        }
        else if (msg->task_profile.description.task_type.type == 1) // LOOP
        {
            robot_info.pickup_location = msg->task_profile.description.loop.start_name;
            robot_info.drop_location = msg->task_profile.description.loop.finish_name;
        }
        else
        {
            robot_info.pickup_location = "";
            robot_info.drop_location = "";
        }
    }
}

//==============================================================================

std::string RobotMonitorPanel::get_mode_string(uint8_t mode) const
{
    switch (mode)
    {
        case 0: return "Idle";
        case 1: return "Charging";
        case 2: return "Moving";
        case 3: return "Paused";
        case 4: return "Waiting";
        case 5: return "Emergency";
        case 6: return "Going Home";
        case 7: return "Dock/Clean";
        case 8: return "Adapter Error";
        default: return "Unknown";
    }
}

//==============================================================================



//==============================================================================

void RobotMonitorPanel::update_table()
{
    std::unique_lock<std::mutex> lock(_data_mutex);
    
    // Clear existing rows
    _robot_table->setRowCount(0);
    
    // Add robot data to table
    int row = 0;
    for (const auto& pair : _robot_data)
    {
        const RobotInfo& robot_info = pair.second;
        
        _robot_table->insertRow(row);
        
        // Robot name
        _robot_table->setItem(row, COL_ROBOT, 
            new QTableWidgetItem(QString::fromStdString(robot_info.robot_name)));
        
        // Initial position
        QString initial_pos = QString("(%.1f, %.1f)").arg(robot_info.initial_x).arg(robot_info.initial_y);
        _robot_table->setItem(row, COL_INITIAL_POS, new QTableWidgetItem(initial_pos));
        
        // Current position
        QString current_pos = QString("(%.1f, %.1f)").arg(robot_info.current_x).arg(robot_info.current_y);
        _robot_table->setItem(row, COL_CURRENT_POS, new QTableWidgetItem(current_pos));
        
        // Pickup location
        _robot_table->setItem(row, COL_PICKUP, 
            new QTableWidgetItem(QString::fromStdString(robot_info.pickup_location)));
        
        // Drop location
        _robot_table->setItem(row, COL_DROP, 
            new QTableWidgetItem(QString::fromStdString(robot_info.drop_location)));
        
        // Battery percentage
        QString battery = QString("%.1f%%").arg(robot_info.battery_percent * 100.0);
        _robot_table->setItem(row, COL_BATTERY, new QTableWidgetItem(battery));
        
        // Mode
        _robot_table->setItem(row, COL_MODE, 
            new QTableWidgetItem(QString::fromStdString(robot_info.mode)));
        
        // Task status
        _robot_table->setItem(row, COL_TASK_STATUS, 
            new QTableWidgetItem(QString::fromStdString(robot_info.task_status)));
        
        // Color coding for task status
        QTableWidgetItem* status_item = _robot_table->item(row, COL_TASK_STATUS);
        if (robot_info.task_status == "active" || robot_info.task_status == "underway")
        {
            status_item->setBackground(QColor(144, 238, 144)); // Light green
        }
        else if (robot_info.task_status == "completed")
        {
            status_item->setBackground(QColor(173, 216, 230)); // Light blue
        }
        else if (robot_info.task_status == "failed" || robot_info.task_status == "error")
        {
            status_item->setBackground(QColor(255, 182, 193)); // Light red
        }
        
        row++;
    }
    
    // Update status
    QString status_text = QString("Monitoring %1 robots | Last update: %2")
        .arg(_robot_data.size())
        .arg(QTime::currentTime().toString("hh:mm:ss"));
    _status_label->setText(status_text);
}

//==============================================================================

void RobotMonitorPanel::refresh_data()
{
    // Clear existing data
    std::unique_lock<std::mutex> lock(_data_mutex);
    _robot_data.clear();
    _task_assignments.clear();
    lock.unlock();
    
    // Update table immediately
    update_table();
    
    _status_label->setText("Data refreshed...");
}

//==============================================================================

} // namespace rmf_visualization_rviz2_plugins

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
    rmf_visualization_rviz2_plugins::RobotMonitorPanel,
    rviz_common::Panel) 