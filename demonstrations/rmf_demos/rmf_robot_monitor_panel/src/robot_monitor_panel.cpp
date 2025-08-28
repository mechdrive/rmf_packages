#include "rmf_robot_monitor_panel/robot_monitor_panel.hpp"

#include <QHeaderView>
#include <QApplication>
#include <QStyle>
#include <QFont>
#include <QColor>

#include <chrono>
#include <iomanip>
#include <sstream>
#include <unordered_map>
#include <rmf_task_msgs/msg/dispatch_command.hpp>
#include <rclcpp/qos.hpp>

namespace rmf_robot_monitor_panel
{

RobotMonitorPanel::RobotMonitorPanel(QWidget* parent)
: rviz_common::Panel(parent)
, node_(nullptr)
, robot_table_(nullptr)
, task_queue_table_(nullptr)
, throughput_display_(nullptr)
, total_robots_label_(nullptr)
, active_tasks_label_(nullptr)
, completed_tasks_label_(nullptr)
, system_utilization_bar_(nullptr)
, update_timer_(nullptr)
, metrics_timer_(nullptr)
{
}

RobotMonitorPanel::~RobotMonitorPanel()
{
  if (update_timer_) {
    update_timer_->stop();
  }
  if (metrics_timer_) {
    metrics_timer_->stop();
  }
}

void RobotMonitorPanel::onInitialize()
{
  // Create ROS 2 node
  node_ = std::make_shared<rclcpp::Node>("rmf_robot_monitor_panel");
  
  setupUI();
  setupSubscriptions();
  
  // Setup timers for UI updates
  update_timer_ = new QTimer(this);
  connect(update_timer_, &QTimer::timeout, this, &RobotMonitorPanel::updateRobotTable);
  update_timer_->start(1000); // Update every second
  
  metrics_timer_ = new QTimer(this);
  connect(metrics_timer_, &QTimer::timeout, this, &RobotMonitorPanel::updateThroughputMetrics);
  metrics_timer_->start(5000); // Update metrics every 5 seconds
}

void RobotMonitorPanel::setupUI()
{
  auto layout = new QVBoxLayout(this);
  
  // Title
  auto title_label = new QLabel("RMF Robot Monitor");
  title_label->setAlignment(Qt::AlignCenter);
  title_label->setFont(QFont("Arial", 14, QFont::Bold));
  layout->addWidget(title_label);
  
  // System Overview Group
  auto overview_group = new QGroupBox("System Overview");
  auto overview_layout = new QHBoxLayout(overview_group);
  
  total_robots_label_ = new QLabel("Total Robots: 0");
  active_tasks_label_ = new QLabel("Active Tasks: 0");
  completed_tasks_label_ = new QLabel("Completed Tasks: 0");
  
  overview_layout->addWidget(total_robots_label_);
  overview_layout->addWidget(active_tasks_label_);
  overview_layout->addWidget(completed_tasks_label_);
  
  layout->addWidget(overview_group);
  
  // System Utilization
  auto utilization_group = new QGroupBox("System Utilization");
  auto utilization_layout = new QVBoxLayout(utilization_group);
  
  system_utilization_bar_ = new QProgressBar();
  system_utilization_bar_->setRange(0, 100);
  system_utilization_bar_->setValue(0);
  system_utilization_bar_->setFormat("Utilization: %p%");
  
  utilization_layout->addWidget(system_utilization_bar_);
  layout->addWidget(utilization_group);
  
  // Robot Status Table
  auto robot_group = new QGroupBox("Robot Status");
  auto robot_layout = new QVBoxLayout(robot_group);
  
  robot_table_ = new QTableWidget();
  robot_table_->setColumnCount(6);
  robot_table_->setHorizontalHeaderLabels({
    "Robot", "Fleet", "Status", "Speed (m/s)", "Current Task", "Battery %"
  });
  robot_table_->horizontalHeader()->setStretchLastSection(true);
  robot_table_->setAlternatingRowColors(true);
  robot_table_->setMaximumHeight(200);
  
  robot_layout->addWidget(robot_table_);
  layout->addWidget(robot_group);
  
  // Task Queue Table
  auto task_group = new QGroupBox("Task Queue");
  auto task_layout = new QVBoxLayout(task_group);
  
  task_queue_table_ = new QTableWidget();
  task_queue_table_->setColumnCount(5);
  task_queue_table_->setHorizontalHeaderLabels({
    "Task ID", "Type", "Status", "Assigned Robot", "Progress"
  });
  task_queue_table_->horizontalHeader()->setStretchLastSection(true);
  task_queue_table_->setAlternatingRowColors(true);
  task_queue_table_->setMaximumHeight(150);
  
  task_layout->addWidget(task_queue_table_);
  layout->addWidget(task_group);
  
  // Throughput Metrics
  auto metrics_group = new QGroupBox("Throughput Metrics");
  auto metrics_layout = new QVBoxLayout(metrics_group);
  
  throughput_display_ = new QTextEdit();
  throughput_display_->setMaximumHeight(120);
  throughput_display_->setReadOnly(true);
  throughput_display_->setFont(QFont("Courier", 9));
  
  metrics_layout->addWidget(throughput_display_);
  layout->addWidget(metrics_group);
  
  setLayout(layout);
}

void RobotMonitorPanel::setupSubscriptions()
{
  // Subscribe to fleet states with transient_local durability
  rclcpp::QoS qos_profile(10);
  qos_profile.transient_local();
  fleet_state_sub_ = node_->create_subscription<rmf_fleet_msgs::msg::FleetState>(
    "fleet_states", qos_profile,
    std::bind(&RobotMonitorPanel::fleetStateCallback, this, std::placeholders::_1)
  );
  
  // Subscribe to task summaries
  task_summary_sub_ = node_->create_subscription<rmf_task_msgs::msg::TaskSummary>(
    "task_summaries", 10,
    std::bind(&RobotMonitorPanel::taskSummaryCallback, this, std::placeholders::_1)
  );
  
  // Subscribe to dispatch requests to record task start times
  dispatch_request_sub_ = node_->create_subscription<rmf_task_msgs::msg::DispatchCommand>(
    "/rmf_task/dispatch_request", 10,
    std::bind(&RobotMonitorPanel::dispatchRequestCallback, this, std::placeholders::_1)
  );
}

void RobotMonitorPanel::fleetStateCallback(const rmf_fleet_msgs::msg::FleetState::SharedPtr msg)
{
  fleet_states_[msg->name] = *msg;
  
  // Update location history and calculate robot speeds
  for (const auto& robot : msg->robots) {
    // Add current location to history
    robot_location_history_[robot.name].push_back(robot.location);
    
    // Keep only last 10 locations for speed calculation
    if (robot_location_history_[robot.name].size() > 10) {
      robot_location_history_[robot.name].pop_front();
    }
    
    robot_speeds_[robot.name] = calculateRobotSpeed(robot);

    // --- Task completion timing logic ---
    std::string robot_name = robot.name;
    std::string current_task_id = robot.task_id;
    auto it = robot_current_task_.find(robot_name);
    if (it != robot_current_task_.end()) {
      std::string prev_task_id = it->second;
      if (!prev_task_id.empty() && prev_task_id != current_task_id) {
        // Task has changed or finished
        rclcpp::Time completion_time = node_->now();
        task_completion_times_[prev_task_id] = completion_time;
        // Optionally, log or update UI
        // qDebug() << "Task" << QString::fromStdString(prev_task_id) << "completed by" << QString::fromStdString(robot_name) << "at" << completion_time.seconds();
      }
    }
    // Update the current task for this robot
    robot_current_task_[robot_name] = current_task_id;
  }
}

void RobotMonitorPanel::taskSummaryCallback(const rmf_task_msgs::msg::TaskSummary::SharedPtr msg)
{
  // Update task summaries
  bool found = false;
  for (auto& summary : task_summaries_) {
    if (summary.task_id == msg->task_id) {
      summary = *msg;
      found = true;
      break;
    }
  }
  
  if (!found) {
    task_summaries_.push_back(*msg);
  }
  
  // Count completed tasks
  if (msg->state == rmf_task_msgs::msg::TaskSummary::STATE_COMPLETED) {
    if (msg->fleet_name != "") {
      tasks_completed_[msg->fleet_name]++;
    }
  }
}

void RobotMonitorPanel::dispatchRequestCallback(const rmf_task_msgs::msg::DispatchCommand::SharedPtr msg)
{
  // Only record award (not cancel) requests
  if (msg->type == rmf_task_msgs::msg::DispatchCommand::TYPE_AWARD)
  {
    rclcpp::Time dispatch_time(msg->timestamp);
    task_start_times_[msg->task_id] = dispatch_time;
    // Optionally, update UI or log
    // qDebug() << "Task" << QString::fromStdString(msg->task_id) << "dispatched at" << dispatch_time.seconds();
  }
}

double RobotMonitorPanel::calculateRobotSpeed(const rmf_fleet_msgs::msg::RobotState& robot)
{
  auto& history = robot_location_history_[robot.name];
  if (history.size() < 2) {
    return 0.0;
  }
  
  // Calculate speed from location history
  const auto& loc1 = history[history.size() - 1];  // Current location
  const auto& loc0 = history[history.size() - 2];  // Previous location
  
  double dx = loc1.x - loc0.x;
  double dy = loc1.y - loc0.y;
  double dt = (loc1.t.sec - loc0.t.sec) + (loc1.t.nanosec - loc0.t.nanosec) * 1e-9;
  
  if (dt <= 0) {
    return 0.0;
  }
  
  return std::sqrt(dx*dx + dy*dy) / dt;
}

double RobotMonitorPanel::calculateThroughput()
{
  int total_completed = 0;
  for (const auto& [fleet, count] : tasks_completed_) {
    total_completed += count;
  }
  
  // Calculate tasks per hour (assuming we track this over time)
  auto now = std::chrono::system_clock::now();
  static auto start_time = now;
  auto duration = std::chrono::duration_cast<std::chrono::hours>(now - start_time).count();
  
  if (duration > 0) {
    return static_cast<double>(total_completed) / duration;
  }
  
  return 0.0;
}

void RobotMonitorPanel::updateRobotTable()
{
  updateRobotTableData();
}

void RobotMonitorPanel::updateTaskQueue()
{
  updateTaskQueueData();
}

void RobotMonitorPanel::updateThroughputMetrics()
{
  updateMetricsDisplay();
}

void RobotMonitorPanel::updateRobotTableData()
{
  int total_robots = 0;
  int active_robots = 0;
  
  robot_table_->setRowCount(0);
  
  for (const auto& [fleet_name, fleet_state] : fleet_states_) {
    for (const auto& robot : fleet_state.robots) {
      total_robots++;
      
      if (robot.mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_MOVING ||
          robot.mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_CLEANING) {
        active_robots++;
      }
      
      int row = robot_table_->rowCount();
      robot_table_->insertRow(row);
      
      // Robot name
      robot_table_->setItem(row, 0, new QTableWidgetItem(QString::fromStdString(robot.name)));
      
      // Fleet name
      robot_table_->setItem(row, 1, new QTableWidgetItem(QString::fromStdString(fleet_name)));
      
      // Status
      QString status;
      switch (robot.mode.mode) {
        case rmf_fleet_msgs::msg::RobotMode::MODE_IDLE:
          status = "Idle";
          break;
        case rmf_fleet_msgs::msg::RobotMode::MODE_CHARGING:
          status = "Charging";
          break;
        case rmf_fleet_msgs::msg::RobotMode::MODE_MOVING:
          status = "Moving";
          break;
        case rmf_fleet_msgs::msg::RobotMode::MODE_CLEANING:
          status = "Cleaning";
          break;
        case rmf_fleet_msgs::msg::RobotMode::MODE_GOING_HOME:
          status = "Going Home";
          break;
        case rmf_fleet_msgs::msg::RobotMode::MODE_DOCKING:
          status = "Docking";
          break;
        default:
          status = "Unknown";
      }
      robot_table_->setItem(row, 2, new QTableWidgetItem(status));
      
      // Speed
      double speed = robot_speeds_[robot.name];
      robot_table_->setItem(row, 3, new QTableWidgetItem(QString::number(speed, 'f', 2)));
      
      // Current task
      QString current_task = robot.task_id.empty() ? "None" : QString::fromStdString(robot.task_id);
      robot_table_->setItem(row, 4, new QTableWidgetItem(current_task));
      
      // Battery
      int battery_percent = static_cast<int>(robot.battery_percent * 100);
      robot_table_->setItem(row, 5, new QTableWidgetItem(QString::number(battery_percent) + "%"));
      
      // Color coding based on status
      if (robot.mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_IDLE) {
        robot_table_->item(row, 2)->setBackground(QColor(255, 255, 200)); // Light yellow
      } else if (robot.mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_MOVING) {
        robot_table_->item(row, 2)->setBackground(QColor(200, 255, 200)); // Light green
      } else if (robot.mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_CLEANING) {
        robot_table_->item(row, 2)->setBackground(QColor(200, 200, 255)); // Light blue
      }
    }
  }
  
  // Update overview labels
  total_robots_label_->setText(QString("Total Robots: %1").arg(total_robots));
  
  // Calculate system utilization
  double utilization = total_robots > 0 ? (static_cast<double>(active_robots) / total_robots) * 100.0 : 0.0;
  system_utilization_bar_->setValue(static_cast<int>(utilization));
}

void RobotMonitorPanel::updateTaskQueueData()
{
  int active_tasks = 0;
  int completed_tasks = 0;
  
  task_queue_table_->setRowCount(0);
  
  for (const auto& task : task_summaries_) {
    if (task.state == rmf_task_msgs::msg::TaskSummary::STATE_COMPLETED) {
      completed_tasks++;
    } else if (task.state == rmf_task_msgs::msg::TaskSummary::STATE_ACTIVE ||
               task.state == rmf_task_msgs::msg::TaskSummary::STATE_PENDING) {
      active_tasks++;
    }
    
    int row = task_queue_table_->rowCount();
    task_queue_table_->insertRow(row);
    
    // Task ID
    task_queue_table_->setItem(row, 0, new QTableWidgetItem(QString::fromStdString(task.task_id)));
    
    // Task type
    QString task_type;
    switch (task.task_profile.description.task_type.type) {
      case rmf_task_msgs::msg::TaskType::TYPE_DELIVERY:
        task_type = "Delivery";
        break;
      case rmf_task_msgs::msg::TaskType::TYPE_LOOP:
        task_type = "Loop";
        break;
      case rmf_task_msgs::msg::TaskType::TYPE_CLEAN:
        task_type = "Clean";
        break;
      default:
        task_type = "Unknown";
    }
    task_queue_table_->setItem(row, 1, new QTableWidgetItem(task_type));
    
    // Status
    QString status;
    switch (task.state) {
      case rmf_task_msgs::msg::TaskSummary::STATE_PENDING:
        status = "Pending";
        break;
      case rmf_task_msgs::msg::TaskSummary::STATE_ACTIVE:
        status = "Active";
        break;
      case rmf_task_msgs::msg::TaskSummary::STATE_COMPLETED:
        status = "Completed";
        break;
      case rmf_task_msgs::msg::TaskSummary::STATE_FAILED:
        status = "Failed";
        break;
      default:
        status = "Unknown";
    }
    task_queue_table_->setItem(row, 2, new QTableWidgetItem(status));
    
    // Assigned robot
    QString assigned_robot = task.fleet_name.empty() ? "Unassigned" : QString::fromStdString(task.fleet_name);
    task_queue_table_->setItem(row, 3, new QTableWidgetItem(assigned_robot));
    
    // Progress (simplified)
    QString progress = "0%";
    if (task.state == rmf_task_msgs::msg::TaskSummary::STATE_COMPLETED) {
      progress = "100%";
    } else if (task.state == rmf_task_msgs::msg::TaskSummary::STATE_ACTIVE) {
      progress = "50%";
    }
    task_queue_table_->setItem(row, 4, new QTableWidgetItem(progress));
  }
  
  active_tasks_label_->setText(QString("Active Tasks: %1").arg(active_tasks));
  completed_tasks_label_->setText(QString("Completed Tasks: %1").arg(completed_tasks));
}

void RobotMonitorPanel::updateMetricsDisplay()
{
  double throughput = calculateThroughput();
  
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2);
  oss << "=== THROUGHPUT METRICS ===\n";
  oss << "Tasks/Hour: " << throughput << "\n";
  oss << "System Utilization: " << system_utilization_bar_->value() << "%\n";
  oss << "Total Robots: " << total_robots_label_->text().toStdString() << "\n";
  oss << "Active Tasks: " << active_tasks_label_->text().toStdString() << "\n";
  oss << "Completed Tasks: " << completed_tasks_label_->text().toStdString() << "\n";
  
  // Per-fleet metrics
  oss << "\n=== PER-FLEET METRICS ===\n";
  for (const auto& [fleet, count] : tasks_completed_) {
    oss << fleet << ": " << count << " tasks completed\n";
  }
  
  throughput_display_->setText(QString::fromStdString(oss.str()));
}

} // namespace rmf_robot_monitor_panel 