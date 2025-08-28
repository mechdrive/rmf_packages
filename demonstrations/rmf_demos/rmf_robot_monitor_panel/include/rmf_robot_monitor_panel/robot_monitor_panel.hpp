#ifndef RMF_ROBOT_MONITOR_PANEL_HPP_
#define RMF_ROBOT_MONITOR_PANEL_HPP_

#include <QWidget>
#include <QTableWidget>
#include <QLabel>
#include <QTimer>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGroupBox>
#include <QProgressBar>
#include <QTextEdit>
#include <deque>

#include <rclcpp/rclcpp.hpp>
#include <rmf_fleet_msgs/msg/fleet_state.hpp>
#include <rmf_task_msgs/msg/task_summary.hpp>
#include <rmf_task_msgs/msg/task_profile.hpp>
#include <rmf_task_msgs/msg/dispatch_command.hpp>

#include <rviz_common/panel.hpp>

namespace rmf_robot_monitor_panel
{

class RobotMonitorPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit RobotMonitorPanel(QWidget* parent = nullptr);
  ~RobotMonitorPanel();

protected:
  void onInitialize() override;

private slots:
  void updateRobotTable();
  void updateTaskQueue();
  void updateThroughputMetrics();

private:
  // ROS 2 components
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<rmf_fleet_msgs::msg::FleetState>::SharedPtr fleet_state_sub_;
  rclcpp::Subscription<rmf_task_msgs::msg::TaskSummary>::SharedPtr task_summary_sub_;
  rclcpp::Subscription<rmf_task_msgs::msg::DispatchCommand>::SharedPtr dispatch_request_sub_;
  
  // UI components
  QTableWidget* robot_table_;
  QTableWidget* task_queue_table_;
  QTextEdit* throughput_display_;
  QLabel* total_robots_label_;
  QLabel* active_tasks_label_;
  QLabel* completed_tasks_label_;
  QProgressBar* system_utilization_bar_;
  
  // Data storage
  std::map<std::string, rmf_fleet_msgs::msg::FleetState> fleet_states_;
  std::vector<rmf_task_msgs::msg::TaskSummary> task_summaries_;
  std::map<std::string, double> robot_speeds_;
  std::map<std::string, int> tasks_completed_;
  std::map<std::string, std::deque<rmf_fleet_msgs::msg::Location>> robot_location_history_;
  
  // Task timing and robot-task tracking
  std::unordered_map<std::string, rclcpp::Time> task_start_times_; // task_id -> start time
  std::unordered_map<std::string, rclcpp::Time> task_completion_times_; // task_id -> completion time
  std::unordered_map<std::string, std::string> robot_current_task_; // robot_name -> task_id
  
  // Timers
  QTimer* update_timer_;
  QTimer* metrics_timer_;
  
  // Callbacks
  void fleetStateCallback(const rmf_fleet_msgs::msg::FleetState::SharedPtr msg);
  void taskSummaryCallback(const rmf_task_msgs::msg::TaskSummary::SharedPtr msg);
  void dispatchRequestCallback(const rmf_task_msgs::msg::DispatchCommand::SharedPtr msg);
  
  // Helper functions
  void setupUI();
  void setupSubscriptions();
  double calculateRobotSpeed(const rmf_fleet_msgs::msg::RobotState& robot);
  double calculateThroughput();
  void updateRobotTableData();
  void updateTaskQueueData();
  void updateMetricsDisplay();
};

} // namespace rmf_robot_monitor_panel

#endif // RMF_ROBOT_MONITOR_PANEL_HPP_ 