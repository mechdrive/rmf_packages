#!/usr/bin/env python3
# Test panel: Pickup/Dropoff columns use /task_api_responses pickup/dropoff place fields only

import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from PyQt5.QtWidgets import (QApplication, QMainWindow, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget, QLabel, QHeaderView, QHBoxLayout, QPushButton)
from PyQt5.QtCore import Qt, QTimer, QMutex
from PyQt5.QtGui import QFont
import threading
import json
from datetime import datetime
from rmf_fleet_msgs.msg import FleetState, RobotState
from rmf_task_msgs.msg import ApiResponse, DispatchCommand
import os
from openpyxl import Workbook, load_workbook
import re
from rclpy.time import Time
from collections import defaultdict

# This panel uses ROS 2 simulation time for all timing calculations (task assignment, completion, durations).
# To ensure correct behavior, launch with use_sim_time:=true or set the parameter before node creation.
# Example launch (Python):
#   Node(
#       package='rmf_robot_monitor_panel',
#       executable='simple_robot_panel',
#       parameters=[{'use_sim_time': True}],
#   )
# All timing (self.node.get_clock().now()) will now reflect simulation time, not wall-clock time.

class TestPanel(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Robot Monitor Panel (Test: Pickup/Dropoff from /task_api_responses)")
        self.setGeometry(100, 100, 1400, 800)  # Increased window size
        self.data_mutex = QMutex()
        # ROS2 node with sim time
        rclpy.init()
        from rclpy.parameter import Parameter
        self.node = rclpy.create_node(
            'simple_robot_panel',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )
        fleet_state_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, depth=10)
        self.fleet_state_sub = self.node.create_subscription(
            FleetState,
            '/fleet_states',
            self.fleet_state_callback,
            fleet_state_qos
        )
        self.api_response_sub = self.node.create_subscription(
            ApiResponse,
            '/task_api_responses',
            self.api_response_callback,
            10
        )
        robot_state_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE, depth=10)
        self.robot_state_sub = self.node.create_subscription(
            RobotState,
            '/robot_state',
            self.robot_state_callback,
            robot_state_qos
        )
        self.dispatch_request_sub = self.node.create_subscription(
            DispatchCommand,
            '/rmf_task/dispatch_request',
            self.dispatch_request_callback,
            10
        )
        self.robot_data = {}
        self.task_pick_drop = {}  # task_id -> (pickup_place, dropoff_place)
        self.task_assignment_time = {}  # task_id -> dispatch time
        self.task_completion_time = {}  # task_id -> completion time
        self.task_home_position = {}    # task_id -> (x, y)
        self.task_return_home_time = {} # task_id -> datetime
        self.last_completed_task = {}  # robot_name -> (task_id, duration)
        self.initial_position = {}  # robot_name -> (x, y)
        self.completed_tasks = []  # List of dicts for completed tasks
        # Initialize pickup/dropoff counters
        self.pickup_counts = defaultdict(int)  # pickup_place -> count
        self.dropoff_counts = defaultdict(int)  # dropoff_place -> count
        # Initialize first_task_assignment_time to current simulation time
        self.first_task_assignment_time = self.node.get_clock().now()
        self.node.get_logger().info(f"Panel initialized at simulation time: {self.first_task_assignment_time.nanoseconds / 1e9:.2f}s")
        # Create a new JSON file for each run with date and time in the filename
        from datetime import datetime
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.completed_tasks_json_path = os.path.join(
            '/home/ubuntu/logs',
            f'robot_tasks_log_{timestamp}.json'
        )
        print(f"[INFO] Completed tasks will be logged to: {self.completed_tasks_json_path}")
        # For actual speed calculation
        self.last_pose_time = {}  # robot_name: (x, y, sim_time)
        self.setup_ui()
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_table)
        self.timer.start(1000)
        self.ros_spin_thread = threading.Thread(target=self.ros_spin, daemon=True)
        self.ros_spin_thread.start()
        self.node.get_logger().info('Test Robot Panel started')

    def setup_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        layout = QVBoxLayout(central_widget)
        title_label = QLabel("Robot Monitor Panel (Test: Pickup/Dropoff from /task_api_responses)")
        title_label.setFont(QFont("Arial", 16, QFont.Bold))
        title_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(title_label)
        self.status_label = QLabel("Status: Initializing...")
        self.status_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self.status_label)
        
        # Pickup/Dropoff Summary Table
        self.summary_table = QTableWidget()
        self.summary_table.setColumnCount(3)
        self.summary_table.setHorizontalHeaderLabels([
            "Location Type", "Location Name", "Count"
        ])
        header_summary = self.summary_table.horizontalHeader()
        if header_summary:
            for i in range(3):
                header_summary.setSectionResizeMode(i, QHeaderView.ResizeMode.ResizeToContents)
        layout.addWidget(QLabel("Pickup/Dropoff Summary"))
        layout.addWidget(self.summary_table)
        
        # Live tasks table
        self.live_table = QTableWidget()
        self.live_table.setColumnCount(9)
        self.live_table.setHorizontalHeaderLabels([
            "Robot Name", "Battery (%)", "Mode", "Task ID", "Pickup Location", "Dropoff Location", "Position (x, y)", "Actual Speed (m/s)", "Task Completion Duration (s)"
        ])
        header = self.live_table.horizontalHeader()
        if header:
            for i in range(9):
                header.setSectionResizeMode(i, QHeaderView.ResizeMode.ResizeToContents)
        layout.addWidget(QLabel("Live Tasks"))
        layout.addWidget(self.live_table)
        # Completed tasks table
        self.completed_table = QTableWidget()
        self.completed_table.setColumnCount(8)
        self.completed_table.setHorizontalHeaderLabels([
            "Robot Name", "Battery (%)", "Mode", "Task ID", "Pickup Location", "Dropoff Location", "Position (x, y)", "Task Completion Duration (s)"
        ])
        header2 = self.completed_table.horizontalHeader()
        if header2:
            for i in range(8):
                header2.setSectionResizeMode(i, QHeaderView.ResizeMode.ResizeToContents)
        layout.addWidget(QLabel("Completed Tasks"))
        layout.addWidget(self.completed_table)
        button_layout = QHBoxLayout()
        refresh_btn = QPushButton("Refresh")
        refresh_btn.clicked.connect(self.update_table)
        button_layout.addWidget(refresh_btn)
        clear_btn = QPushButton("Clear")
        clear_btn.clicked.connect(self.clear_table)
        button_layout.addWidget(clear_btn)
        layout.addLayout(button_layout)
        # Add throughput label at the bottom
        self.throughput_label = QLabel("Throughput: N/A")
        self.throughput_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(self.throughput_label)

    def ros_spin(self):
        try:
            rclpy.spin(self.node)
        except Exception as e:
            print(f"ROS spin error: {e}")

    def dispatch_request_callback(self, msg):
        if msg.type == 1:  # TYPE_AWARD
            self.data_mutex.lock()
            try:
                # Track the first task assignment time using simulation time (keep for throughput)
                # Only update if this is the first actual task (not just initialization)
                if len(self.completed_tasks) == 0 and not hasattr(self, '_first_actual_task_assigned'):
                    self.first_task_assignment_time = self.node.get_clock().now()
                    self._first_actual_task_assigned = True
                    self.node.get_logger().info(f"First actual task assigned at simulation time: {self.first_task_assignment_time.nanoseconds / 1e9:.2f}s")
            finally:
                self.data_mutex.unlock()

    def log_completed_task_to_json(self, robot_name, task_id, pickup, dropoff, duration):
        # Update pickup and dropoff counters
        if pickup != "N/A":
            self.pickup_counts[pickup] += 1
        if dropoff != "N/A":
            self.dropoff_counts[dropoff] += 1
            
        task_entry = {
            "robot_name": robot_name,
            "task_id": task_id,
            "pickup": pickup,
            "dropoff": dropoff,
            "task_completion_duration": duration
        }
        self.completed_tasks.append(task_entry)
        # --- Add summary at the top of the JSON file ---
        num_pallets = len(self.completed_tasks)
        total_time_window = 0.0
        throughput_rate = 0.0
        total_time_hms = "0s"
        
        # Always calculate time window from panel initialization or first task assignment
        current_sim_time = self.node.get_clock().now()
        total_time_window = (current_sim_time.nanoseconds - self.first_task_assignment_time.nanoseconds) / 1e9
        throughput_rate = num_pallets / total_time_window if total_time_window > 0 else 0
        
        # Format as H:M:S
        hours = int(total_time_window // 3600)
        minutes = int((total_time_window % 3600) // 60)
        seconds = int(total_time_window % 60)
        if hours > 0:
            total_time_hms = f"{hours}h {minutes}m {seconds}s"
        elif minutes > 0:
            total_time_hms = f"{minutes}m {seconds}s"
        else:
            total_time_hms = f"{seconds}s"
        
        # Create pickup/dropoff summary
        pickup_summary = {location: count for location, count in self.pickup_counts.items()}
        dropoff_summary = {location: count for location, count in self.dropoff_counts.items()}
            
        summary = {
            "total_tasks_completed": num_pallets,
            "total_sim_time_sec": total_time_window,
            "total_sim_time_hms": total_time_hms,
            "throughput_rate_tasks_per_sec": throughput_rate,
            "pickup_locations": pickup_summary,
            "dropoff_locations": dropoff_summary
        }
        # Write summary and all completed tasks to JSON file
        try:
            with open(self.completed_tasks_json_path, 'w') as f:
                json.dump({"summary": summary, "tasks": self.completed_tasks}, f, indent=2)
        except Exception as e:
            print(f"[ERROR] Could not write JSON file: {e}")

        # --- Real-time throughput update using simulation time ---
        if hasattr(self, 'throughput_label'):
            self.throughput_label.setText(
                f"Throughput: {num_pallets} tasks completed in {total_time_window:.1f}s (sim) | "
                f"Rate: {throughput_rate:.3f} tasks/sec | Latest: {task_id} ({duration:.1f}s)"
            )

    def fleet_state_callback(self, msg):
        print("[DEBUG] fleet_state_callback called, robots:", [r.name for r in msg.robots])
        self.data_mutex.lock()
        try:
            for robot in msg.robots:
                robot_name = robot.name
                prev_task_id = self.robot_data.get(robot_name, {}).get('task_id')
                new_task_id = robot.task_id  # This could be empty or ParkRobot...
                print(f"[DEBUG] {robot_name}: prev_task_id={prev_task_id}, new_task_id={new_task_id}")
                # Define what is an active/known task id (e.g., starts with 'compose.dispatch-', 'delivery_', etc.)
                def is_active_task_id(task_id):
                    # Accept dispatch-, delivery_, loop_, clean_ and similar patterns
                    return (
                        bool(task_id)
                        and (
                            re.match(r'^\w+\.dispatch-', task_id)
                            or re.match(r'^delivery_', task_id)
                            or re.match(r'^loop_', task_id)
                            or re.match(r'^clean_', task_id)
                        )
                        and not task_id.startswith('patrol.dispatch-')
                    )
                # --- NEW: Set assignment time when robot starts executing a new active task ---
                if is_active_task_id(new_task_id) and not is_active_task_id(prev_task_id):
                    if new_task_id not in self.task_assignment_time:
                        self.task_assignment_time[new_task_id] = self.node.get_clock().now()
                        print(f"[DEBUG] Set assignment time for {robot_name} task {new_task_id} at {self.task_assignment_time[new_task_id].nanoseconds}")
                # If previous was active and new is not, record completion
                if is_active_task_id(prev_task_id) and not is_active_task_id(new_task_id):
                    if prev_task_id in self.task_assignment_time and prev_task_id not in self.task_completion_time:
                        completion_time = self.node.get_clock().now()
                        self.task_completion_time[prev_task_id] = completion_time
                        assign_time = self.task_assignment_time[prev_task_id]
                        print(f"[DEBUG] completion_time: {completion_time.nanoseconds}, assign_time: {assign_time.nanoseconds}")
                        duration = (completion_time.nanoseconds - assign_time.nanoseconds) / 1e9
                        print(f"[DEBUG] Calculated duration for {robot_name} ({prev_task_id}): {duration}")
                        self.last_completed_task[robot_name] = (prev_task_id, duration)
                        print(f"[DEBUG] Task {prev_task_id} completed for {robot_name} at {completion_time.nanoseconds}, duration: {duration:.1f}s")
                        # Log completed task to JSON and completed_tasks list
                        pickup, dropoff = self.task_pick_drop.get(prev_task_id, ("N/A", "N/A"))
                        self.log_completed_task_to_json(robot_name, prev_task_id, pickup, dropoff, duration)
                # If new task_id is active, clear last_completed_task for this robot (new timing will start)
                if is_active_task_id(new_task_id):
                    if robot_name in self.last_completed_task:
                        del self.last_completed_task[robot_name]
                # Always update the robot's task_id in the data BEFORE table refresh
                position = (robot.location.x, robot.location.y) if hasattr(robot, 'location') else None
                speed_limit = getattr(robot, 'speed_limit', None)
                if robot_name not in self.robot_data:
                    self.robot_data[robot_name] = {}
                self.robot_data[robot_name].update({
                    'battery': robot.battery_percent,
                    'mode': robot.mode.mode,
                    'task_id': new_task_id,  # Always update, even if empty or ParkRobot...
                    'last_update': self.node.get_clock().now(),
                    'location': position
                })
        finally:
            self.data_mutex.unlock()

    def api_response_callback(self, msg):
        try:
            print(f"[TEST] Raw /task_api_responses msg.json_msg: {msg.json_msg}")
            data = json.loads(msg.json_msg)
            print(f"[TEST] Parsed JSON: {json.dumps(data, indent=2)}")
            task_id = data['state']['booking']['id']
            # Extract pickup and dropoff from correct location
            pickup = dropoff = "N/A"
            try:
                pickup = data['state']['detail']['pickup'].get('place', 'N/A')
                dropoff = data['state']['detail']['dropoff'].get('place', 'N/A')
            except Exception as e:
                print(f"[TEST] Error extracting pickup/dropoff: {e}")
            # Find robot assigned to this task
            robot_name = None
            now = self.node.get_clock().now()
            self.data_mutex.lock()
            try:
                for name, rdata in self.robot_data.items():
                    if rdata.get('task_id') == task_id:
                        robot_name = name
                        # Store home position (x, y) if available
                        pos = rdata.get('location', None)
                        if pos:
                            self.task_home_position[task_id] = pos
                        break
                self.task_pick_drop[task_id] = (pickup, dropoff)
                # Do not set assignment time here; use dispatch_request_callback for timing
            finally:
                self.data_mutex.unlock()
            print(f"[TEST] Task {task_id}: Pickup={pickup}, Dropoff={dropoff}, Robot={robot_name}")
        except Exception as e:
            print(f"[TEST] Error parsing /task_api_responses: {e}")

    '''def api_response_callback(self, msg):
        try:
            print(f"[TEST] Raw /task_api_responses msg.json_msg: {msg.json_msg}")
            data = json.loads(msg.json_msg)
            print(f"[TEST] Parsed JSON: {json.dumps(data, indent=2)}")
            task_id = data['state']['booking']['id']
            # Extract pickup and dropoff from activities
            pickup = dropoff = "N/A"
            try:
                activities = data['state']['detail']['phases'][0]['activity']['description']['activities']
                for act in activities:
                    if act['category'] == 'pickup':
                        pickup = act['description'].get('place', 'N/A')
                    if act['category'] == 'dropoff':
                        dropoff = act['description'].get('place', 'N/A')
            except Exception as e:
                print(f"[TEST] Error extracting pickup/dropoff: {e}")
            # Find robot assigned to this task
            robot_name = None
            now = self.node.get_clock().now()
            self.data_mutex.lock()
            try:
                for name, rdata in self.robot_data.items():
                    if rdata.get('task_id') == task_id:
                        robot_name = name
                        # Store home position (x, y) if available
                        pos = rdata.get('location', None)
                        if pos:
                            self.task_home_position[task_id] = pos
                        break
                self.task_pick_drop[task_id] = (pickup, dropoff)
                # Do not set assignment time here; use dispatch_request_callback for timing
            finally:
                self.data_mutex.unlock()
            print(f"[TEST] Task {task_id}: Pickup={pickup}, Dropoff={dropoff}, Robot={robot_name}")
        except Exception as e:
            print(f"[TEST] Error parsing /task_api_responses: {e}") '''

    def robot_state_callback(self, msg):
        print(f"[DEBUG] robot_state_callback called for {msg.name}")
        robot_name = msg.name
        self.data_mutex.lock()
        try:
            # Store initial position if not already set
            position = (msg.location.x, msg.location.y)
            if robot_name not in self.initial_position:
                self.initial_position[robot_name] = position
            # Get speed limit from approach_speed_limit
            speed_from_topic = msg.location.approach_speed_limit
            # If robot is moving and has a path, use the next waypoint's speed limit if available
            if hasattr(msg, 'mode') and hasattr(msg, 'path') and msg.mode.mode == 2 and len(msg.path) > 0:
                next_waypoint = msg.path[0]
                if hasattr(next_waypoint, 'obey_approach_speed_limit') and next_waypoint.obey_approach_speed_limit:
                    speed_from_topic = next_waypoint.approach_speed_limit
            # --- Actual speed calculation ---
            actual_speed = 0.0
            t = msg.location.t.sec + msg.location.t.nanosec * 1e-9
            if robot_name in self.last_pose_time:
                last_x, last_y, last_t = self.last_pose_time[robot_name]
                dist = ((msg.location.x - last_x)**2 + (msg.location.y - last_y)**2)**0.5
                dt = t - last_t
                if dt > 0:
                    actual_speed = dist / dt
            self.last_pose_time[robot_name] = (msg.location.x, msg.location.y, t)
            # Store in robot_data
            if robot_name not in self.robot_data:
                self.robot_data[robot_name] = {}
            # Also update position from /robot_state for accuracy
            position = (msg.location.x, msg.location.y)
            self.robot_data[robot_name].update({
                'location': position,
                'speed_limit': speed_from_topic,
                'actual_speed': actual_speed,
                'initial_position': self.initial_position[robot_name],
            })
        finally:
            self.data_mutex.unlock()

    def get_mode_string(self, mode):
        mode_strings = {
            0: "IDLE", 1: "CHARGING", 2: "MOVING", 3: "PAUSED", 4: "WAITING", 5: "EMERGENCY", 6: "GOING_HOME", 7: "DOCKING", 8: "ADAPTER_ERROR", 9: "CLEANING"
        }
        return mode_strings.get(mode, f"UNKNOWN({mode})")

    def update_summary_table(self):
        """Update the pickup/dropoff summary table"""
        total_tasks = len(self.completed_tasks)
        if total_tasks == 0:
            self.summary_table.setRowCount(0)
            return
            
        # Combine pickup and dropoff data
        summary_data = []
        
        # Add pickup locations
        for location, count in self.pickup_counts.items():
            summary_data.append(("Pickup", location, count))
            
        # Add dropoff locations
        for location, count in self.dropoff_counts.items():
            summary_data.append(("Dropoff", location, count))
        
        # Sort by count (descending)
        summary_data.sort(key=lambda x: x[2], reverse=True)
        
        # Update table
        self.summary_table.setRowCount(len(summary_data))
        for row, (location_type, location_name, count) in enumerate(summary_data):
            self.summary_table.setItem(row, 0, QTableWidgetItem(location_type))
            self.summary_table.setItem(row, 1, QTableWidgetItem(location_name))
            self.summary_table.setItem(row, 2, QTableWidgetItem(str(count)))

    def update_table(self):
        print("[DEBUG] update_table called, robot_data:", self.robot_data)
        self.data_mutex.lock()
        try:
            robot_data_copy = self.robot_data.copy()
            task_pick_drop_copy = self.task_pick_drop.copy()
            last_completed_task_copy = self.last_completed_task.copy()
            completed_tasks_copy = list(self.completed_tasks)
        finally:
            self.data_mutex.unlock()
        
        # --- UPDATE SUMMARY TABLE ---
        self.update_summary_table()
        
        # --- LIVE TASKS TABLE ---
        live_rows = len(robot_data_copy)
        self.live_table.setRowCount(live_rows)
        for row, (robot_name, data) in enumerate(robot_data_copy.items()):
            task_id = data.get('task_id', '')  # Default to empty string if not present
            print(f"[DEBUG] Table row for {robot_name}: task_id={task_id}")
            self.live_table.setItem(row, 0, QTableWidgetItem(robot_name))
            battery = data.get('battery', 0.0)
            self.live_table.setItem(row, 1, QTableWidgetItem(f"{battery:.1f}"))
            mode = data.get('mode', 0)
            self.live_table.setItem(row, 2, QTableWidgetItem(self.get_mode_string(mode)))
            self.live_table.setItem(row, 3, QTableWidgetItem(task_id))
            pickup, dropoff = ("N/A", "N/A")
            if task_id in task_pick_drop_copy:
                pickup, dropoff = task_pick_drop_copy[task_id]
            self.live_table.setItem(row, 4, QTableWidgetItem(pickup))
            self.live_table.setItem(row, 5, QTableWidgetItem(dropoff))
            pos = data.get('location', None)
            pos_str = f"({pos[0]:.2f}, {pos[1]:.2f})" if pos else "N/A"
            self.live_table.setItem(row, 6, QTableWidgetItem(pos_str))
            actual_speed = data.get('actual_speed', 0.0)
            self.live_table.setItem(row, 7, QTableWidgetItem(f"{actual_speed:.3f}"))
            # Task Completion Duration (s)
            completion_duration = ''
            if robot_name in last_completed_task_copy:
                _, duration = last_completed_task_copy[robot_name]
                print(f"[DEBUG] Displaying duration for {robot_name}: {duration} (with +8s)")
                completion_duration = f"{duration:.1f}"
            self.live_table.setItem(row, 8, QTableWidgetItem(completion_duration))
        # --- COMPLETED TASKS TABLE ---
        self.completed_table.setRowCount(len(completed_tasks_copy))
        for idx, task in enumerate(completed_tasks_copy):
            self.completed_table.setItem(idx, 0, QTableWidgetItem(task['robot_name']))
            self.completed_table.setItem(idx, 1, QTableWidgetItem(""))
            self.completed_table.setItem(idx, 2, QTableWidgetItem(""))
            self.completed_table.setItem(idx, 3, QTableWidgetItem(task['task_id']))
            self.completed_table.setItem(idx, 4, QTableWidgetItem(task['pickup']))
            self.completed_table.setItem(idx, 5, QTableWidgetItem(task['dropoff']))
            self.completed_table.setItem(idx, 6, QTableWidgetItem(""))
            self.completed_table.setItem(idx, 7, QTableWidgetItem(f"{task['task_completion_duration']:.1f}" if task['task_completion_duration'] is not None else ""))
        robot_count = len(robot_data_copy)
        self.status_label.setText(f"Status: Monitoring {robot_count} robots | Last update: {datetime.now().strftime('%H:%M:%S')}")

        # Throughput calculation (count of completed tasks over time window)
        if completed_tasks_copy:
            num_tasks = len(completed_tasks_copy)
            
            # Calculate time window from panel initialization to now (simulation time)
            current_sim_time = self.node.get_clock().now()
            total_time_window = (current_sim_time.nanoseconds - self.first_task_assignment_time.nanoseconds) / 1e9
            throughput_rate = num_tasks / total_time_window if total_time_window > 0 else 0
            
            # Convert to human-readable format (minutes and seconds)
            minutes = int(total_time_window // 60)
            seconds = int(total_time_window % 60)
            time_str = f"{minutes}m {seconds}s" if minutes > 0 else f"{seconds}s"
            
            self.throughput_label.setText(
                f"Throughput: {num_tasks} tasks completed in {time_str} (sim) | "
                f"Rate: {throughput_rate:.3f} tasks/sec"
            )
        else:
            self.throughput_label.setText("Throughput: N/A")

    def clear_table(self):
        self.data_mutex.lock()
        try:
            self.robot_data.clear()
            self.task_pick_drop.clear()
            self.robot_state_data = {}
            self.completed_tasks.clear()
            self.pickup_counts.clear()
            self.dropoff_counts.clear()
        finally:
            self.data_mutex.unlock()
        self.live_table.setRowCount(0)
        self.completed_table.setRowCount(0)
        self.summary_table.setRowCount(0)
        self.status_label.setText("Status: Table cleared")

    def closeEvent(self, event):
        try:
            rclpy.shutdown()
        except:
            pass
        event.accept()

def main():
    try:
        app = QApplication(sys.argv)
        panel = TestPanel()
        panel.show()
        sys.exit(app.exec_())
    except Exception as e:
        print(f"Application error: {e}")

if __name__ == '__main__':
    main()
