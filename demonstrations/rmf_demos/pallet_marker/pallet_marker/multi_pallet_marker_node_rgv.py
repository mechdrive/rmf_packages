import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Pose
from rmf_dispenser_msgs.msg import DispenserRequest
from rmf_fleet_msgs.msg import FleetState
from rmf_ingestor_msgs.msg import IngestorRequest
import math
import time

class MultiPalletMarkerNode(Node):
    def __init__(self):
        super().__init__('multi_pallet_marker_node')
        self.marker_pub = self.create_publisher(MarkerArray, '/pallet_markers', 10)

        self.robot_names = ['rgv1', 'rgv2', 'rgv3', 'rgv4']

        # Initialize pallets with proper structure
        self.pallets = [
            {'pickup': (64.4892,-41.4930), 'dropoff': (77.6869,-36.5439), 'state': 0, 'carrier': None, 'pickup_time': None, 'dropoff_time': None, 'target_guid': 'pick1', 'assigned_task_id': None, 'assigned_robot': None, 'current_dropoff': None},
            {'pickup': (68.0886,-41.5430), 'dropoff': (83.2860,-36.5938), 'state': 0, 'carrier': None, 'pickup_time': None, 'dropoff_time': None, 'target_guid': 'pick2', 'assigned_task_id': None, 'assigned_robot': None, 'current_dropoff': None},
            {'pickup': (71.7379,-41.5930), 'dropoff': (88.8851,-36.5938), 'state': 0, 'carrier': None, 'pickup_time': None, 'dropoff_time': None, 'target_guid': 'pick3', 'assigned_task_id': None, 'assigned_robot': None, 'current_dropoff': None},
            {'pickup': (77.689,-41.7930), 'dropoff': (94.5341,-36.6938), 'state': 0, 'carrier': None, 'pickup_time': None, 'dropoff_time': None, 'target_guid': 'pick4', 'assigned_task_id': None, 'assigned_robot': None, 'current_dropoff': None},
            {'pickup': (64.5391,-42.4929), 'dropoff': (77.6369, -36.0439), 'state': 0, 'carrier': None, 'pickup_time': None, 'dropoff_time': None, 'target_guid': 'pick1', 'assigned_task_id': None, 'assigned_robot': None, 'current_dropoff': None},
            {'pickup': (68.135,-42.648), 'dropoff': (83.2860, -36.1439), 'state': 0, 'carrier': None, 'pickup_time': None, 'dropoff_time': None, 'target_guid': 'pick2', 'assigned_task_id': None, 'assigned_robot': None, 'current_dropoff': None},
            {'pickup': (71.7379,-42.6928), 'dropoff': (88.8851, -36.0939), 'state': 0, 'carrier': None, 'pickup_time': None, 'dropoff_time': None, 'target_guid': 'pick3', 'assigned_task_id': None, 'assigned_robot': None, 'current_dropoff': None},
            {'pickup': (77.5870,-42.6928), 'dropoff': (94.5341, -36.1439), 'state': 0, 'carrier': None, 'pickup_time': None, 'dropoff_time': None, 'target_guid': 'pick4', 'assigned_task_id': None, 'assigned_robot': None, 'current_dropoff': None},

        ]

        # Subscribe to dispenser requests
        self.dispenser_sub = self.create_subscription(
            DispenserRequest,
            '/dispenser_requests',
            self.dispenser_request_callback,
            10
        )

        # Subscribe to fleet states
        self.fleet_sub = self.create_subscription(
            FleetState,
            '/fleet_states',
            self.fleet_state_callback,
            10
        )

        # Subscribe to fleet markers
        self.fleet_markers_sub = self.create_subscription(
            MarkerArray,
            '/fleet_markers',
            self.fleet_markers_callback,
            10
        )

        # Subscribe to ingestor requests
        self.ingestor_sub = self.create_subscription(
            IngestorRequest,
            '/ingestor_requests',
            self.ingestor_request_callback,
            10
        )
        
        # Store dispenser request mappings and robot states
        self.dispenser_requests = {}  # Maps request_guid to target_guid
        self.robot_states = {}  # Maps robot_name to robot state data
        self.fleet_markers_data = {}  # Maps robot_name to fleet marker position
        self.ingestor_requests = {}  # Maps request_guid to ingestor target_guid (d1, d2, ...)
        # --- NEW: Track drop marker assignments ---
        self.drop_marker_assignments = {}  # Maps drop_guid to list of assigned task_ids (one per location)

        # Define all dropoff locations for static marker display (multiple per guid)
        self.dropoff_locations = {
            'drop1': [(110.4587, -52.1729), (77.6369, -36.0439)],
            'drop2': [(118.41, -52.1729), (83.2860, -36.1439)],
            'drop3': [(126.3807, -52.1729), (88.8851, -36.0939)],
            'drop4': [(134.4128, -52.1729), (94.5341, -36.1439)],
        }
        # Initialize drop_marker_assignments for each guid as a list of None (one per location)
        for guid, locs in self.dropoff_locations.items():
            self.drop_marker_assignments[guid] = [None] * len(locs)

        self.timer = self.create_timer(0.05, self.timer_callback)

    def dispenser_request_callback(self, msg):
        """Handle dispenser request messages and map to pallet pickup locations"""
        self.dispenser_requests[msg.request_guid] = msg.target_guid
        self.get_logger().info(f"Dispenser request: {msg.request_guid} -> {msg.target_guid}")
        
        # Find which pallet this corresponds to
        for idx, pallet in enumerate(self.pallets):
            if pallet['target_guid'] == msg.target_guid:
                self.get_logger().info(f"Pallet {idx} (target_guid: {msg.target_guid}) has dispenser request: {msg.request_guid}")
                break

    def fleet_state_callback(self, msg):
        """Handle fleet state messages to track robot positions and task assignments"""
        for robot in msg.robots:
            robot_name = robot.name
            task_id = robot.task_id
            
            # Store robot state
            self.robot_states[robot_name] = {
                'x': robot.location.x,
                'y': robot.location.y,
                'yaw': robot.location.yaw,
                'task_id': task_id,
                'mode': robot.mode.mode,
                'battery': robot.battery_percent
            }
            
            # Check if this robot has a task that matches any dispenser request
            if task_id and task_id in self.dispenser_requests:
                target_guid = self.dispenser_requests[task_id]
                
                # Check if this task_id is already assigned to any marker
                already_assigned = any(p['assigned_task_id'] == task_id for p in self.pallets)
                if already_assigned:
                    continue  # Skip assignment if already assigned

                # Assign this task to the next available (unassigned) pallet with this target_guid
                for idx, pallet in enumerate(self.pallets):
                    if pallet['target_guid'] == target_guid and pallet['assigned_task_id'] is None:
                        pallet['assigned_task_id'] = task_id
                        pallet['assigned_robot'] = robot_name
                        self.get_logger().info(f"Robot {robot_name} assigned to Pallet {idx} (target_guid: {target_guid}) for task: {task_id}")
                        break
                # If all are assigned, do nothing (no reassignment)

    def fleet_markers_callback(self, msg):
        """Handle fleet markers to get exact robot positions for pickup marker positioning"""
        for marker in msg.markers:
            # Look for name markers to get robot names and positions
            if marker.ns == "name" and marker.text:
                robot_name = marker.text
                # Store the position of the robot's name marker (center of robot)
                self.fleet_markers_data[robot_name] = {
                    'x': marker.pose.position.x,
                    'y': marker.pose.position.y,
                    'z': marker.pose.position.z
                }
                self.get_logger().debug(f"Fleet marker for {robot_name}: x={marker.pose.position.x:.3f}, y={marker.pose.position.y:.3f}")

    def ingestor_request_callback(self, msg):
        self.ingestor_requests[msg.request_guid] = msg.target_guid
        self.get_logger().info(f"Ingestor request: {msg.request_guid} -> {msg.target_guid}")

        dropoff_guid = msg.target_guid
        task_id = msg.request_guid

        # --- NEW: Assign to the first available (unassigned) location for this guid ---
        if dropoff_guid in self.dropoff_locations:
            assigned = False
            for idx, assigned_task in enumerate(self.drop_marker_assignments[dropoff_guid]):
                if assigned_task is None:
                    self.drop_marker_assignments[dropoff_guid][idx] = task_id
                    dropoff_pos = self.dropoff_locations[dropoff_guid][idx]
                    self.get_logger().info(f"Drop marker {dropoff_guid} (location {idx}) assigned to task {task_id} at position {dropoff_pos}")
                    # Proceed with drop logic (update pallet state, etc.)
                    for pidx, pallet in enumerate(self.pallets):
                        if pallet['assigned_task_id'] == task_id:
                            pallet['current_dropoff'] = dropoff_pos
                            pallet['dropoff_time'] = time.time()
                            pallet['state'] = 4  # Mark as dropped
                            pallet['carrier'] = None  # No longer carried by robot
                            self.get_logger().info(f"Pallet {pidx} dropped at {dropoff_guid} (location {idx}) due to ingestor request.")
                    assigned = True
                    break
            if not assigned:
                self.get_logger().info(f"All drop locations for {dropoff_guid} are already assigned. No reassignment.")
        else:
            self.get_logger().warn(f"Unknown dropoff target_guid: {dropoff_guid}")

    def create_pallet_marker(self, frame_id, ns, marker_id, pose, color):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp.sec = 0
        marker.header.stamp.nanosec = 0
        marker.ns = ns
        marker.id = marker_id
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose = pose
        marker.scale.x = 0.6
        marker.scale.y = 0.5
        marker.scale.z = 0.25
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = color[3]
        return marker

    def distance(self, x1, y1, x2, y2):
        return math.sqrt((x1 - x2)**2 + (y1 - y2)**2)

    def timer_callback(self):
        marker_array = MarkerArray()
        marker_array.markers = []  # Ensure markers is a list for appending
        current_time = time.time()

        # Draw all dropoff markers at their original locations
        for i, (dropoff_name, pos) in enumerate(self.dropoff_locations.items()):
            dropoff_pose = Pose()
            dropoff_pose.position.x = pos[0]
            dropoff_pose.position.y = pos[1]
            dropoff_pose.position.z = 0.12
            dropoff_pose.orientation.w = 1.0
            marker_array.markers.append(
                self.create_pallet_marker("map", f"dropoff_{dropoff_name}", 100 + i, dropoff_pose, (0.6, 0.3, 0.0, 0.8))
            )

        for idx, pallet in enumerate(self.pallets):
            pickup = pallet['pickup']
            # Use dynamic dropoff if set, else default
            dropoff = pallet['current_dropoff'] if pallet['current_dropoff'] is not None else pallet['dropoff']
            state = pallet['state']
            robot = pallet['carrier']
            target_guid = pallet['target_guid']
            assigned_task_id = pallet['assigned_task_id']
            assigned_robot = pallet['assigned_robot']

            # Use a single ns and id for each pallet marker
            marker_ns = f"pallet_{idx}"
            marker_id = idx
            pose = Pose()
            # Set default color to dark blue for pickup
            color = (0.0, 0.0, 0.4, 0.8)  # Dark blue (moving/at pickup)

            if state == 4:
                # Dropped: show at dropoff, purple color (keep as before)
                pose.position.x = dropoff[0]
                pose.position.y = dropoff[1]
                pose.position.z = 0.13
                pose.orientation.w = 1.0
                color = (0.5, 0.0, 0.5, 1.0)
            elif assigned_robot and assigned_robot in self.robot_states and state == 0:
                # Moving: follow robot
                robot_state = self.robot_states[assigned_robot]
                pose.position.x = robot_state['x']
                pose.position.y = robot_state['y']
                pose.position.z = 1.0
                pose.orientation.w = 1.0
                color = (0.0, 0.0, 0.4, 0.8)  # Dark blue
            else:
                # At pickup
                pose.position.x = pickup[0]
                pose.position.y = pickup[1]
                pose.position.z = 0.12
                pose.orientation.w = 1.0
                color = (0.0, 0.0, 0.4, 0.8)  # Dark blue

            marker_array.markers.append(self.create_pallet_marker("map", marker_ns, marker_id, pose, color))

            # Process robot interactions for all robots using fleet states data
            for name in self.robot_names:
                if name in self.robot_states:
                    robot_state = self.robot_states[name]
                    robot_x = robot_state['x']
                    robot_y = robot_state['y']

                    if state == 0:
                        if self.distance(robot_x, robot_y, *pickup) < 0.6:
                            pallet['carrier'] = name
                            pallet['pickup_time'] = current_time
                            pallet['state'] = 1
                            self.get_logger().info(f"{name} reached pickup for pallet {idx} (target_guid: {target_guid}). Waiting to attach.")

                    elif state == 1 and robot == name:
                        if current_time - pallet['pickup_time'] >= 4.0:
                            pallet['state'] = 2
                            self.get_logger().info(f"{name} picked up pallet {idx} (target_guid: {target_guid}).")

                    elif state == 2 and robot == name:
                        # Check for ingestor dropoff
                        assigned_task_id = pallet.get('assigned_task_id')
                        if assigned_task_id and assigned_task_id in self.ingestor_requests:
                            ingestor_guid = self.ingestor_requests[assigned_task_id]
                            # Map ingestor_guid (d1, d2, d3, d4) to dropoff index
                            dropoff_idx = None
                            if ingestor_guid == 'ingestor_1':
                                dropoff_idx = 0
                            elif ingestor_guid == 'ingestor_2':
                                dropoff_idx = 1
                            elif ingestor_guid == 'ingestor_3':
                                dropoff_idx = 2
                            elif ingestor_guid == 'ingestor_4':
                                dropoff_idx = 3
                            if dropoff_idx is not None:
                                dropoff_pos = self.pallets[dropoff_idx]['dropoff']
                                if self.distance(robot_x, robot_y, *dropoff_pos) < 1.6:
                                    pallet['dropoff_time'] = current_time
                                    pallet['state'] = 3
                                    self.get_logger().info(f"{name} reached drop-off for pallet {idx} (target_guid: {target_guid}) at ingestor {ingestor_guid}. Waiting to release.")

                    elif state == 3 and robot == name:
                        pass  # Dropping is now handled by ingestor_request_callback only

                    # Marker logic for carried and dropped pallets
                    if state in [2, 3] and robot == name:
                        carried_pose = Pose()
                        carried_pose.position.z = 0.130
                        carried_pose.orientation.w = 1.0
                        marker_array.markers.append(self.create_pallet_marker(f'{name}/base_link', f"{name}_carried", idx * 4 + 2, carried_pose, (1.0, 1.0, 0.0, 1.0)))

        self.marker_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = MultiPalletMarkerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
