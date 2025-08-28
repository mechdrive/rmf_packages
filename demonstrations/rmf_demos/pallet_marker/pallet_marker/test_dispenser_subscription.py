#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rmf_dispenser_msgs.msg import DispenserRequest
import time

class DispenserRequestPublisher(Node):
    def __init__(self):
        super().__init__('dispenser_request_publisher')
        self.publisher = self.create_publisher(DispenserRequest, '/dispenser_requests', 10)
        self.timer = self.create_timer(5.0, self.publish_request)
        self.request_count = 0
        
    def publish_request(self):
        msg = DispenserRequest()
        msg.time.sec = 0
        msg.time.nanosec = 0
        
        # Cycle through the target_guid values: p11, p22, p33, p44
        target_guids = ['p11', 'p22', 'p33', 'p44']
        current_guid = target_guids[self.request_count % len(target_guids)]
        
        msg.request_guid = f"delivery.dispatch-{self.request_count}"
        msg.target_guid = current_guid
        msg.transporter_type = "rgvRobot"
        msg.items = []
        
        self.publisher.publish(msg)
        self.get_logger().info(f"Published dispenser request: {msg.request_guid} -> {msg.target_guid}")
        self.request_count += 1

def main(args=None):
    rclpy.init(args=args)
    publisher = DispenserRequestPublisher()
    
    try:
        rclpy.spin(publisher)
    except KeyboardInterrupt:
        pass
    finally:
        publisher.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main() 