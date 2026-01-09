#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import math

class FakeImuPublisher(Node):
    def __init__(self):
        super().__init__('fake_imu_publisher')
        self.publisher_ = self.create_publisher(Imu, '/imu/data', 10)
        self.timer = self.create_timer(0.1, self.publish_imu)  # 10 Hz
        self.get_logger().info('Fake IMU Publisher started')
        
    def publish_imu(self):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        
        # Fake orientation (quaternion)
        t = self.get_clock().now().nanoseconds / 1e9
        msg.orientation.w = math.cos(t / 4)
        msg.orientation.x = 0.0
        msg.orientation.y = 0.0
        msg.orientation.z = math.sin(t / 4)
        
        self.publisher_.publish(msg)

def main():
    rclpy.init()
    node = FakeImuPublisher()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
