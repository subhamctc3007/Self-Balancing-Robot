#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TwistStamped
from scipy.spatial.transform import Rotation

import math

class PID_Controller(Node):
    def __init__(self):
        super().__init__('PID_Controller')

        self.kp = 100.0
        self.ki = 1.0
        self.kd = 10.0

        self.max_velocity = 1.5
        self.pitch = 0.0
        self.pitch_rate = 0.0

        # Fetching data from the imu, subscribing to /imu and calling imu_callback function
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu',
            self.imu_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )

        self.control_timer = self.create_timer(
            0.01,     # 100 Hz, rate at which we update the control signal
            self.control_loop
        )

        self.get_logger().info(f'PID_Controller Started | Kp={self.kp}')

    def imu_callback(self, msg):
        # converting quaternions to roll pitch yaw
        quat = [
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w
        ]
        rotation = Rotation.from_quat(quat)
        roll, pitch, yaw = rotation.as_euler('xyz')
        self.pitch = pitch
        self.pitch_rate = msg.angular_velocity.y

    def control_loop(self):

        if math.fabs(self.pitch) > 1.0:
            # disable controller if robot leans more than 1.0 rad
            velocity = 0.0
        else:
            velocity = (self.kp * self.pitch) + (self.kd * self.pitch_rate)
            
        velocity = max(min(velocity, self.max_velocity), -self.max_velocity)

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'

        cmd.twist.linear.x = velocity
        cmd.twist.linear.y = 0.0
        cmd.twist.linear.z = 0.0

        cmd.twist.angular.x = 0.0
        cmd.twist.angular.y = 0.0
        cmd.twist.angular.z = 0.0

        self.cmd_pub.publish(cmd)

        self.get_logger().info(f'Pitch: {self.pitch:+.3f} rad | Pitch_Rate: {self.pitch_rate:+.3f} rad/s | Cmd Vel: {velocity:+.3f} m/s')

def main(args=None):
    rclpy.init(args=args)
    node = PID_Controller()
    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    stop_msg = TwistStamped()
    node.cmd_pub.publish(stop_msg)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()