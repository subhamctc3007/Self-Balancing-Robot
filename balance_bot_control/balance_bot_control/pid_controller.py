#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped

from scipy.spatial.transform import Rotation

import math

class PID_Controller(Node):
    def __init__(self):
        super().__init__('PID_Controller', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        # ---------------- Tuning variables ----------------
        # Inner loop: pitch error (rad) -> wheel velocity command (m/s)
        self.kp = 10.0
        self.ki = 0.1
        self.kd = 1.0
        self.inner_i_limit = 0.3      # max contribution of the inner integral (m/s)

        # Outer loop: velocity error (m/s) -> pitch setpoint (rad)
        self.kv_p = 0.32
        self.kv_i = 0.08
        self.kv_d = 0.0               # keep 0 at first, odom velocity is noisy
        self.outer_i_limit = 0.1      # max contribution of the outer integral (rad)
        self.max_pitch_sp = 0.15      # max pitch setpoint the outer loop may ask for (rad)

        self.target_velocity = 0.0    # m/s, 0 = stay in place
        self.max_velocity = 0.5       # m/s, matches the +-10 rad/s wheel limit
        self.max_tilt = 1.0           # rad, controller disabled beyond this
        self.dt = 0.01                # s, must match the timer period below
        self.debug_log = False        # set True to print pitch / setpoint / command
        # --------------------------------------------------

        # State
        self.pitch = 0.0
        self.pitch_rate = 0.0
        self.v_meas = 0.0

        self.inner_integral = 0.0
        self.outer_integral = 0.0
        self.prev_v_err = 0.0

        # Fetching data from the imu, subscribing to /imu and calling imu_callback function
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu',
            self.imu_callback,
            10
        )

        # Measured wheel velocity from the diff drive odometry
        self.odom_sub = self.create_subscription(
            Odometry,
            '/diff_drive_controller/odom',
            self.odom_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )

        self.control_timer = self.create_timer(
            self.dt,     # 100 Hz, rate at which we update the control signal
            self.control_loop
        )

        self.get_logger().info(
            f'PID_Controller Started | Inner: Kp={self.kp} Ki={self.ki} Kd={self.kd} | '
            f'Outer: Kp={self.kv_p} Ki={self.kv_i} Kd={self.kv_d} | '
            f'Max Velocity={self.max_velocity}'
        )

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

    def odom_callback(self, msg):
        self.v_meas = msg.twist.twist.linear.x

    @staticmethod
    def clamp(value, limit):
        return max(min(value, limit), -limit)

    def control_loop(self):

        if math.fabs(self.pitch) > self.max_tilt:
            # disable controller if robot leans more than max_tilt, and reset the integrators
            self.inner_integral = 0.0
            self.outer_integral = 0.0
            self.prev_v_err = 0.0
            velocity = 0.0
            pitch_sp = 0.0
        else:
            # ---------- Outer loop: velocity error -> pitch setpoint ----------
            v_err = self.target_velocity - self.v_meas
            self.outer_integral += self.kv_i * v_err * self.dt
            self.outer_integral = self.clamp(self.outer_integral, self.outer_i_limit)
            v_err_dot = (v_err - self.prev_v_err) / self.dt
            self.prev_v_err = v_err

            pitch_sp = (self.kv_p * v_err) + self.outer_integral + (self.kv_d * v_err_dot)
            pitch_sp = self.clamp(pitch_sp, self.max_pitch_sp)

            # ---------- Inner loop: pitch error -> wheel velocity ----------
            # error is (pitch - pitch_sp) so that positive pitch gives positive velocity
            pitch_err = self.pitch - pitch_sp
            self.inner_integral += self.ki * pitch_err * self.dt
            self.inner_integral = self.clamp(self.inner_integral, self.inner_i_limit)

            velocity = (self.kp * pitch_err) + self.inner_integral + (self.kd * self.pitch_rate)

            # Anti-windup: if the output saturates, stop the integrators from growing further
            if abs(velocity) > self.max_velocity:
                self.inner_integral -= self.ki * pitch_err * self.dt
                self.outer_integral -= self.kv_i * v_err * self.dt

        velocity = self.clamp(velocity, self.max_velocity)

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

        if self.debug_log:
            self.get_logger().info(
                f'Pitch: {self.pitch:+.3f} rad | Pitch_SP: {pitch_sp:+.3f} rad | '
                f'V_meas: {self.v_meas:+.3f} m/s | Cmd Vel: {velocity:+.3f} m/s'
            )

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