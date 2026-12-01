#!/usr/bin/env python3
"""IMU-based velocity controller for the BD1 balancing robot."""

import math

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu


class SelfBalancingBot(Node):
    """Keep the robot upright by controlling wheel acceleration."""

    TUNABLE = ('setpoint', 'k_tilt', 'k_rate', 'k_speed', 'control_sign',
               'max_linear_speed', 'max_tilt', 'max_drive_speed',
               'max_drive_accel', 'max_turn_rate')

    def __init__(self):
        super().__init__('self_balancer')

        defaults = {
            'imu_topic': '/imu',
            'cmd_vel_topic': '/cmd_vel',
            'user_cmd_topic': '/cmd_vel_user',
            'max_drive_speed': 0.3,   # m/s
            'max_drive_accel': 0.3,   # m/s^2, ramp for drive commands
            'max_turn_rate': 0.8,     # rad/s
            'cmd_timeout': 0.5,       # s
            'balance_axis': 'pitch',
            'setpoint': 0.0,        # rad, tilt at which the robot balances
            'k_tilt': 25.0,         # (m/s^2)/rad, must be above 9.81
            'k_rate': 3.0,          # (m/s^2)/(rad/s)
            'k_speed': 0.5,         # 1/s, must be above 0 for driving
            'control_sign': 1.0,
            'max_linear_speed': 1.5,
            'max_tilt': 0.6,
            'imu_timeout': 0.25,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self._axis = self.get_parameter('balance_axis').value.lower()
        if self._axis not in ('roll', 'pitch'):
            raise ValueError("balance_axis must be 'roll' or 'pitch'")
        self._imu_timeout = float(self.get_parameter('imu_timeout').value)
        if self._imu_timeout <= 0.0:
            raise ValueError('imu_timeout must be greater than zero')

        self._p = {n: float(self.get_parameter(n).value) for n in self.TUNABLE}
        self.add_on_set_parameters_callback(self._on_params)

        self._cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self._drive = 0.0       # requested forward speed
        self._turn = 0.0        # requested yaw rate
        self._drive_ref = 0.0   # ramped forward speed
        self._last_cmd = None

        self._speed = 0.0
        self._last_stamp = None
        self._last_rx = None

        self._publisher = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self.create_subscription(
            Imu, self.get_parameter('imu_topic').value,
            self._imu_callback, qos_profile_sensor_data)
        self.create_subscription(
            Twist, self.get_parameter('user_cmd_topic').value,
            self._user_callback, 10)
        self.create_timer(0.05, self._watchdog)
        self.get_logger().info(f'Balancing on {self._axis}')

    def _on_params(self, params):
        """Apply gain changes while running (values must be doubles)."""
        for p in params:
            if p.name in self.TUNABLE:
                self._p[p.name] = float(p.value)
            else:
                return SetParametersResult(
                    successful=False, reason=f'{p.name} needs a restart')
        return SetParametersResult(successful=True)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _user_callback(self, msg):
        """Store the latest drive command."""
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z)):
            return
        self._drive = msg.linear.x
        self._turn = msg.angular.z
        self._last_cmd = self._now()

    def _imu_callback(self, msg):
        """Run one control step for each IMU sample."""
        q = msg.orientation
        if self._axis == 'roll':
            tilt = math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                              1.0 - 2.0 * (q.x * q.x + q.y * q.y))
            rate = msg.angular_velocity.x
        else:
            sin_pitch = 2.0 * (q.w * q.y - q.z * q.x)
            tilt = math.asin(max(-1.0, min(1.0, sin_pitch)))
            rate = msg.angular_velocity.y

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        previous, self._last_stamp = self._last_stamp, stamp
        self._last_rx = self._now()
        if previous is None:
            return
        dt = stamp - previous
        if dt <= 0.0 or dt > self._imu_timeout:
            self._stop()
            return

        p = self._p
        error = tilt - p['setpoint']
        if abs(error) > p['max_tilt']:
            self._stop()
            self.get_logger().warning(
                f'Tilt cutoff: {math.degrees(error):.1f} deg',
                throttle_duration_sec=1.0)
            return

        if (self._last_cmd is None
                or self._now() - self._last_cmd > self._cmd_timeout):
            self._drive = self._turn = 0.0

        top = abs(p['max_drive_speed'])
        target = max(-top, min(top, self._drive))
        step = abs(p['max_drive_accel']) * dt
        self._drive_ref += max(-step, min(step, target - self._drive_ref))
        top_turn = abs(p['max_turn_rate'])
        turn = max(-top_turn, min(top_turn, self._turn))

        # Work in the "positive tilt" direction, then apply the motor sign.
        # self._speed is also in that direction.
        accel = (p['k_tilt'] * error + p['k_rate'] * rate
                 + p['k_speed'] * (self._speed
                                   - p['control_sign'] * self._drive_ref))
        limit = abs(p['max_linear_speed'])
        self._speed = max(-limit, min(limit, self._speed + accel * dt))
        self._publish_speed(p['control_sign'] * self._speed, turn)

        self.get_logger().info(
            f'tilt={tilt:+.3f} rate={rate:+.2f} '
            f'cmd={p["control_sign"] * self._speed:+.2f} dt={dt:.4f}',
            throttle_duration_sec=0.2)

    def _publish_speed(self, speed, turn=0.0):
        command = Twist()
        command.linear.x = float(speed)
        command.angular.z = float(turn)
        self._publisher.publish(command)

    def _stop(self):
        self._speed = 0.0
        self._drive_ref = 0.0
        self._publish_speed(0.0)

    def _watchdog(self):
        """Stop if IMU data stops arriving."""
        if (self._last_rx is None
                or self._now() - self._last_rx > self._imu_timeout):
            self._stop()
            self.get_logger().warning(
                'No fresh IMU data', throttle_duration_sec=2.0)


def main(args=None):
    """Run the self-balancing controller node."""
    # Leave Ctrl+C to Python so the final stop command can still be sent.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = SelfBalancingBot()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node._stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()