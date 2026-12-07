#!/usr/bin/env python3
"""ROS2 bridge between the Raspberry Pi and the ESP32 of the Waveshare RaspRover.

The ESP32 sub-controller drives the motors and reads the wheel encoders, the IMU
and the battery voltage. It is connected to the Raspberry Pi over UART and is
controlled with JSON commands (one command per line). This node translates
between these JSON messages and standard ROS2 topics, so that packages such as
SLAM Toolbox and Nav2 can use the robot.

Topics:
    Subscribed:
        /cmd_vel (geometry_msgs/Twist): Drive command. Sent to the ESP32 as
            ``{"T":13,"X":<m/s>,"Z":<rad/s>}`` at a fixed rate.
    Published:
        /odom (nav_msgs/Odometry): Position and velocity. The distance comes
            from the wheel encoders, the heading from the gyroscope.
        /imu/data_raw (sensor_msgs/Imu): Acceleration and angular rate
            (no orientation).
        /battery_state (sensor_msgs/BatteryState): Battery voltage.
        /tf (odom -> base_link): Same pose as /odom, for SLAM and Nav2.

Conversion of the ESP32 feedback (determined by measurements, Oct. 2026):
    odl, odr: distance in cm (integer, cumulative, signed, reset at ESP32 restart)
    L, R:     wheel speed in m/s
    ax..az:   raw / 8192 = acceleration in g
    gx..gz:   (raw - offset) / 16.4 = angular rate in deg/s
    v:        raw / 100 = battery voltage in V
"""

import json
import math
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu
from tf2_ros import TransformBroadcaster

G = 9.80665
"""Standard gravity in m/s², used to convert the accelerometer values."""

DEG2RAD = math.pi / 180.0
"""Factor to convert degrees to radians."""


class RaspRoverBridge(Node):
    """ROS2 node that connects ROS2 to the ESP32 of the RaspRover.

    The node works with three parallel parts:

    * A timer sends the current drive command to the ESP32 (default 20 Hz).
    * A background thread reads the serial port and processes every feedback
      message of the ESP32.
    * For every feedback message, the odometry is updated and /odom,
      /imu/data_raw, /battery_state and the TF are published.

    At start-up, the robot has to stand still for a short time, so that the
    offset of the gyroscope can be measured. No drive commands are sent during
    this time.
    """

    def __init__(self) -> None:
        """Read the parameters, open the serial port and start sending and receiving."""
        super().__init__('rasprover_bridge')

        # ---------- Parameters (can be changed at start, e.g. in the launch file) ----------
        self.declare_parameter('port', '/dev/ttyAMA0')         # UART to the ESP32
        self.declare_parameter('baud', 115200)
        self.declare_parameter('cmd_rate', 20.0)               # Hz, command rate to the ESP32
        self.declare_parameter('cmd_timeout', 0.5)             # s, stop after this time without /cmd_vel
        self.declare_parameter('odom_scale', 0.01)             # m per odl/odr unit (calibrated: 0.0097)
        self.declare_parameter('accel_scale', 8192.0)          # raw value per g
        self.declare_parameter('gyro_scale', 16.4)             # raw value per deg/s
        self.declare_parameter('gyro_calib_time', 2.0)         # s at standstill to measure the offset
        self.declare_parameter('zero_velocity_update', True)   # keep the heading constant at standstill
        self.declare_parameter('bias_alpha', 0.01)             # how fast the offset follows at standstill
        self.declare_parameter('publish_tf', True)             # publish TF odom -> base_link
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('imu_frame', 'imu_link')

        def param(name: str):
            """Return the value of a declared parameter."""
            return self.get_parameter(name).value

        self.odom_scale = param('odom_scale')
        self.accel_scale = param('accel_scale')
        self.gyro_scale = param('gyro_scale')
        self.gyro_calib_time = param('gyro_calib_time')
        self.zupt = param('zero_velocity_update')
        self.bias_alpha = param('bias_alpha')
        self.cmd_timeout = param('cmd_timeout')
        self.publish_tf = param('publish_tf')
        self.odom_frame = param('odom_frame')
        self.base_frame = param('base_frame')
        self.imu_frame = param('imu_frame')

        # ---------- Serial connection to the ESP32 ----------
        self.ser = serial.Serial(param('port'), param('baud'), timeout=0.1)
        self.write_lock = threading.Lock()     # prevents two commands from being written at once
        self.send({"T": 900, "main": 1, "module": 0})   # chassis type: RaspRover, no module
        time.sleep(0.1)
        self.send({"T": 131, "cmd": 1})                 # switch on continuous feedback
        self.get_logger().info(f"Serial port {param('port')} opened")

        # ---------- State ----------
        # Last drive command from /cmd_vel and when it arrived
        self.cmd_x = 0.0
        self.cmd_z = 0.0
        self.last_cmd_time = 0.0

        # Pose of the robot in the odom frame and values of the last feedback message
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.prev_odl = None
        self.prev_odr = None
        self.prev_stamp = None

        # Gyroscope offset (raw values) and data for the calibration at start-up
        self.gyro_bias = [0.0, 0.0, 0.0]
        self.calib_samples = []
        self.calib_start = None
        self.calibrated = False

        # ---------- ROS interfaces ----------
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.bat_pub = self.create_publisher(BatteryState, 'battery_state', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Sending: timer. Receiving: own thread, because reading the serial port blocks.
        self.create_timer(1.0 / param('cmd_rate'), self.send_cmd)
        self.running = True
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()

        self.get_logger().info(
            f"Gyro calibration: keep the robot still for {self.gyro_calib_time:.0f} s ...")

    # ================= Sending =================

    def send(self, cmd: dict) -> None:
        """Send one JSON command to the ESP32.

        Args:
            cmd: Command as a dictionary, e.g. ``{"T": 13, "X": 0.2, "Z": 0.0}``.
                It is sent as one line of compact JSON.
        """
        line = json.dumps(cmd, separators=(',', ':')) + '\n'
        with self.write_lock:
            self.ser.write(line.encode('utf-8'))

    def on_cmd_vel(self, msg: Twist) -> None:
        """Store the latest drive command from /cmd_vel.

        The command is not sent here but by the timer in :meth:`send_cmd`,
        so that the ESP32 receives commands at a constant rate.

        Args:
            msg: Drive command. Only ``linear.x`` (m/s) and ``angular.z``
                (rad/s) are used, because the robot cannot move sideways.
        """
        self.cmd_x = msg.linear.x
        self.cmd_z = msg.angular.z
        self.last_cmd_time = time.time()

    def send_cmd(self) -> None:
        """Send the current drive command to the ESP32 (called by the timer).

        A stop command is sent instead if the gyroscope is not calibrated yet,
        or if no /cmd_vel message has arrived within ``cmd_timeout``. Together
        with the heartbeat of the ESP32 firmware, the robot therefore stops if
        the program sending the commands or this node stops.
        """
        if not self.calibrated or time.time() - self.last_cmd_time > self.cmd_timeout:
            x, z = 0.0, 0.0
        else:
            x, z = self.cmd_x, self.cmd_z
        self.send({"T": 13, "X": round(x, 3), "Z": round(z, 3)})

    # ================= Receiving =================

    def read_loop(self) -> None:
        """Read the serial port continuously (runs in its own thread).

        The incoming bytes are collected in a buffer and split into lines.
        Every line is parsed as JSON. Feedback messages (``"T": 1001``) are
        passed to :meth:`handle_feedback`, all other lines are ignored.
        """
        buf = b''
        while self.running and rclpy.ok():
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException as e:
                self.get_logger().error(f"Serial error: {e}")
                time.sleep(0.5)
                continue
            if not chunk:
                continue
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                try:
                    data = json.loads(line.decode('utf-8', errors='ignore'))
                except json.JSONDecodeError:
                    continue    # incomplete or broken line
                if data.get('T') == 1001:
                    self.handle_feedback(data)

    def handle_feedback(self, d: dict) -> None:
        """Process one feedback message of the ESP32.

        During the first seconds, the message is only used to measure the
        gyroscope offset. After that, the values are converted to SI units,
        the odometry is updated and all topics are published.

        Args:
            d: Feedback message as a dictionary with the keys ``L``, ``R``,
                ``odl``, ``odr``, ``ax``..``az``, ``gx``..``gz`` and ``v``.
        """
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9

        if not self.calibrated:
            self.calibrate_gyro(d, t)
            return

        # ----- Unit conversion -----
        ax = d['ax'] / self.accel_scale * G
        ay = d['ay'] / self.accel_scale * G
        az = d['az'] / self.accel_scale * G
        gx = (d['gx'] - self.gyro_bias[0]) / self.gyro_scale * DEG2RAD
        gy = (d['gy'] - self.gyro_bias[1]) / self.gyro_scale * DEG2RAD
        gz = (d['gz'] - self.gyro_bias[2]) / self.gyro_scale * DEG2RAD
        v_left, v_right = float(d['L']), float(d['R'])
        voltage = d['v'] / 100.0

        # ----- Distance since the last message -----
        dt = t - self.prev_stamp
        dl = (d['odl'] - self.prev_odl) * self.odom_scale
        dr = (d['odr'] - self.prev_odr) * self.odom_scale
        if abs(dl) > 0.5 or abs(dr) > 0.5:
            # Jumps happen when the counters are reset after an ESP32 restart
            self.get_logger().warn("Odometry jump detected, step ignored")
            dl = dr = 0.0
        self.prev_odl, self.prev_odr, self.prev_stamp = d['odl'], d['odr'], t

        # ----- Zero-velocity update -----
        if self.zupt and self.is_standstill(dl, dr, v_left, v_right):
            self.update_gyro_bias(d)
            gx = gy = gz = 0.0

        self.update_pose(dl, dr, gz, dt)

        stamp = now.to_msg()
        self.publish_odom(stamp, v_left, v_right, gz)
        self.publish_imu(stamp, ax, ay, az, gx, gy, gz)
        self.publish_battery(stamp, voltage)

    # ================= Gyroscope offset =================

    def calibrate_gyro(self, d: dict, t: float) -> None:
        """Collect gyroscope values at start-up and compute the offset.

        The gyroscope shows a small value even when the robot does not move
        (offset). For ``gyro_calib_time`` seconds, all values are collected,
        and their mean is used as offset. After that, the node is calibrated
        and drive commands are accepted.

        Args:
            d: Feedback message of the ESP32.
            t: Time of the message in seconds.
        """
        if self.calib_start is None:
            self.calib_start = t
        self.calib_samples.append((d['gx'], d['gy'], d['gz']))
        if t - self.calib_start >= self.gyro_calib_time and len(self.calib_samples) > 10:
            n = len(self.calib_samples)
            self.gyro_bias = [sum(s[i] for s in self.calib_samples) / n for i in range(3)]
            self.calibrated = True
            self.get_logger().info(
                f"Gyro offset determined ({n} samples): "
                f"gx={self.gyro_bias[0]:.1f} gy={self.gyro_bias[1]:.1f} gz={self.gyro_bias[2]:.1f}")
        # Keep the counter values, so that the first odometry step starts from here
        self.prev_odl, self.prev_odr, self.prev_stamp = d['odl'], d['odr'], t

    def is_standstill(self, dl: float, dr: float, v_left: float, v_right: float) -> bool:
        """Check whether the robot certainly stands still.

        The robot is considered to stand still if no drive command is active
        and neither the distance counters nor the wheel speeds show movement.

        Args:
            dl: Distance of the left side since the last message in m.
            dr: Distance of the right side since the last message in m.
            v_left: Speed of the left side in m/s.
            v_right: Speed of the right side in m/s.

        Returns:
            True if the robot stands still, otherwise False.
        """
        commanding = (time.time() - self.last_cmd_time <= self.cmd_timeout
                      and (abs(self.cmd_x) > 1e-3 or abs(self.cmd_z) > 1e-3))
        return (not commanding and dl == 0.0 and dr == 0.0
                and abs(v_left) < 0.005 and abs(v_right) < 0.005)

    def update_gyro_bias(self, d: dict) -> None:
        """Adapt the gyroscope offset slowly while the robot stands still.

        At standstill, the gyroscope can only measure its own offset. The
        offset is moved a little towards the current value (exponential
        moving average with factor ``bias_alpha``). This compensates slow
        changes of the offset, e.g. when the sensor warms up.

        Args:
            d: Feedback message of the ESP32 with the raw values ``gx``..``gz``.
        """
        a = self.bias_alpha
        for i, key in enumerate(('gx', 'gy', 'gz')):
            self.gyro_bias[i] = (1.0 - a) * self.gyro_bias[i] + a * d[key]

    # ================= Odometry =================

    def update_pose(self, dl: float, dr: float, gz: float, dt: float) -> None:
        """Update the pose of the robot in the odom frame.

        The distance is the mean of the left and right side (wheel encoders).
        The heading is integrated from the angular rate of the gyroscope,
        because the robot slips strongly when it turns, so the wheels would
        give a wrong heading. For the position, the heading in the middle of
        the time step is used, which is more exact when the robot drives and
        turns at the same time.

        Args:
            dl: Distance of the left side since the last message in m.
            dr: Distance of the right side since the last message in m.
            gz: Angular rate around the vertical axis in rad/s (without offset).
            dt: Time since the last message in s. Steps with an implausible
                time (<= 0 or >= 1 s) are skipped.
        """
        if 0.0 < dt < 1.0:
            yaw_mid = self.yaw + gz * dt / 2.0
            self.yaw += gz * dt
            dist = (dl + dr) / 2.0
            self.x += dist * math.cos(yaw_mid)
            self.y += dist * math.sin(yaw_mid)
        # Keep the heading in the range -pi..pi
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))

    # ================= Publishing =================

    def publish_odom(self, stamp, v_left: float, v_right: float, gz: float) -> None:
        """Publish the odometry on /odom and the transform odom -> base_link.

        The orientation is given as a quaternion. For a rotation around the
        vertical axis only, it is ``z = sin(yaw/2)`` and ``w = cos(yaw/2)``.

        Args:
            stamp: Time stamp of the messages (builtin_interfaces/Time).
            v_left: Speed of the left side in m/s.
            v_right: Speed of the right side in m/s.
            gz: Angular rate around the vertical axis in rad/s.
        """
        qz, qw = math.sin(self.yaw / 2.0), math.cos(self.yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = (v_left + v_right) / 2.0
        odom.twist.twist.angular.z = gz
        # Rough uncertainties (variances) for x, y and yaw
        odom.pose.covariance[0] = 0.01
        odom.pose.covariance[7] = 0.01
        odom.pose.covariance[35] = 0.05
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[35] = 0.02
        self.odom_pub.publish(odom)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = self.x
            tf.transform.translation.y = self.y
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)

    def publish_imu(self, stamp, ax: float, ay: float, az: float,
                    gx: float, gy: float, gz: float) -> None:
        """Publish acceleration and angular rate on /imu/data_raw.

        No orientation is provided, which is marked with
        ``orientation_covariance[0] = -1`` (ROS convention).

        Args:
            stamp: Time stamp of the message.
            ax: Acceleration along x in m/s².
            ay: Acceleration along y in m/s².
            az: Acceleration along z in m/s².
            gx: Angular rate around x in rad/s (without offset).
            gy: Angular rate around y in rad/s (without offset).
            gz: Angular rate around z in rad/s (without offset).
        """
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.imu_frame
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity.x = gx
        imu.angular_velocity.y = gy
        imu.angular_velocity.z = gz
        imu.linear_acceleration.x = ax
        imu.linear_acceleration.y = ay
        imu.linear_acceleration.z = az
        for i in (0, 4, 8):     # diagonal of the 3x3 covariance matrices
            imu.angular_velocity_covariance[i] = 0.0004
            imu.linear_acceleration_covariance[i] = 0.01
        self.imu_pub.publish(imu)

    def publish_battery(self, stamp, voltage: float) -> None:
        """Publish the battery voltage on /battery_state.

        The charge level is only a rough linear estimate for a 3S lithium-ion
        battery (9.6 V = empty, 12.6 V = full).

        Args:
            stamp: Time stamp of the message.
            voltage: Battery voltage in V.
        """
        bat = BatteryState()
        bat.header.stamp = stamp
        bat.voltage = voltage
        bat.present = True
        bat.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        bat.percentage = max(0.0, min(1.0, (voltage - 9.6) / 3.0))
        self.bat_pub.publish(bat)

    # ================= Shutdown =================

    def destroy_node(self) -> None:
        """Stop the robot and close the serial port before the node is destroyed."""
        self.running = False
        try:
            self.send({"T": 13, "X": 0, "Z": 0})
            self.ser.close()
        except Exception:
            pass    # the port may already be closed
        super().destroy_node()


def main(args=None) -> None:
    """Start the node and keep it running until Ctrl+C."""
    rclpy.init(args=args)
    node = RaspRoverBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
