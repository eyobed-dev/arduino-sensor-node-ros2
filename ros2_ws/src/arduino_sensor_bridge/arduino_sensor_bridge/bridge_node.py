"""ROS 2 bridge node for Arduino Mega 2560 (encoder + SRF08 ultrasonic + MinIMU-9 v5).

Serial CSV input (10 comma-separated fields @ 115200 baud, ~14.3 Hz):
    t_ms,enc,dist_m,ax,ay,az,gx,gy,gz,yaw_rad

Published topics:
    /ultrasonic      (sensor_msgs/Range)  — REP-117 (NaN=fault, +inf=clear, -inf=<min)
    /imu/data_raw    (sensor_msgs/Imu)    — 6-DoF accel & gyro in SI units (suppressed if NaN)
    /odom            (nav_msgs/Odometry)  — 2D dead-reckoning (encoder + 100 Hz gyro yaw)
    /motor/rpm       (std_msgs/Float32)   — output shaft speed [RPM]
    /motor/angle_deg (std_msgs/Float32)   — cumulative output shaft angle [deg]
    /tf, /tf_static  (odom -> base_link -> {imu_link, ultrasonic_link})
"""

import math
import serial

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Float32
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class BridgeNode(Node):
    """Reads CSV sensor frames from Arduino Mega 2560 and publishes ROS 2 topics & TF."""

    def __init__(self):
        super().__init__('arduino_bridge')

        # Single source of truth for parameters (override via CLI or launch if needed)
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('wheel_radius', 0.033)   # [m]
        self.declare_parameter('ticks_per_rev', 768.0)  # Nexus Robot 16002: 12 PPR * 64:1

        port = str(self.get_parameter('serial_port').value)
        baud = int(self.get_parameter('baud_rate').value)
        wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.ticks_per_rev = float(self.get_parameter('ticks_per_rev').value)
        self.m_per_tick = (2.0 * math.pi * wheel_radius) / self.ticks_per_rev

        # Publishers & TF2 broadcasters
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.range_pub = self.create_publisher(Range, 'ultrasonic', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.rpm_pub = self.create_publisher(Float32, 'motor/rpm', 10)
        self.angle_pub = self.create_publisher(Float32, 'motor/angle_deg', 10)
        self.tf_pub = TransformBroadcaster(self)
        self._publish_static_transforms()

        # Dead-reckoning state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.prev_enc = None
        self.prev_t_ms = None
        self.prev_yaw = None

        self.ser = serial.Serial(port, baud, timeout=0.01)
        self.ser.reset_input_buffer()  # Drop stale OS buffer backlog on startup/respawn
        self.get_logger().info(f'Reading Arduino Mega on {port} @ {baud} baud')
        self.create_timer(0.01, self.read_serial)

    def _publish_static_transforms(self):
        """Publish fixed sensor mounting offsets once on /tf_static."""
        self.static_tf_pub = StaticTransformBroadcaster(self)
        stamp = self.get_clock().now().to_msg()

        def make_tf(child: str, x: float, y: float, z: float) -> TransformStamped:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'base_link'
            t.child_frame_id = child
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.translation.z = z
            t.transform.rotation.w = 1.0
            return t

        self.static_tf_pub.sendTransform([
            make_tf('imu_link', 0.0, 0.0, 0.05),
            make_tf('ultrasonic_link', 0.10, 0.0, 0.05),
        ])

    def read_serial(self):
        """Drain all complete CSV lines currently waiting in the serial buffer."""
        while self.ser.in_waiting > 0:
            line = self.ser.readline().decode('ascii', errors='ignore').strip()
            if line:
                self._process_line(line)

    def _process_line(self, line: str):
        """Parse one 10-field CSV line and publish all ROS 2 messages."""
        parts = line.split(',')
        if len(parts) != 10:
            return

        try:
            t_ms = int(parts[0])
            enc = int(parts[1])
            dist_m = float(parts[2])
            ax, ay, az, gx, gy, gz, imu_yaw = [float(v) for v in parts[3:]]
        except ValueError:
            return

        imu_ok = all(math.isfinite(v) for v in (ax, ay, az, gx, gy, gz, imu_yaw))
        stamp = self.get_clock().now().to_msg()

        # 1. Ultrasonic (/ultrasonic, sensor_msgs/Range — REP-117)
        rng = Range()
        rng.header.stamp = stamp
        rng.header.frame_id = 'ultrasonic_link'
        rng.radiation_type = Range.ULTRASOUND
        rng.field_of_view = 0.96  # Devantech SRF08 (~55 deg)
        rng.min_range = 0.03      # 3 cm
        rng.max_range = 6.0       # 6 m

        if math.isnan(dist_m):
            rng.range = float('nan')
            self.get_logger().error(
                'SRF08 ultrasonic I2C error (nan) — check wiring!',
                throttle_duration_sec=5.0,
            )
        elif dist_m < 0.0 or dist_m > rng.max_range:
            rng.range = float('inf')
        elif dist_m < rng.min_range:
            rng.range = float('-inf')
        else:
            rng.range = dist_m
        self.range_pub.publish(rng)

        # 2. IMU (/imu/data_raw, sensor_msgs/Imu)
        if imu_ok:
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = 'imu_link'
            imu.orientation_covariance[0] = -1.0  # Raw 6-DoF IMU (no orientation estimate)
            imu.angular_velocity.x = gx
            imu.angular_velocity.y = gy
            imu.angular_velocity.z = gz
            imu.linear_acceleration.x = ax
            imu.linear_acceleration.y = ay
            imu.linear_acceleration.z = az
            self.imu_pub.publish(imu)
        else:
            self.get_logger().error(
                'IMU not detected on Arduino (nan) — suppressing /imu/data_raw',
                throttle_duration_sec=5.0,
            )

        # 3. Exact dt from Arduino Mega's millisecond clock (guards first frame & reboots)
        if self.prev_t_ms is None or not (0 < t_ms - self.prev_t_ms <= 2000):
            self.prev_t_ms = t_ms
            self.prev_enc = enc
            self.prev_yaw = imu_yaw if imu_ok else None
            return

        dt = (t_ms - self.prev_t_ms) / 1000.0
        self.prev_t_ms = t_ms

        d_ticks = enc - self.prev_enc
        self.prev_enc = enc

        # 4. Motor RPM and cumulative output shaft angle [deg]
        rpm = ((d_ticks / self.ticks_per_rev) / dt) * 60.0
        angle_deg = (enc / self.ticks_per_rev) * 360.0
        self.rpm_pub.publish(Float32(data=float(rpm)))
        self.angle_pub.publish(Float32(data=float(angle_deg)))

        # 5. 2D Dead-Reckoning (ROBa Lecture 6, Slide 45 midpoint integration)
        ds = d_ticks * self.m_per_tick

        if imu_ok and self.prev_yaw is not None:
            dtheta = imu_yaw - self.prev_yaw
            self.prev_yaw = imu_yaw
        else:
            dtheta = 0.0
            if imu_ok:
                self.prev_yaw = imu_yaw

        self.x += ds * math.cos(self.yaw + 0.5 * dtheta)
        self.y += ds * math.sin(self.yaw + 0.5 * dtheta)
        self.yaw = math.remainder(self.yaw + dtheta, math.tau)

        vx = ds / dt
        wz = dtheta / dt
        qz, qw = math.sin(0.5 * self.yaw), math.cos(0.5 * self.yaw)

        # 6. Publish Odometry (/odom) and dynamic TF (odom -> base_link)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_pub.sendTransform(t)


def main():
    rclpy.init()
    node = None
    try:
        node = BridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.ser.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
