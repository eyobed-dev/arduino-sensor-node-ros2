"""Simple ROS 2 bridge node for Arduino Mega 2560 (1 encoder + 1 ultrasonic + 1 IMU)."""

import math
import serial

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster


class BridgeNode(Node):
    def __init__(self):
        super().__init__('arduino_bridge')

        # --- Hardware & robot parameters ---
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('wheel_radius', 0.033)   # meters
        self.declare_parameter('ticks_per_rev', 768.0)  # Nexus Robot 16002 (12 PPR * 64:1)

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        wheel_radius = self.get_parameter('wheel_radius').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value
        self.m_per_tick = (2.0 * math.pi * wheel_radius) / self.ticks_per_rev

        # Publishers & TF
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.range_pub = self.create_publisher(Range, 'ultrasonic', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.rpm_pub = self.create_publisher(Float32, 'motor/rpm', 10)
        self.angle_pub = self.create_publisher(Float32, 'motor/angle_deg', 10)
        self.tf_pub = TransformBroadcaster(self)

        # Odometry & timing state (dt computed from Arduino's t_ms clock)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.prev_enc = None
        self.prev_t_ms = None
        self.imu_warned = False

        self.ser = serial.Serial(port, baud, timeout=0.01)
        self.ser.reset_input_buffer()  # Discard partial bytes from Arduino reset
        self.get_logger().info(f'Reading Arduino Mega on {port} @ {baud}')
        self.create_timer(0.01, self.read_serial)

    def read_serial(self):
        # Drain all complete lines currently waiting so stale packets never pile up
        while self.ser.in_waiting > 0:
            line = self.ser.readline().decode('ascii', errors='ignore').strip()
            if line:
                self._process_line(line)

    def _process_line(self, line: str):
        parts = line.split(',')
        if len(parts) != 9:
            return
        try:
            t_ms = int(parts[0])
            enc = int(parts[1])
            dist_m = float(parts[2])
            ax, ay, az, gx, gy, gz = [float(v) for v in parts[3:]]
        except ValueError:
            return
        imu_ok = all(math.isfinite(v) for v in (ax, ay, az, gx, gy, gz))

        stamp = self.get_clock().now().to_msg()

        # 1. Publish Ultrasonic (/ultrasonic) — REP-117: -1.0 sentinel -> +inf
        rng = Range()
        rng.header.stamp = stamp
        rng.header.frame_id = 'ultrasonic_link'
        rng.radiation_type = Range.ULTRASOUND
        rng.field_of_view = 0.26  # ~15 deg
        rng.min_range = 0.03      # SRF08 min range: 3 cm
        rng.max_range = 6.0       # SRF08 max range: 6 m
        if dist_m < 0.0 or dist_m > rng.max_range:
            rng.range = float('inf')
        else:
            rng.range = max(rng.min_range, dist_m)
        self.range_pub.publish(rng)

        # 2. Publish IMU (/imu/data_raw) ONLY when IMU is healthy
        if imu_ok:
            self.imu_warned = False
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = 'imu_link'
            imu.orientation_covariance[0] = -1.0
            imu.linear_acceleration.x = ax
            imu.linear_acceleration.y = ay
            imu.linear_acceleration.z = az
            imu.angular_velocity.x = gx
            imu.angular_velocity.y = gy
            imu.angular_velocity.z = gz
            self.imu_pub.publish(imu)
        elif not self.imu_warned:
            self.get_logger().error('IMU not detected on Arduino (imu_ok=0) — not publishing /imu/data_raw!')
            self.imu_warned = True

        # 3. Compute exact dt from Arduino's millisecond clock
        if self.prev_t_ms is None or self.prev_enc is None:
            self.prev_t_ms = t_ms
            self.prev_enc = enc
            return

        dt_ms = t_ms - self.prev_t_ms
        if dt_ms <= 0 or dt_ms > 2000:
            # Handle Arduino reset / clock wrap cleanly
            self.prev_t_ms = t_ms
            self.prev_enc = enc
            return

        dt = dt_ms / 1000.0
        self.prev_t_ms = t_ms

        d_ticks = enc - self.prev_enc
        self.prev_enc = enc

        # 4. Publish motor RPM and cumulative shaft angle (deg)
        rpm = ((d_ticks / self.ticks_per_rev) / dt) * 60.0
        angle_deg = (enc / self.ticks_per_rev) * 360.0
        self.rpm_pub.publish(Float32(data=float(rpm)))
        self.angle_pub.publish(Float32(data=float(angle_deg)))

        # 5. Integrate odometry (encoder ds + IMU gyro gz when healthy)
        ds = d_ticks * self.m_per_tick
        dtheta = (gz * dt) if imu_ok else 0.0

        self.x += ds * math.cos(self.yaw + 0.5 * dtheta)
        self.y += ds * math.sin(self.yaw + 0.5 * dtheta)
        self.yaw = math.atan2(math.sin(self.yaw + dtheta), math.cos(self.yaw + dtheta))

        vx = ds / dt
        qz, qw = math.sin(0.5 * self.yaw), math.cos(0.5 * self.yaw)

        # 6. Publish Odometry (/odom)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = gz if imu_ok else 0.0
        self.odom_pub.publish(odom)

        # 7. Publish TF (odom -> base_link)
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
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
