"""ROS 2 Bridge Node for Arduino Mega 2560 Sensor Node.

High-level data flow:
    [Arduino Mega 2560]  --(USB Serial CSV @ 115200 baud, ~14 Hz)-->  [BridgeNode (RPi 3B)]
                                                                               |
         +--------------------+--------------------+--------------------+------+------+
         v                    v                    v                    v             v
    /ultrasonic         /imu/data_raw            /odom            /motor/rpm &      /tf
  (sensor_msgs/Range) (sensor_msgs/Imu)   (nav_msgs/Odometry)    /motor/angle_deg  (odom->base_link)

Expected serial CSV line format (10 comma-separated values per line):
    t_ms,enc,dist_m,ax,ay,az,gx,gy,gz,yaw_rad
    - t_ms    : Arduino millis() timestamp [ms]
    - enc     : Cumulative quadrature encoder ticks [counts]
    - dist_m  : Devantech SRF08 ultrasonic distance [m], or -1.0 if out of range / I2C error
    - ax..az  : Pololu MinIMU-9 v5 (LSM6DS33) linear acceleration [m/s^2] (nan if IMU failed)
    - gx..gz  : Pololu MinIMU-9 v5 (LSM6DS33) angular velocity [rad/s]    (nan if IMU failed)
    - yaw_rad : Cumulative yaw integrated at 100 Hz on the Mega [rad]     (nan if IMU failed)
"""

import math    # Trig (sin, cos, atan2), pi, and isfinite() checks
import serial  # pyserial library for reading USB serial bytes from /dev/ttyACM0

import rclpy                                   # ROS 2 Python client library (ROS 2 equivalent of rospy)
from rclpy.node import Node                    # Base class for all ROS 2 nodes
from geometry_msgs.msg import TransformStamped # 3D coordinate transform message for TF2
from nav_msgs.msg import Odometry              # 2D/3D robot pose + velocity message (/odom)
from sensor_msgs.msg import Imu, Range         # Standard ROS 2 IMU and ultrasonic/sonar messages
from std_msgs.msg import Float32               # Simple single-float message (/motor/rpm, /motor/angle_deg)
from tf2_ros import TransformBroadcaster       # Broadcasts dynamic odom -> base_link transforms to /tf


class BridgeNode(Node):
    """Reads sensor CSV lines from the Arduino Mega and publishes standard ROS 2 topics & TF."""

    def __init__(self):
        # Register this node in the ROS 2 graph under the name 'arduino_bridge'
        super().__init__('arduino_bridge')

        # ------------------------------------------------------------------
        # 1. Declare configurable ROS 2 parameters (overridable via launch file)
        # ------------------------------------------------------------------
        self.declare_parameter('serial_port', '/dev/ttyACM0')  # Linux USB device for Arduino Mega
        self.declare_parameter('baud_rate', 115200)            # Must match Serial.begin(115200) on Mega
        self.declare_parameter('wheel_radius', 0.033)          # Wheel radius r [meters]
        # Nexus Robot 16002: 12 pulses/rev on Channel A (RISING edge) * 64:1 gearbox = 768 ticks/rev
        self.declare_parameter('ticks_per_rev', 768.0)

        # Read the active parameter values
        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        wheel_radius = self.get_parameter('wheel_radius').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value

        # Pre-compute linear distance traveled per single encoder tick:
        #   One full wheel revolution travels circumference = 2 * pi * r [meters].
        #   Dividing by ticks_per_rev gives meters per tick.
        self.m_per_tick = (2.0 * math.pi * wheel_radius) / self.ticks_per_rev

        # ------------------------------------------------------------------
        # 2. Create ROS 2 Publishers (queue depth = 10) and TF2 Broadcaster
        # ------------------------------------------------------------------
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.range_pub = self.create_publisher(Range, 'ultrasonic', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.rpm_pub = self.create_publisher(Float32, 'motor/rpm', 10)
        self.angle_pub = self.create_publisher(Float32, 'motor/angle_deg', 10)
        self.tf_pub = TransformBroadcaster(self)

        # ------------------------------------------------------------------
        # 3. Initialize dead-reckoning odometry & timing state
        # ------------------------------------------------------------------
        self.x = 0.0             # Robot X position in 'odom' frame [m] (+X = forward)
        self.y = 0.0             # Robot Y position in 'odom' frame [m] (+Y = left)
        self.yaw = 0.0           # Robot heading angle around +Z [rad] (+CCW)
        self.prev_enc = None     # Previous encoder tick count (None until first packet arrives)
        self.prev_t_ms = None    # Previous Arduino millis() timestamp (used to compute exact dt)
        self.prev_yaw = None     # Previous 100 Hz cumulative yaw from Mega [rad]
        self.imu_warned = False  # Prevents spamming the console if the IMU is unplugged

        # ------------------------------------------------------------------
        # 4. Open USB serial connection to Arduino Mega
        # ------------------------------------------------------------------
        # timeout=0.01 (10 ms) ensures readline() never blocks the ROS 2 event loop for long.
        self.ser = serial.Serial(port, baud, timeout=0.01)
        # Opening /dev/ttyACM0 triggers an Arduino auto-reset; flush any partial/garbage startup bytes.
        self.ser.reset_input_buffer()
        self.get_logger().info(f'Reading Arduino Mega on {port} @ {baud}')

        # Poll the serial port at 100 Hz (every 0.01 s) — much faster than the Mega's ~14 Hz stream
        # so packets are processed immediately with minimal latency.
        self.create_timer(0.01, self.read_serial)

    def read_serial(self):
        """Timer callback (100 Hz): drains all waiting serial lines so stale packets never pile up."""
        # Loop while unread bytes exist in the OS serial receive buffer.
        # Draining the buffer prevents a backlog if the Pi CPU briefly lags.
        while self.ser.in_waiting > 0:
            line = self.ser.readline().decode('ascii', errors='ignore').strip()
            if line:
                self._process_line(line)

    def _process_line(self, line: str):
        """Parse one CSV line from the Mega, update odometry, and publish all ROS 2 messages."""
        # Split on commas and verify we received all 10 expected fields
        parts = line.split(',')
        if len(parts) != 10:
            return

        # Convert text fields into numeric types; silently drop malformed/partial lines
        try:
            t_ms = int(parts[0])                                              # Arduino clock [ms]
            enc = int(parts[1])                                               # Cumulative encoder ticks
            dist_m = float(parts[2])                                          # Ultrasonic range [m]
            ax, ay, az, gx, gy, gz, imu_yaw = [float(v) for v in parts[3:]]   # IMU accel, gyro, 100 Hz yaw
        except ValueError:
            return

        # Verify all 7 IMU numbers are valid finite floats (rejects both NaN and +/-inf).
        # The Arduino intentionally sends 'nan' if imu.init() failed on startup.
        imu_ok = all(math.isfinite(v) for v in (ax, ay, az, gx, gy, gz, imu_yaw))

        # Capture a single ROS 2 timestamp so all messages from this sensor frame stay synchronized
        stamp = self.get_clock().now().to_msg()

        # ==================================================================
        # STEP 1: Publish Ultrasonic Range (/ultrasonic, sensor_msgs/Range)
        # ==================================================================
        rng = Range()
        rng.header.stamp = stamp
        rng.header.frame_id = 'ultrasonic_link'  # Matches static TF in bringup.launch.py
        rng.radiation_type = Range.ULTRASOUND    # 0 = ultrasound (vs. 1 = infrared)
        rng.field_of_view = 0.96                 # Devantech SRF08 beam width [rad] (~55 degrees)
        rng.min_range = 0.03                     # Devantech SRF08 minimum measurable range: 3 cm
        rng.max_range = 6.0                      # Devantech SRF08 maximum measurable range: 6 m

        # Follow ROS 2 REP-117 standard for Range sensors:
        #   - If the Arduino sent -1.0 (no echo / out of range) or > max_range, publish +inf.
        #   - Otherwise clamp to at least min_range.
        if dist_m < 0.0 or dist_m > rng.max_range:
            rng.range = float('inf')
        else:
            rng.range = max(rng.min_range, dist_m)
        self.range_pub.publish(rng)

        # ==================================================================
        # STEP 2: Publish IMU (/imu/data_raw, sensor_msgs/Imu)
        # ==================================================================
        # Only publish when the IMU is healthy so we never feed fake zeros/NaNs into ROS 2.
        if imu_ok:
            self.imu_warned = False
            imu = Imu()
            imu.header.stamp = stamp
            imu.header.frame_id = 'imu_link'
            # ROS 2 convention: setting orientation_covariance[0] = -1.0 tells downstream nodes
            # that this is a raw 6-DoF IMU (accel + gyro only) with no orientation quaternion.
            imu.orientation_covariance[0] = -1.0
            imu.linear_acceleration.x = ax  # [m/s^2]
            imu.linear_acceleration.y = ay  # [m/s^2]
            imu.linear_acceleration.z = az  # [m/s^2] (~9.81 when lying flat)
            imu.angular_velocity.x = gx     # [rad/s]
            imu.angular_velocity.y = gy     # [rad/s]
            imu.angular_velocity.z = gz     # [rad/s] (yaw rate, +CCW)
            self.imu_pub.publish(imu)
        elif not self.imu_warned:
            self.get_logger().error('IMU not detected on Arduino (nan) — not publishing /imu/data_raw!')
            self.imu_warned = True

        # ==================================================================
        # STEP 3: Compute exact time step dt from the Arduino Mega's clock
        # ==================================================================
        # On the very first valid packet, just store the initial baseline and wait for packet #2.
        if self.prev_t_ms is None or self.prev_enc is None:
            self.prev_t_ms = t_ms
            self.prev_enc = enc
            self.prev_yaw = imu_yaw if imu_ok else None
            return

        # Using the Mega's own millis() clock eliminates Linux USB serial scheduling jitter.
        dt_ms = t_ms - self.prev_t_ms
        if dt_ms <= 0 or dt_ms > 2000:
            # Guard against Arduino reboot (t_ms jumped back to 0) or long cable disconnect (>2 s)
            self.prev_t_ms = t_ms
            self.prev_enc = enc
            self.prev_yaw = imu_yaw if imu_ok else None
            return

        dt = dt_ms / 1000.0  # Convert milliseconds -> seconds
        self.prev_t_ms = t_ms

        # Change in encoder ticks since the previous packet
        d_ticks = enc - self.prev_enc
        self.prev_enc = enc

        # ==================================================================
        # STEP 4: Compute & publish motor RPM and cumulative shaft angle
        # ==================================================================
        # Revolutions in this interval = d_ticks / ticks_per_rev
        # Revolutions per second       = (d_ticks / ticks_per_rev) / dt
        # Revolutions per minute (RPM) = revolutions_per_second * 60
        rpm = ((d_ticks / self.ticks_per_rev) / dt) * 60.0

        # Cumulative output shaft rotation in degrees (360 deg per full revolution)
        angle_deg = (enc / self.ticks_per_rev) * 360.0

        self.rpm_pub.publish(Float32(data=float(rpm)))
        self.angle_pub.publish(Float32(data=float(angle_deg)))

        # ==================================================================
        # STEP 5: 2D Dead-Reckoning Odometry (Encoder + IMU Gyro Fusion)
        # ==================================================================
        # Forward arc distance traveled during dt [m]
        ds = d_ticks * self.m_per_tick

        # Heading change during dt [rad] from the Mega's 100 Hz cumulative gyro integration.
        # Because imu_yaw is cumulative (just like encoder ticks), a dropped serial packet
        # will never lose heading!
        if imu_ok and self.prev_yaw is not None:
            dtheta = imu_yaw - self.prev_yaw
            self.prev_yaw = imu_yaw
        else:
            dtheta = 0.0
            if imu_ok:
                self.prev_yaw = imu_yaw

        # Midpoint (2nd-order Runge-Kutta) pose integration (ROBa Lecture 6, Slide 45):
        # Projecting ds along the midpoint heading (yaw + dtheta/2) is much more accurate on
        # curves than using the old heading (yaw) alone.
        self.x += ds * math.cos(self.yaw + 0.5 * dtheta)
        self.y += ds * math.sin(self.yaw + 0.5 * dtheta)

        # Update heading and wrap cleanly into [-pi, +pi] using atan2(sin, cos)
        self.yaw = math.atan2(math.sin(self.yaw + dtheta), math.cos(self.yaw + dtheta))

        # Instantaneous linear velocity [m/s]
        vx = ds / dt

        # Convert 2D yaw angle (rotation purely around Z-axis) into a unit quaternion (0, 0, qz, qw):
        #   qz = sin(yaw / 2),  qw = cos(yaw / 2)
        qz, qw = math.sin(0.5 * self.yaw), math.cos(0.5 * self.yaw)

        # ==================================================================
        # STEP 6: Publish Odometry (/odom, nav_msgs/Odometry)
        # ==================================================================
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'          # Fixed world/odometry reference frame
        odom.child_frame_id = 'base_link'      # Moving robot body frame
        odom.pose.pose.position.x = self.x     # [m]
        odom.pose.pose.position.y = self.y     # [m]
        odom.pose.pose.orientation.z = qz      # 2D yaw quaternion (x=0, y=0 by default)
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx         # Forward speed in base_link frame [m/s]
        odom.twist.twist.angular.z = gz if imu_ok else 0.0  # Yaw rate [rad/s]
        self.odom_pub.publish(odom)

        # ==================================================================
        # STEP 7: Broadcast Dynamic TF Transform (odom -> base_link)
        # ==================================================================
        # TF2 uses this transform so RViz2 knows where 'base_link' (and its child frames
        # 'imu_link' and 'ultrasonic_link') are located inside the fixed 'odom' frame.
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
    """Standard ROS 2 node entry point."""
    rclpy.init()
    node = BridgeNode()
    try:
        # Keep the node running and executing its 100 Hz timer callback until Ctrl+C
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Cleanly release the USB serial port and shut down ROS 2 resources
        node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
