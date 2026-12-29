# Arduino Mega 2560 Sensor Node for ROS 2

Minimal 2-file bridge: **Arduino Mega 2560** (1 encoder + 1 ultrasonic + 1 IMU) → USB Serial → **Raspberry Pi 3B** (ROS 2 Humble) → **RViz2**.

## 1. Wiring (Arduino Mega 2560)
| Signal | Mega Pin |
| :--- | :--- |
| Encoder A / B | `D2` / `D4` |
| Ultrasonic (Devantech SRF08, `0x70`) SDA / SCL | `D20` / `D21` (shared I2C bus) |
| IMU (Pololu MinIMU-9 v5, `0x6B`) SDA / SCL | `D20` / `D21` (shared I2C bus) |
| Power (VCC/VIN & GND) | `5V` / `GND` |

## 2. Flash Arduino Mega
1. In Arduino IDE, install the **`LSM6`** library by **Pololu** (*Sketch → Include Library → Manage Libraries*).
2. Open `firmware/sensor_node/sensor_node.ino`, select **Arduino Mega 2560**, upload, and check Serial Monitor (`115200` baud) for:
```
t_ms,enc,dist_m,ax,ay,az,gx,gy,gz,yaw_rad
```

## 3. Build & Run on Raspberry Pi 3B
```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch arduino_sensor_bridge bringup.launch.py
```

## 4. What It Publishes
- `/ultrasonic` (`sensor_msgs/Range`) — live distance cone in RViz2
- `/imu/data_raw` (`sensor_msgs/Imu`) — accel (`m/s²`) & gyro (`rad/s`)
- `/odom` (`nav_msgs/Odometry`) — 2D pose from encoder distance + IMU gyro yaw
- `/motor/rpm` (`std_msgs/Float32`) — wheel speed in RPM
- `/motor/angle_deg` (`std_msgs/Float32`) — cumulative wheel angle in degrees
- `/tf` — `odom → base_link`, `base_link → imu_link`, `base_link → ultrasonic_link`

## 5. Defense Backup (`ros2 bag`)
```bash
ros2 bag record /ultrasonic /imu/data_raw /odom /tf /tf_static -o defense_backup
```
