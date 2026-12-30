# Arduino Mega 2560 Sensor Node for ROS 2

Minimal 2-file bridge: **Arduino Mega 2560** (1 encoder + 1 SRF08 ultrasonic + 1 Pololu MinIMU-9 v5 IMU) → USB Serial → **Raspberry Pi 3B** (ROS 2 Humble) → **RViz2**.

## 1. Wiring (Arduino Mega 2560)
| Signal | Mega Pin |
| :--- | :--- |
| Encoder A / B (Nexus Robot 16002) | `D2` (`INT4`) / `D4` |
| IMU (Pololu MinIMU-9 v5, `0x6B`) SDA / SCL | `D20` / `D21` (mount flat so `az ≈ 9.81 m/s²`) |
| Ultrasonic (Devantech SRF08, `0x70`) SDA / SCL | `SDA` / `SCL` (next to `AREF`, shared I²C bus) |
| Power (VCC/VIN & GND) | `5V` / `GND` (motor power separate on 12V DC) |

## 2. Flash Arduino Mega
1. In Arduino IDE, install **`LSM6`** by **Pololu** (*Sketch → Include Library → Manage Libraries*).
2. Open `firmware/sensor_node/sensor_node.ino`, select **Arduino Mega or Mega 2560**, upload, and keep the IMU flat & still for 1 s on startup while gyro bias calibrates.
3. Verify Serial Monitor (`115200` baud) outputs 10 values per line:
```text
t_ms,enc,dist_m,ax,ay,az,gx,gy,gz,yaw_rad
```

## 3. Build & Run on Raspberry Pi 3B
```bash
cd ~/arduino-sensor-node-ros2/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch arduino_sensor_bridge bringup.launch.py
```

## 4. Published Topics & Frames
- `/ultrasonic` (`sensor_msgs/Range`) — REP-117 (`NaN` = I²C fault, `+inf` = no echo / clear, `-inf` = `< 3 cm`)
- `/imu/data_raw` (`sensor_msgs/Imu`) — accel (`m/s²`) & gyro (`rad/s`), suppressed on `NaN`
- `/odom` (`nav_msgs/Odometry`) — benchtop 2D dead-reckoning pipeline demo (encoder + 100 Hz gyro yaw)
- `/motor/rpm` (`std_msgs/Float32`) — output shaft speed (`768` ticks/rev)
- `/motor/angle_deg` (`std_msgs/Float32`) — cumulative output shaft angle in degrees
- `/tf`, `/tf_static` — `odom → base_link → {imu_link, ultrasonic_link}`

## 5. Visualize Live Data (Laptop)
Make sure your laptop and Raspberry Pi are on the same Ethernet link (`10.42.0.x`, matching `fastdds_eth.xml`) or hotspot.

**3D View (RViz2 — TF frames, `/odom` trail, 55° `/ultrasonic` cone):**
```bash
./run_rviz2.sh
```

**Live 1D Plots (`rqt_plot` — motor RPM, ultrasonic range, IMU gyro Z):**
```bash
docker run --rm -it --net=host -e DISPLAY="${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1 \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds_eth.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$(pwd)/fastdds_eth.xml:/fastdds_eth.xml:ro" \
  osrf/ros:humble-desktop \
  ros2 run rqt_plot rqt_plot /motor/rpm/data /ultrasonic/range /imu/data_raw/angular_velocity/z
```

## 6. Recording (`ros2 bag`)
**Record:**
```bash
ros2 bag record /ultrasonic /imu/data_raw /odom /motor/rpm /motor/angle_deg /tf /tf_static -o recording
```

**Replay offline into RViz2** *(stop `bringup.launch.py` first)*:
```bash
ros2 bag play recording --loop
```
