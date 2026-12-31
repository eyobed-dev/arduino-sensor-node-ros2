# Arduino Sensor Node for ROS 2

**Authors:** Eyobed Awel Nuri, Adar Otineo, Kapembwa Mupundu

## Wiring (Arduino Mega 2560)
| Sensor | Mega Pins |
| :--- | :--- |
| Encoder | `D2`, `D4` |
| IMU | `D20`, `D21` |
| Ultrasonic | `SDA`, `SCL` (near `AREF`) |

## 1. Flash Arduino Mega
Install **`LSM6` by Pololu** in Arduino IDE, then upload `firmware/sensor_node/sensor_node.ino` (`115200` baud). Keep the IMU still for 1 s on startup.

## 2. Run on Raspberry Pi 3B (ROS 2 Humble)
```bash
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch arduino_sensor_bridge bringup.launch.py
```
Publishes `/ultrasonic`, `/imu/data_raw`, `/odom`, `/motor/rpm`, `/motor/angle_deg`, `/tf`, `/tf_static`.

## 3. Visualize on Laptop
```bash
./run_rviz2.sh
```
For live 1D curves alongside RViz2:
```bash
docker run --rm -it --net=host -e DISPLAY="${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1 \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds_eth.xml -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$(pwd)/fastdds_eth.xml:/fastdds_eth.xml:ro" osrf/ros:humble-desktop \
  ros2 run rqt_plot rqt_plot /motor/rpm/data /ultrasonic/range /imu/data_raw/angular_velocity/z
```

## 4. Recording
Record:
```bash
ros2 bag record /ultrasonic /imu/data_raw /odom /motor/rpm /motor/angle_deg /tf /tf_static -o recording
```
Replay:
```bash
ros2 bag play recording --loop
```
