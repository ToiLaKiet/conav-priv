# CoNavPriv

Privileged Spatial Knowledge Transfer for Collaborative Visual Navigation

Ghi tuyến trên Orin bằng Teach và xuất map ảnh cho Patrol JetBot. [Thiết kế ROS 2](docs/Visual_Teach_Repeat_ROS2_Architecture.md)

## Build và chuẩn bị Orin

Từ thư mục gốc repo, dùng Docker Buildx để build cho Linux ARM64.

```bash
docker buildx build --platform linux/arm64 --output type=local,dest=.docker-build .
```

Nếu build trên máy khác, chép `.docker-build/install/` vào cùng vị trí trong repo trên Orin (Ubuntu 22.04 ARM64).

<details>
<summary>Cài runtime trên Orin mới</summary>

[Cài ROS 2 Humble Base](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), rồi chạy từ thư mục gốc repo.

```bash
sudo apt install --no-remove python3-rosdep python3-pip
source /opt/ros/humble/setup.bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -t exec -y
```

Với OAK-D trên Flatbot, cài DepthAI bằng tài khoản chạy Teach. Nếu lỗi quyền USB, xem [hướng dẫn udev cho OAK](https://docs.luxonis.com/hardware/platform/deploy/usb-deployment-guide).

```bash
/usr/bin/python3 -m pip install --user 'depthai==3.9.0' 'numpy<2'
```

</details>

## Đọc cảm biến Flatbot

Xem [sơ đồ node và topic ROS 2 của Flatbot](docs/flatbot-ros2-nodes.html) để lần theo dữ liệu từ phần cứng đến các topic và xem luồng Teach.

Trên Orin, giữ Flatbot agent chạy, nạp ROS 2 và bản build mới rồi khởi động bốn node cảm biến. Launch này chạy độc lập với Teach và có thể chạy song song với Teach.

```bash
ros2 launch vtr_platform_flatbot sensors.launch.py namespace:=robot_01
```

| Node | Topic dưới `/robot_01` | Kiểu dữ liệu |
|---|---|---|
| `imu_node` | `imu/data` | `sensor_msgs/msg/Imu` |
| `wheel_encoders_node` | `joint_states` | `sensor_msgs/msg/JointState` |
| `battery_node` | `battery_state` | `sensor_msgs/msg/BatteryState` |
| `lidar_node` | `scan` | `sensor_msgs/msg/LaserScan` |

Chạy riêng một node bằng `ros2 run vtr_platform_flatbot lidar_node --ros-args -r __ns:=/robot_01`. Xem dữ liệu bằng `ros2 topic echo /robot_01/scan --qos-reliability best_effort`.

IMU phát yaw tương đối và vận tốc góc trục Z. Encoder phát góc và tốc độ của hai bánh theo thông số firmware, `2024` xung/vòng và bán kính `0.0325` m. Hai mặc định có thể chỉnh bằng `counts_per_rev` và `wheel_radius_m`. Mức pin `percentage` nằm trong khoảng `0–1`.

Các node gắn timestamp lúc nhận dữ liệu từ agent. LiDAR dùng 360 ô gần nhất từ agent với góc 0 mặc định là ô 0 của cảm biến. Khi lắp cảm biến lệch hướng, chỉnh `forward_bin_deg` và `clockwise` của `lidar_node`. Có thể đặt `frame_id` của IMU và LiDAR để khớp với TF của robot.

## Khởi động Teach

Trên Orin, nạp môi trường từ thư mục gốc repo trong mỗi terminal chạy ROS.

```bash
source /opt/ros/humble/setup.bash
source .docker-build/install/local_setup.bash
```

Với Flatbot, giữ agent chạy để kết nối Pico và dừng launch ghi ảnh cũ trước khi chạy Teach.

**Flatbot + bàn phím.** Ở terminal thứ nhất, chọn nguồn `keyboard` để Teach nhận Joy từ node bàn phím.

```bash
ros2 launch vtr_bringup teach.launch.py platform:=flatbot \
  namespace:=robot_01 teleop:=true joy_source:=keyboard
```

Ở terminal tương tác riêng đã nạp môi trường ROS, chạy node với cùng namespace.

```bash
ros2 run vtr_platform_flatbot keyboard_joy_node --ros-args -r __ns:=/robot_01
```

Khi phiên Teach báo `RECORDING`, dùng **w/s** để tiến/lùi, **a/d** để quay trái/phải, **Space** để dừng và **Ctrl+C** để thoát. Node gửi trạng thái trung tính sau khoảng 0,2 giây không có phím điều hướng. Giữ phím có thể ngắt một nhịp trước khi terminal bắt đầu lặp phím.

**Flatbot + gamepad.** Cắm gamepad và dùng chế độ mặc định. Nếu có nhiều tay cầm, chọn bằng `joy_device_id`.

```bash
ros2 run joy joy_enumerate_devices
ros2 launch vtr_bringup teach.launch.py platform:=flatbot \
  namespace:=robot_01 teleop:=true
```

**Camera ROS 2 có sẵn.** Đặt `ROS_DOMAIN_ID` trùng với camera rồi thay `camera_topic` và `capture_platform` theo nguồn ảnh.

```bash
ros2 launch vtr_bringup teach.launch.py platform:=external namespace:=robot_01 \
  camera_topic:=/robot_03/front_camera/image_raw capture_platform:=robot_03
```

## Ghi và xuất map

Nạp môi trường trong một terminal khác. Với camera ngoài, thay topic ở lệnh kiểm tra ảnh.

```bash
ros2 topic echo /robot_01/camera/image_raw --once \
  --field header --qos-reliability best_effort
ros2 service call /robot_01/teach/start vtr_interfaces/srv/StartTeach \
  '{map_id: route_001, map_version: 1}'
ros2 topic echo /robot_01/mapping/status --once
```

Chờ `status: 1` (`RECORDING`) rồi đi tuyến. Lần đầu dùng Flatbot, kê bánh để kiểm tra chiều chạy và cách dừng. Với gamepad, đưa cần trái về giữa, thả **LB/L1** rồi giữ lại để lái.

Đi hết tuyến, dùng `session_id` từ lệnh start để lưu map.

```bash
ros2 service call /robot_01/teach/stop vtr_interfaces/srv/StopTeach \
  "{session_id: 'your_session_id'}"
```

Khi terminal launch báo đã lưu, xuất map thành các JPEG đánh số cho Patrol JetBot.

```bash
ros2 run vtr_mapping export_patrol_topomap \
  "$HOME/.local/share/conavpriv/maps/route_001/1" route_001_patrol
```
