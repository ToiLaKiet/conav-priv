# CoNavPriv

Privileged Spatial Knowledge Transfer for Collaborative Visual Navigation

Ghi tuyến trên Orin bằng Teach và xuất map ảnh cho Patrol JetBot. [Thiết kế ROS 2](docs/Visual_Teach_Repeat_ROS2_Architecture.md)

## Pha Teach

![Luồng ROS 2 của Teach trên Flatbot. Camera cấp ảnh cho Map Recorder, Mission Manager điều phối phiên, và Teleop gửi lệnh lái từ Joy tới driver.](docs/ros2-teach.svg)

Topic và service trong sơ đồ dùng tên tương đối dưới `/robot_01`. Luồng lái bật bằng `teleop:=true`. Khi dùng camera ROS 2 có sẵn, `camera_topic` thay cho `camera/image_raw` ở đầu vào của `map_recorder_node`.

### 1. Nạp môi trường

<details>
<summary>Build và chuẩn bị Orin lần đầu</summary>

Từ thư mục gốc repo, dùng Docker Buildx để build cho Linux ARM64.

```bash
docker buildx build --platform linux/arm64 --output type=local,dest=.docker-build .
```

Nếu build trên máy khác, chép `.docker-build/install/` vào cùng vị trí trong repo trên Orin (Ubuntu 22.04 ARM64).

**Cài runtime trên Orin mới**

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

Trên Orin, chạy từ thư mục gốc repo trong mỗi terminal dùng ROS 2. Nếu chưa có bản build, mở phần chuẩn bị ngay bên dưới.

```bash
source /opt/ros/humble/setup.bash
source .docker-build/install/local_setup.bash
```
### 2. Khởi động Teach và Joy

Giữ Flatbot agent chạy để kết nối Pico và dừng launch ghi ảnh cũ trước khi chạy Teach.

Trong **terminal 1**, khởi động Teach cùng camera OAK-D và chọn nguồn Joy là bàn phím.

```bash
ros2 launch vtr_bringup teach.launch.py platform:=flatbot \
  namespace:=robot_01 teleop:=true joy_source:=keyboard
```

Trong **terminal 2**, chạy node bàn phím với cùng namespace. Giữ terminal này mở để nhập phím khi phiên bắt đầu ghi.

```bash
ros2 run vtr_platform_flatbot keyboard_joy_node --ros-args -r __ns:=/robot_01
```

<details>
<summary>Dùng gamepad hoặc nguồn camera ROS 2 có sẵn</summary>

**Gamepad.** Cắm gamepad và khởi động Teach với nguồn Joy mặc định. Nếu có nhiều tay cầm, chọn bằng `joy_device_id`.

```bash
ros2 run joy joy_enumerate_devices
ros2 launch vtr_bringup teach.launch.py platform:=flatbot \
  namespace:=robot_01 teleop:=true
```

Khi phiên đang ghi, đưa cần trái về giữa, thả **LB/L1** rồi giữ lại để lái.

**Camera ROS 2 có sẵn.** Đặt `ROS_DOMAIN_ID` trùng với camera rồi thay `camera_topic` và `capture_platform` theo nguồn ảnh.

```bash
ros2 launch vtr_bringup teach.launch.py platform:=external namespace:=robot_01 \
  camera_topic:=/robot_03/front_camera/image_raw capture_platform:=robot_03
```

</details>

### 3. Ghi tuyến

Trong **terminal 3**, bắt đầu phiên Teach. Đổi `map_id` hoặc `map_version` nếu cặp giá trị này đã được dùng cho một snapshot đã lưu.

```bash
ros2 service call /robot_01/teach/start vtr_interfaces/srv/StartTeach \
  '{map_id: route_001, map_version: 1}'
ros2 topic echo /robot_01/mapping/status --once
```

Giữ lại `session_id` từ phản hồi `teach/start`. Khi thấy `status: 1` (`RECORDING`), quay lại terminal bàn phím và dùng **w/s** để tiến/lùi, **a/d** để quay trái/phải, **Space** để dừng. **Ctrl+C** thoát node bàn phím. Lần đầu dùng Flatbot, kê bánh để kiểm tra chiều quay và cách dừng.

Node gửi trạng thái trung tính sau khoảng 0,2 giây không nhận phím điều hướng. Khi giữ phím, xe có thể ngắt một nhịp trước khi terminal bắt đầu lặp phím.

<details>
<summary>Kiểm tra camera nếu chưa vào RECORDING</summary>

```bash
timeout 5s ros2 topic echo /robot_01/camera/image_raw --once \
  --field header --qos-reliability best_effort
```

Với camera ngoài, thay topic bằng giá trị đã đặt trong `camera_topic`.

</details>

### 4. Lưu và xuất map

Khi đi hết tuyến, gọi `teach/stop` với `session_id` của phiên vừa ghi.

```bash
ros2 service call /robot_01/teach/stop vtr_interfaces/srv/StopTeach \
  "{session_id: 'your_session_id'}"
```

Chờ terminal launch báo đã lưu. Với ví dụ trên, ảnh JPEG nằm trong `~/.local/share/conavpriv/maps/route_001/1/images/`. Để xuất ảnh đánh số cho Patrol JetBot, chạy:

```bash
ros2 run vtr_mapping export_patrol_topomap \
  "$HOME/.local/share/conavpriv/maps/route_001/1" route_001_patrol
```

<details>
<summary>Bảng node và topic cảm biến Flatbot</summary>

| Cảm biến | Node hoặc nguồn | Topic ROS 2 hoặc endpoint HTTP | Kiểu dữ liệu |
|---|---|---|---|
| OAK-D RGB | `camera_node` | `/robot_01/camera/image_raw` | `sensor_msgs/msg/Image` |
| OAK-D RGB | Flatbot agent | `GET /snapshot` | JPEG |
| OAK-D độ sâu | Flatbot agent | `GET /depth_raw` | PNG 16-bit, đơn vị mm |
| Thông số camera | Flatbot agent | `GET /depth_meta` | JSON |
| IMU | `imu_node` | `/robot_01/imu/data` | `sensor_msgs/msg/Imu` |
| Encoder bánh xe | `wheel_encoders_node` | `/robot_01/joint_states` | `sensor_msgs/msg/JointState` |
| Pin | `battery_node` | `/robot_01/battery_state` | `sensor_msgs/msg/BatteryState` |
| LiDAR | `lidar_node` | `/robot_01/scan` | `sensor_msgs/msg/LaserScan` |

[Sơ đồ node và topic cảm biến Flatbot](docs/flatbot-ros2-nodes.html#sensor-heading)

</details>

## Pha Navigate

Pha Navigate chưa có luồng hoàn chỉnh để chạy robot.

![Luồng ROS 2 của Localizer. Node nhận ảnh và snapshot Teach, có thể theo dõi trạng thái phiên, rồi phát localization/estimate và localization/belief.](docs/ros2-localization.svg)

`localization.launch.py` mặc định dùng namespace `/robot_02`. Nguồn camera chạy riêng và có thể remap qua `camera_topic`. Localizer đọc bản sao snapshot Teach trên máy Navigate. Nếu để trống `map_id`, node chờ `mission/state` ở chế độ `REPEAT`.

`localizer_node` đọc snapshot Teach và khai báo hai topic `localization/estimate` và `localization/belief`. Hàm `observation_distances()` để `pass` cho phương pháp định vị sau này. Khi được triển khai, hàm trả một khoảng cách L2 embedding cho mỗi ảnh tham chiếu theo thứ tự `node_id`. Bayesian filter hiệu chỉnh λ₁ từ quan sát đầu tiên có đủ độ phân tán rồi đổi khoảng cách thành likelihood. Trong lúc chờ phương pháp định vị, node báo `INITIALIZING` khi nhận ảnh và gửi belief rỗng.
