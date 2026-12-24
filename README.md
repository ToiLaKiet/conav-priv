# CoNavPriv

Privileged Spatial Knowledge Transfer for Collaborative Visual Navigation

[Thiết kế ROS 2](docs/Visual_Teach_Repeat_ROS2_Architecture.md)

## Chạy Teach với camera ROS 2 có sẵn

Teach core nhận ảnh qua topic nên dùng được với robot khác hoặc máy đang phát lại dữ liệu. Nếu camera đã publish ảnh màu `sensor_msgs/msg/Image` có timestamp và frame ID, chỉ cần build core và trỏ tới topic đó:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/vtr_{bringup,interfaces,mapping,mission} --ignore-src --rosdistro humble -y
colcon build --symlink-install --packages-up-to vtr_bringup
source install/setup.bash
ros2 launch vtr_bringup teach.launch.py platform:=external namespace:=robot_03 \
  camera_topic:=/robot_03/front_camera/image_raw capture_platform:=robot_03 \
  camera_profile:=front_rgb
```

`platform:=external` chỉ chạy Mission Manager và Map Recorder. Camera driver chạy riêng. Topic ảnh có thể ở namespace khác nếu dùng tên tuyệt đối. Với ví dụ này, gọi các service ghi tuyến ở mục bên dưới qua `/robot_03` và kiểm tra ảnh ở `/robot_03/front_camera/image_raw`.

## Chạy Teach trên Flatbot

Launch mặc định mở OAK-D, publish ảnh trong namespace của robot và ghi snapshot theo yêu cầu. Có thể bật lái bằng gamepad qua Flatbot agent. Khi dùng adapter OAK-D, dành riêng camera cho ROS 2 và đóng các viewer đang lấy ảnh hoặc depth từ agent.

### 1. Build trên Orin

Dùng Jetson Orin Nano với ROS 2 Humble, Python hệ thống và DepthAI 3.9.0 đã kiểm tra trên OAK-D. Nếu Orin chưa có Humble hoặc công cụ build, xem [hướng dẫn cài ROS 2 Humble trên Ubuntu](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).

Tại thư mục gốc của repo trên Orin, chạy:

```bash
source /opt/ros/humble/setup.bash
python3 -c 'import depthai; print(depthai.__version__)'
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install
source install/setup.bash
ros2 launch vtr_bringup teach.launch.py platform:=flatbot namespace:=robot_01
```

Lệnh launch dùng `~/.local/share/conavpriv/maps` làm kho map. Truyền `map_root:=/duong/dan/maps` nếu muốn lưu ở nơi khác. Cấu hình [Flatbot](src/vtr_platform_flatbot/config/teach.yaml) mặc định xuất RGB 640 × 360 ở 10 FPS, lấy mẫu map cách nhau 2 giây và giữ cả ảnh đầu lẫn ảnh cuối nhận được.

#### Bật gamepad

Kết nối gamepad với Orin và kiểm tra agent đang báo `motor.ok: true` trước khi bật lái. Bridge gọi API cục bộ của [Flatbot agent](robot/flatbot_control/agent/flatbot_agent.py). Agent giữ cổng USB CDC của Pico. Trong lượt thử, để ROS 2 là nguồn lệnh duy nhất cho agent và kê bánh lên trước khi kiểm tra hướng, nút nhả và dừng khi rút gamepad.

```bash
systemctl is-active flatbot-agent
curl --fail --silent http://127.0.0.1:8100/status | python3 -c 'import json,sys; print(json.load(sys.stdin)["motor"])'
ros2 run joy joy_enumerate_devices
ros2 launch vtr_bringup teach.launch.py platform:=flatbot namespace:=robot_01 teleop:=true
```

Dùng `joy_device_id:=...` nếu có nhiều tay cầm. Sau khi phiên Teach báo `RECORDING`, thả LB/L1 và đưa cần trái về giữa để mở khóa. Giữ LB/L1 rồi dùng cần trái để đi và rẽ. Khi nhả nút, mất tín hiệu joystick, dừng phiên Teach hoặc platform báo lỗi, đường điều khiển yêu cầu dừng. Mapping mặc định theo [ROS 2 game_controller_node](https://index.ros.org/p/joy/) và chỉnh được trong [profile Flatbot](src/vtr_platform_flatbot/config/teach.yaml).

### 2. Ghi và lưu tuyến

Mở terminal thứ hai trong cùng repo trên Orin:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /robot_01/camera/image_raw --once --field header --qos-reliability best_effort
ros2 service call /robot_01/teach/start vtr_interfaces/srv/StartTeach \
  "{map_id: route_001, map_version: 1}"
```

Lưu `session_id` từ response. Theo dõi `ros2 topic echo /robot_01/mapping/status`. Khi nhận `status: 1` (`RECORDING`), bắt đầu đi tuyến. Sau khi kết thúc, thay `SESSION_ID` bằng giá trị đã lưu rồi gọi:

```bash
ros2 service call /robot_01/teach/stop vtr_interfaces/srv/StopTeach "{session_id: SESSION_ID}"
```

`accepted: true` xác nhận yêu cầu. `status: 2` (`SAVED`) xác nhận map đã lưu. `status: 3` (`FAILED`) kèm lý do lỗi. Dùng `ros2 service call /robot_01/mission/stop std_srvs/srv/Trigger "{}"` để hủy phiên đang ghi. Mỗi phiên bản map chỉ lưu một lần. Dùng phiên bản mới khi ghi lại cùng tuyến.

### 3. Xuất map cho Patrol JetBot

```bash
ros2 run vtr_mapping export_patrol_topomap \
  "$HOME/.local/share/conavpriv/maps/route_001/1" route_001_patrol
```

Thư mục `route_001_patrol/` chứa `0.jpg`, `1.jpg`, … theo thứ tự tuyến. Chép thư mục này sang JetBot để dùng với `--topomap-dir` và chạy `--query` trên ảnh IMX219.

### Tích hợp thêm platform

Khi cần một lệnh launch tự mở camera của robot mới, tạo package `vtr_platform_<tên>` có `launch/teach_camera.launch.py`. Entry point nhận `namespace`, `camera_topic` và `camera_frame`, rồi publish ảnh vào topic đã chọn. Có thể thêm `config/teach.yaml` để đặt tham số camera và recorder. Sau khi build và source package đó, chọn `platform:=<tên>` trong launch Teach. Xem [adapter Flatbot](src/vtr_platform_flatbot/launch/teach_camera.launch.py) làm mẫu.
