# CoNavPriv

Privileged Spatial Knowledge Transfer for Collaborative Visual Navigation

[Thiết kế ROS 2](docs/Visual_Teach_Repeat_ROS2_Architecture.md)

## Build bằng Docker

Chạy từ thư mục gốc repo với Docker Engine và Buildx. Docker build cho Linux ARM64 trên nền Ubuntu 22.04 và ROS 2 Humble, rồi xuất các package đã cài vào `.docker-build/install/`.

```bash
docker buildx build --platform linux/arm64 --output type=local,dest=.docker-build .
```

Dùng kết quả build trên Orin chạy Ubuntu 22.04 ARM64 với ROS 2 Humble. Nếu build trên máy khác, chép nguyên thư mục `.docker-build/install/` sang vị trí tương ứng trong repo trên Orin.

## Chuẩn bị runtime trên Orin

Trên máy mới, cài ROS 2 Humble bản Base theo [hướng dẫn chính thức](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). Sau đó cài dependency runtime từ `package.xml`. Máy đã cài đủ dependency có thể chuyển sang bước chạy Teach.

```bash
sudo apt install --no-remove python3-rosdep python3-pip
source /opt/ros/humble/setup.bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -t exec -y
```

Nếu dùng adapter OAK-D của Flatbot và Orin chưa có DepthAI 3.9.0, cài bằng tài khoản sẽ chạy Teach. Khi gặp lỗi quyền truy cập camera, xem mục udev trong [hướng dẫn OAK USB](https://docs.luxonis.com/hardware/platform/deploy/usb-deployment-guide).

```bash
/usr/bin/python3 -m pip install --user 'depthai==3.9.0' 'numpy<2'
```

## Chạy Teach trên host

Trong mỗi terminal dùng để chạy ROS, nạp kết quả build:

```bash
source /opt/ros/humble/setup.bash
source .docker-build/install/local_setup.bash
```

**Flatbot, ghi ảnh và lái bằng gamepad.** Giữ Flatbot agent chạy trên Orin để nối Pico. Dừng launch ghi ảnh cũ, kết nối gamepad với Orin rồi chạy:

```bash
ros2 run joy joy_enumerate_devices
ros2 launch vtr_bringup teach.launch.py platform:=flatbot namespace:=robot_01 teleop:=true
```

Dùng `joy_device_id:=...` nếu có nhiều tay cầm. Sau khi Teach báo `RECORDING`, đưa cần trái về giữa, thả rồi giữ **LB/L1** để lái. Kê bánh ở lượt đầu để kiểm tra chiều chạy và thao tác dừng.

**Robot đã có topic ảnh ROS 2.** Dùng cùng `ROS_DOMAIN_ID` với camera. Ví dụ dưới đây giữ namespace mission là `robot_01` và đọc ảnh từ `robot_03`.

```bash
ros2 launch vtr_bringup teach.launch.py platform:=external namespace:=robot_01 \
  camera_topic:=/robot_03/front_camera/image_raw capture_platform:=robot_03
```

## Ghi và xuất map

Mở terminal thứ hai và nạp hai file setup như trên. Với camera external, thay topic kiểm tra ảnh bằng topic đã chọn.

```bash
ros2 topic echo /robot_01/camera/image_raw --once --field header --qos-reliability best_effort
ros2 service call /robot_01/teach/start vtr_interfaces/srv/StartTeach \
  '{map_id: route_001, map_version: 1}'
ros2 topic echo /robot_01/mapping/status --once
```

Khi thấy `status: 1` (`RECORDING`), bắt đầu đi tuyến. Thay `SESSION_ID` bằng giá trị được trả về để lưu map. Terminal launch báo kết quả lưu.

```bash
ros2 service call /robot_01/teach/stop vtr_interfaces/srv/StopTeach \
  "{session_id: 'SESSION_ID'}"
```

Map mặc định nằm tại `~/.local/share/conavpriv/maps` trên Orin. Xuất các JPEG đánh số cho Patrol JetBot:

```bash
ros2 run vtr_mapping export_patrol_topomap \
  "$HOME/.local/share/conavpriv/maps/route_001/1" route_001_patrol
```
