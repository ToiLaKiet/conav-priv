# Visual Teach & Repeat trên ROS 2

Thiết kế triển khai cho hai robot có thể thay thế độc lập. Robot **Teach** ghi một tuyến từ camera khi người dùng lái. Robot **Navigate** nhận map, định vị bằng camera của mình và tự bám tuyến. MVP dùng một tuyến có thứ tự và robot mặt đất có thể bám waypoint 2D. Khả năng dùng lại map và bám tuyến cần được kiểm chứng cho từng cặp robot.

## 1. Vai trò và nền tảng

Vai trò do launch quyết định. Tham số `platform` chọn camera adapter, motion controller, driver, frame và giới hạn vận hành. Một nền tảng có thể chạy Teach, Navigate hoặc cả hai tùy các adapter mà nó cung cấp.

| Giao diện chung | Phần phụ thuộc nền tảng |
|---|---|
| Camera xuất ảnh màu trên `camera/image_raw` | Driver, lấy timestamp, calibration và cấu hình camera |
| Core lưu và mở map theo `map_id` và `map_version` | Camera profile và nguồn ảnh của robot Teach |
| Core xuất waypoint 2D theo mét | Bộ bám waypoint theo động học, giới hạn vận tốc và actuator driver |

Core gồm mapping, localization, subgoal selection, local planning và mission management. Core dùng ROS interface và map store chung. Bringup nối adapter với Core. Phần điều khiển thiết bị nằm trong các package platform. Localizer có thể thay encoder hoặc bộ lọc, còn Local Planner có thể thay adapter model khi các hợp đồng đầu ra được giữ nguyên.

| Vai trò MVP | Platform | Tích hợp ban đầu |
|---|---|---|
| Teach, `/robot_01` | Flatbot, Jetson Orin Nano, L4T 36.4.3 | OAK-D USB qua DepthAI 3.9.0. Một tiến trình mở camera và publish ảnh. Flatbot agent mở kết nối USB CDC đến Pico. `sensors.launch.py` chạy riêng để publish IMU, encoder, pin và scan LiDAR. |
| Navigate, `/robot_02` | JetBot, Jetson Nano, JetPack 4.5, L4T 32.5.0 | IMX219-160 qua CSI/GStreamer, CosPlace + Bayesian filter, GNM và bộ bám waypoint differential-drive. Kiểm thử môi trường ROS 2 trên Nano cùng camera và runtime inference hiện có trước khi chốt cách cài đặt. |

Các profile trên là hai ví dụ triển khai đầu tiên. Khi thay robot, chọn profile và adapter phù hợp rồi kiểm tra lại góc nhìn camera, khả năng định vị chung map và tính khả thi của waypoint theo động học mới.

## 2. Luồng qua hai robot

```mermaid
flowchart LR
    subgraph T["Teach · namespace /robot_01"]
        TC["Camera adapter"] --> REC["Map Recorder"]
        TELEOP["Joystick → Teleop"] --> TS["Safety → Driver"]
    end
    REC --> MAP[("Map snapshot theo phiên bản")]
    MAP -->|"Chép qua SSH và validate"| COPY[("Map cục bộ trên Navigate")]
    subgraph N["Navigate · namespace /robot_02"]
        NC["Camera adapter"] --> LOC["Localizer"]
        NC --> PLAN["Local Planner"]
        LOC --> SEL["Subgoal Selector"]
        SEL --> PLAN
        PLAN --> CTRL["Motion Controller"]
        CTRL --> NS["Safety → Driver"]
    end
    COPY --> LOC
    COPY --> SEL
    COPY --> PLAN
```

Mỗi robot có Mission Manager và command topics trong namespace của nó. Các node dùng tên tương đối. Bringup remap driver dùng tên tuyệt đối và đặt frame ID riêng cho từng instance. MVP trao đổi map bằng file. Robot Navigate đọc được map từ bản sao cục bộ mà không cần kết nối DDS với robot Teach.

## 3. Hợp đồng map

```text
maps/<map_id>/<map_version>/
├── metadata.yaml
├── nodes.csv
└── images/
    ├── 000000.jpg
    └── 000001.jpg
```

| Tệp | Nội dung tối thiểu |
|---|---|
| `metadata.yaml` | `schema_version: 1`, `map_id`, `map_version`, `capture_platform`, `camera_profile`, `sampling_policy` và `image_preprocessing`. Camera profile ghi nguồn camera, kích thước ảnh lưu và tham chiếu calibration nếu có. |
| `nodes.csv` | Các cột `node_id,image_path,capture_stamp_ns`. ID số nguyên liên tiếp từ 0, đồng thời là thứ tự trên tuyến. `image_path` tương đối với thư mục snapshot. Timestamp lấy từ ảnh camera. |
| `images/` | JPEG màu. Kích thước ảnh lưu theo camera profile. Model adapter thực hiện resize và chuẩn hóa cho inference. |

- `map_id` định danh tuyến. `map_version` là số nguyên dương định danh một snapshot của tuyến. `schema_version` định danh cấu trúc dữ liệu. Mỗi mission Repeat ghim một cặp `(map_id, map_version)`.
- Recorder ghi vào thư mục tạm cạnh thư mục đích, kiểm tra metadata, thứ tự node, đường dẫn và khả năng giải mã tất cả ảnh trước khi đổi tên thành snapshot hoàn chỉnh. Snapshot đã công bố chỉ đọc. Phiên bản đích đã tồn tại thì báo lỗi.
- Khi chuyển máy, chép vào thư mục tạm trên Navigate, validate rồi mới đổi tên. Core mở cùng một snapshot cục bộ. Cache descriptor, nếu dùng, phải khớp snapshot, model và tiền xử lý.
- Để thử với Patrol JetBot hiện có, exporter tạo thư mục riêng chứa `0.jpg`, `1.jpg`, … theo `node_id`. Exporter giữ nguyên nội dung JPEG. Loader ROS 2 sau này đọc snapshot trực tiếp. [Định dạng topomap của Patrol JetBot](https://github.com/ToiLaKiet/the-patrol-jetbot/blob/main/robot/src/teach/README.md#L37-L59)

## 4. ROS 2 topics và dữ liệu

Bảng dùng tên node rút gọn. Ví dụ `Camera` là `camera_node` và `Mission` là `mission_manager_node`. Các message không ghi package là message đề xuất trong `vtr_interfaces/msg`.

| Topic | Kiểu | Publish → Subscribe |
|---|---|---|
| `camera/image_raw` | `sensor_msgs/msg/Image` | Camera → Recorder hoặc Localizer + Planner |
| `imu/data` | `sensor_msgs/msg/Imu` | `imu_node` của Flatbot → dữ liệu yaw và gyro Z |
| `joint_states` | `sensor_msgs/msg/JointState` | `wheel_encoders_node` của Flatbot → góc và vận tốc hai bánh |
| `battery_state` | `sensor_msgs/msg/BatteryState` | `battery_node` của Flatbot → điện áp, dòng điện và mức pin |
| `scan` | `sensor_msgs/msg/LaserScan` | `lidar_node` của Flatbot → scan LiDAR 2D |
| `joy` | `sensor_msgs/msg/Joy` | Gamepad hoặc node bàn phím → Teleop |
| `cmd_vel/teleop` | `MotionCommand` | Teleop → Safety |
| `mission/state` | `MissionState` | Mission → Recorder, Localizer, Selector, Planner, Controller, Teleop, Safety |
| `mapping/status` | `MappingStatus` | Recorder → Mission |
| `localization/estimate` | `LocalizationEstimate` | Localizer → Selector, Mission, Safety |
| `localization/belief` | `LocalizationBelief` | Localizer → Diagnostics |
| `navigation/subgoal` | `Subgoal` | Selector → Planner |
| `navigation/goal_status` | `GoalStatus` | Selector → Mission |
| `navigation/waypoints` | `WaypointSequence` | Planner → Controller, Diagnostics |
| `cmd_vel/navigation` | `MotionCommand` | Controller → Safety |
| `cmd_vel` | `geometry_msgs/msg/Twist` | Safety → Driver |
| `platform/status` | `PlatformStatus` | Driver → Safety, Mission, Diagnostics |

[Sơ đồ node và topic Flatbot](flatbot-ros2-nodes.html) mô tả luồng dữ liệu cảm biến và Teach theo mã hiện tại. Các node có thể xuất `diagnostics` bằng `diagnostic_msgs/msg/DiagnosticArray`. Diagnostics và `rosbag2` phục vụ replay và đo độ trễ.

### Payload tối thiểu

Các message custom dùng `std_msgs/Header header`. Các trường ID và phiên bản dưới đây dùng cùng kiểu xuyên suốt topic, service và action.

| Message | Trường ngoài `header` |
|---|---|
| `MissionState` | `session_id`, `mode`, `map_id`, `map_version`, `target_node_id` |
| `MappingStatus` | `session_id`, `map_id`, `map_version`, `status`, `node_count`, `reason` |
| `LocalizationEstimate` | `session_id`, `map_id`, `map_version`, `current_node_id`, `confidence`, `status` |
| `LocalizationBelief` | `session_id`, `map_id`, `map_version`, `node_ids[]`, `probabilities[]` |
| `Subgoal` | `session_id`, `map_id`, `map_version`, `node_id` |
| `GoalStatus` | `session_id`, `target_node_id`, `status`, `reason` |
| `WaypointSequence` | `session_id`, `subgoal_node_id`, `points[]` kiểu `geometry_msgs/Point[]`, `valid` |
| `MotionCommand` | `session_id`, `twist` kiểu `geometry_msgs/Twist` |
| `PlatformStatus` | `ready`, `reason` |

- `session_id` là string duy nhất cho mỗi mission. `map_id` là string, `map_version` là `uint32` và các node ID là `int32`, với `-1` biểu thị chưa có node. `mode` và `status` dùng hằng số `uint8` theo từng message. `node_count` là `uint32`. `confidence` và `probabilities[]` dùng `float32`. Mảng belief khớp thứ tự node, kích thước bằng nhau và tổng xác suất bằng 1 trong sai số số học. Ngưỡng confidence phải được đánh giá trên tuyến thử.
- **Ảnh.** Adapter xuất `bgr8` với frame camera và timestamp lúc lấy ảnh. Recorder giữ timestamp trong map. CosPlace và GNM hiện nhận BGR và dùng preprocessing riêng để tạo tensor RGB chuẩn hóa `[3, 64, 85]`. [Preprocessing của Patrol JetBot](https://github.com/ToiLaKiet/the-patrol-jetbot/blob/main/robot/src/utils.py#L8-L22)
- **Waypoint.** `header.frame_id` là base frame của robot tại thời điểm ảnh quan sát mới nhất dùng để suy luận. `header.stamp` giữ timestamp của ảnh đó. `points[]` theo thứ tự bám, đơn vị mét, `x` tới trước, `y` sang trái, `z = 0`. Planner mở ảnh subgoal từ snapshot bằng `node_id`.
- **Scale GNM.** Adapter đổi tọa độ normalized sang mét trước khi publish. Patrol JetBot hiện nhân `max_v / frame_rate` trong controller ghép với GNM. Khi port sang ROS 2, chuyển phép đổi vào adapter và xác nhận scale của checkpoint và cấu hình baseline. Controller ROS 2 nhận mét. [Hợp đồng planner và controller hiện tại](https://github.com/ToiLaKiet/the-patrol-jetbot/blob/main/robot/src/navigation/README.md#L192-L215)
- **Lệnh.** Teleop giữ timestamp của bản tin joystick. Controller giữ timestamp của waypoint. Safety kiểm tra tuổi của input theo timestamp nguồn, kể cả khi downstream publish lại. `MotionCommand` có session để Safety nhận biết lệnh thuộc mission nào. Safety là publisher duy nhất của `cmd_vel`.

### QoS và timeout

Khởi đầu với camera và joystick `best_effort/volatile`, queue ngắn. Các topic trạng thái và lệnh dùng `reliable/volatile` với queue nhỏ. Riêng `mission/state` dùng `reliable/transient_local`, depth 1, kèm heartbeat. Bringup đặt QoS tương thích với driver bên ngoài, nhất là publisher joystick. Controller và Safety kiểm tra timestamp nguồn và thời điểm nhận trên cùng đồng hồ ROS của instance. Driver chạy watchdog độc lập theo thời gian đơn điệu kể từ lệnh hợp lệ gần nhất. Tần số, timeout và giới hạn điều khiển là tham số theo platform, được chốt từ kết quả thử trên thiết bị.

## 5. Điều phối mission và điều kiện điều khiển

Mission Manager giữ tối đa một session đang chạy trong mỗi namespace. Các mode của MVP là `IDLE`, `TEACH`, `SAVING` và `REPEAT`. Recorder báo `RECORDING`, `SAVED` hoặc `FAILED`. Localizer báo `INITIALIZING`, `VALID` hoặc `LOST` cùng timestamp ảnh quan sát. Selector báo `TRACKING` hoặc `REACHED`. Kết quả cuối được trả qua action hoặc trạng thái recorder.

| Endpoint | Interface và hành vi |
|---|---|
| `teach/start` | `StartTeach.srv` nhận `map_id` và `map_version`. Nếu instance hỗ trợ Teach, đang `IDLE` và đích hợp lệ, cấp `session_id` và chuyển `TEACH`. Response trả `accepted`, `session_id` và `reason`. `mapping/status` báo `RECORDING` khi recorder sẵn sàng. |
| `teach/stop` | `StopTeach.srv` nhận `session_id`. Khi hợp lệ, chuyển `SAVING` để đóng teleop và hoàn tất snapshot. Response trả `accepted` và `reason`. `mapping/status` báo `SAVED` hoặc `FAILED` rồi Mission về `IDLE`. |
| `repeat/navigate` | `NavigateRoute.action` nhận `map_id`, `map_version` và `target_node_id`. Validate snapshot và goal, cấp session, reset context rồi chuyển `REPEAT`. Feedback chứa `session_id`, node hiện tại và confidence. Result chứa `session_id`, node cuối và lý do kết thúc. Selector xác nhận goal khi node đích và confidence đạt ngưỡng trong số quan sát mới liên tiếp được cấu hình. |
| `mission/stop` | `std_srvs/srv/Trigger` yêu cầu ngừng nguồn lệnh ngay và về `IDLE`. Khi đang Teach, hủy snapshot còn trong staging. Nếu snapshot đã được công bố trong lúc dừng, giữ snapshot đã lưu và báo trạng thái thực tế. Action cancel áp dụng cùng đường dừng cho Repeat và trả kết quả canceled. |

- Trong Teach, Safety chỉ chuyển lệnh teleop còn hạn thuộc session hiện tại sau khi recorder báo `RECORDING`. Trong Repeat, Safety chỉ chuyển lệnh navigation còn hạn thuộc session hiện tại khi định vị hợp lệ, còn mới và khớp map đang chạy. Cả hai chế độ đều yêu cầu `platform/status` còn mới và `ready = true`.
- Khi đổi mode hoặc session, xóa waypoint/context/lệnh cũ. Chỉ dùng quan sát và input điều khiển có timestamp kể từ lúc mode của session hiện tại bắt đầu. Nếu mất định vị, dữ liệu hết hạn, platform lỗi hoặc heartbeat ngừng, Safety xuất lệnh 0. Mission kết thúc Repeat khi lỗi kéo dài quá timeout cấu hình. Driver tự dừng nếu ngừng nhận lệnh. `SAVING` và `IDLE` luôn khóa chuyển động.
- Khi chạy live trên robot thật, kiểm tra stop, cancel và watchdog trước lượt bám tuyến có giám sát. Mở rộng obstacle avoidance, pause/resume và recovery sau khi luồng MVP qua kiểm thử.

## 6. Package, cấu hình và launch

| Package dự kiến | Phạm vi |
|---|---|
| `vtr_interfaces`, `vtr_bringup` | Định nghĩa ROS interface, launch theo vai trò, cấu hình chung và profile |
| `vtr_mapping`, `vtr_mission` | Map recorder, validation, resolver, exporter và quản lý session |
| `vtr_localization`, `vtr_navigation` | Localizer, VPR/filter, Subgoal Selector và Local Planner |
| `vtr_teleop`, `vtr_control`, `vtr_safety` | Input điều khiển tay, bám waypoint, phân quyền lệnh và kiểm tra timeout |
| `vtr_platform_flatbot`, `vtr_platform_jetbot` | Camera adapter, driver và cấu hình thiết bị riêng |

Mỗi package platform sở hữu cấu hình thiết bị. Với Teach, `platform:=<tên>` nạp `launch/teach_camera.launch.py` và cấu hình `config/teach.yaml` nếu có từ `vtr_platform_<tên>`. Dùng `platform:=external` và `camera_topic` để kết nối camera ROS 2 đã chạy. Mission và Recorder dùng chung `map_root`. Profile Navigate dự kiến cung cấp thêm base frame, driver, controller, giới hạn và timeout.

Flatbot hỗ trợ `teleop:=true` qua `teach_drive.launch.py`. Gamepad là nguồn Joy mặc định. Với `joy_source:=keyboard`, chạy thêm `keyboard_joy_node` ở terminal riêng. `teach_teleop_node` đọc Joy, kiểm tra trạng thái phiên và publish `cmd_vel`. Flatbot driver chuyển lệnh qua HTTP loopback tới agent, rồi agent gửi lệnh qua USB CDC tới Pico. Sơ đồ topic tách `cmd_vel/teleop` và Safety là hợp đồng đích khi bổ sung Navigate.

Ví dụ launch:

```bash
ros2 launch vtr_bringup teach.launch.py platform:=flatbot namespace:=robot_01
ros2 launch vtr_bringup teach.launch.py platform:=external namespace:=robot_03 camera_topic:=front_camera/image_raw
ros2 launch vtr_bringup repeat.launch.py platform:=jetbot namespace:=robot_02
```

`repeat.launch.py` là giao diện dự kiến. Xem [hướng dẫn chạy Teach](../README.md) để build và ghi tuyến.

`localization.launch.py` khởi động khung Localizer với snapshot Teach theo `map_id` và `map_version`. Nếu để trống `map_id`, node chờ `mission/state` ở mode `REPEAT`. Bayesian filter chạy khi `observation_distances()` cung cấp một khoảng cách L2 embedding cho mỗi node của snapshot. Khi hàm còn để `pass`, dữ liệu belief rỗng và ảnh mới chỉ đưa estimate về `INITIALIZING`.

Bước dự đoán dùng cửa sổ của PlaceNav. Từ node `j`, xác suất được chia đều cho các node hợp lệ từ `j + motion_w_l` đến `j + motion_w_u`. Mặc định là lùi tối đa 1 node và tiến tối đa 2 node mỗi lần cập nhật. [PlaceNav, phương trình 1](https://arxiv.org/html/2309.17260v4#S3.SS3)

Bước đo lường dùng `exp(-λ₁ × dᵢ)` với khoảng cách embedding `dᵢ`. Filter tính `λ₁ = log(measurement_delta) / (q97.5 - q2.5)` từ quan sát đầu tiên có đủ độ phân tán, với `measurement_delta` mặc định là `5.0`. Quan sát đó cũng khởi tạo belief trên toàn tuyến. Các quan sát tiếp theo giữ nguyên λ₁ trong cùng phiên, rồi nhân likelihood với belief dự đoán và chuẩn hóa. [PlaceNav, phương trình 2](https://arxiv.org/html/2309.17260v4#S3.SS3)

## 7. Thứ tự triển khai và tiêu chí đạt

| Mốc | Làm gì | Đạt khi |
|---|---|---|
| 1. ROS 2 Teach | Viết adapter OAK-D và Map Recorder. Kiểm tra capture và lưu bản đồ trước khi nối điều khiển tay vào Mission/Safety. | Orin publish ảnh và tạo snapshot hợp lệ từ một tuyến ngắn. |
| 2. Navigate offline | Export map sang format Patrol JetBot, chép sang Nano và chạy `--query` trên ảnh IMX219 độc lập. Sau khi định vị ổn, replay thêm subgoal và GNM trên chuỗi ảnh liên tiếp. Song song thử ROS 2 publisher/subscriber trên Nano và kiểm tra camera cùng runtime inference. | Node ước lượng khớp các mốc đầu, giữa, cuối đã đánh dấu. Ghi được tỷ lệ nhận đúng, độ trễ và RAM. |
| 3. Navigate qua ROS 2 | Nối Localizer, Selector, Planner và Controller theo topic. Kiểm tra timestamp, frame, session và scale waypoint. | Topic đúng namespace. Waypoint đúng frame, đơn vị và hướng tại các mốc kiểm tra. Lệnh cũ bị loại khi đổi phiên. |
| 4. Chạy thật | Nối Safety và driver. Thử mất camera, mất định vị, lệnh quá hạn, cancel và watchdog, rồi chạy tuyến có giám sát. | Robot dừng đúng khi mất điều kiện chạy và kết thúc ở mốc goal đã đánh dấu. Hai namespace không nhận nhầm lệnh. |
| 5. Thay nền tảng | Thử Teach hoặc Navigate với profile khác hay simulator. Với robot thật, đánh giá lại FOV, góc lắp và giới hạn động học. | Thay profile và adapter, dùng lại các package Core và hợp đồng map/ROS 2. Có kết quả đánh giá route trên cặp robot mới. |
