# Visual Teach & Repeat — ROS 2 Architecture
**Scope:** Robot-agnostic visual navigation framework  

## 1. Design objectives

Xây dựng một framework Visual Teach & Repeat dùng ROS 2.

- **Teach:** Người dùng điều khiển robot, ghi lại ảnh theo tuyến đường và xây dựng topological map.
- **Repeat:** Robot sử dụng camera, định vị trên map, chọn subgoal, dự đoán waypoint và tự điều hướng.
- Thay thế độc lập các thuật toán VPR, Localization và Local Planning để phục vụ nghiên cứu.
- Tái sử dụng Navigation Core khi chuyển sang một robot khác hoặc chạy trong simulator.
- Có thể triển khai nhiều instance độc lập, không trộn lẫn các topic điều khiển.

**Design principle:** Core không import thư viện JetBot và không biết chi tiết PWM, GPIO, motor driver hay simulator đang được sử dụng. Mỗi nền tảng cung cấp motion controller, actuator driver và sensor adapter tương thích với interface ROS 2.

Phạm vi ban đầu là robot di động mặt đất có thể bám waypoint 2D. Tính modular không đồng nghĩa với việc GNM hoặc visual map tự động tổng quát sang mọi hình thái robot; cần kiểm chứng mô hình động học và điều kiện cảm biến mới.

## 2. High-level architecture

```mermaid
flowchart TB
    subgraph INPUT["Input Interfaces"]
        SENSOR["Camera / optional sensors"]
        USER["Joystick / UI / CLI"]
    end

    subgraph CORE["Shared Visual Teach & Repeat Core — robot-agnostic"]
        MAP["Teach & Topological Mapping"]
        LOC["Localization"]
        NAV["Subgoal Selection & Local Planning"]
        MISSION["Mission Management"]
        EVAL["Evaluation & Diagnostics"]
        LOC --> NAV
        MAP --> LOC
        MAP --> NAV
        MISSION -.-> MAP
        MISSION -.-> LOC
        MISSION -.-> NAV
        LOC -.-> EVAL
    end

    INTERFACE(["Normalized waypoint interface"])

    subgraph CONTROL["Robot Platform Layer"]
        TRACK["Motion Controller"]
        SAFETY["Safety / Command Arbitration"]
        DRIVER["Robot Driver"]
        TRACK --> SAFETY --> DRIVER
    end

    subgraph ROBOTS["Replaceable Platforms — examples"]
        JET["JetBot"]
        TURTLE["TurtleBot / Differential Drive"]
        SIM["Simulator"]
        OTHER["Other compatible mobile robots"]
    end

    SENSOR --> MAP
    SENSOR --> LOC
    SENSOR --> NAV
    USER --> MISSION
    USER --> SAFETY
    NAV --> INTERFACE --> TRACK
    MISSION --> SAFETY
    DRIVER --> JET
    DRIVER --> TURTLE
    DRIVER --> SIM
    DRIVER --> OTHER

    classDef core fill:#e7efff,stroke:#4569a1,color:#142746
    classDef control fill:#fff0da,stroke:#ad8041,color:#463114
    classDef robot fill:#edf3ef,stroke:#648873,color:#233c2d
    class MAP,LOC,NAV,MISSION,EVAL core
    class TRACK,SAFETY,DRIVER control
    class JET,TURTLE,SIM,OTHER robot
```

Các nhánh robot ở cuối là phương án triển khai thay thế hoặc các instance riêng; không có nghĩa là một lệnh điều khiển sẽ được gửi đồng thời tới tất cả robot.

### Separation of concerns

| Layer | Thành phần | Khi đổi robot |
|---|---|---|
| Input | Camera adapter, joystick, optional LiDAR | Thay driver/cấu hình nếu cảm biến khác |
| Teach & Map | Map Recorder, Map Store | Tái sử dụng logic; kiểm tra lại map/camera profile |
| Localization | VPR, belief estimator, failure detector | Tái sử dụng interface và thuật toán; đánh giá lại độ chính xác |
| Navigation | Subgoal Selector, Local Planner | Tái sử dụng pipeline; đổi model adapter nếu cần |
| Mission & Evaluation | Mission Manager, Diagnostics, Recorder | Tái sử dụng |
| Robot Platform | Motion Controller, Safety config, Robot Driver | Thay controller/driver hoặc điều chỉnh profile |

JetBot-specific code chỉ nằm trong **Robot Platform** (và adapter thiết bị riêng nếu camera khác), không nằm trong Navigation Core.

## 3. ROS 2 computational graph — Nodes & Topics

### 3.1. Quy ước biểu diễn

- Hình chữ nhật: ROS 2 **Node**.
- Hình bo tròn: ROS 2 **Topic**.
- Hình trụ: map storage, không phải node/topic.
- Mũi tên: publisher → topic → subscriber.
- Nét đứt đọc/ghi map hoặc control interface được chú thích riêng.

Tên topic trên sơ đồ là **relative names**. Khi launch trong namespace `/robot_01`, `camera/image_raw` trở thành `/robot_01/camera/image_raw`. Không hardcode absolute topic names trong shared core.

### 3.2. Teach phase — ROS graph

```mermaid
flowchart LR
    CAM["camera_node"]:::node --> IMG(["camera/image_raw"]):::topic --> REC["map_recorder_node"]:::node
    REC -.->|"write map"| MAP[("Topological Map")]:::storage

    JOY["joystick_driver_node"]:::node --> JT(["joy"]):::topic --> TELE["teleop_node"]:::node
    TELE --> MAN(["cmd_vel/teleop"]):::topic --> SAFE["safety_node"]:::platform
    MISSION["mission_manager_node"]:::node --> STATE(["mission/state"]):::topic
    STATE --> REC
    STATE --> SAFE
    REC --> RS(["mapping/status"]):::topic --> MISSION
    SAFE --> CMD(["cmd_vel"]):::topic --> DRIVER["robot_driver_node"]:::platform
    DRIVER --> STATUS(["platform/status"]):::topic --> MISSION

    classDef node fill:#e8efff,stroke:#4f6fa6,color:#142b4c
    classDef topic fill:#e7f4ed,stroke:#518469,color:#203c2b
    classDef platform fill:#fff0db,stroke:#b28a46,color:#493414
    classDef storage fill:#f1f2f5,stroke:#727985,color:#252e38
```

1. Mission Manager chuyển trạng thái sang TEACH, gắn session ID và route ID.
2. Camera publish ảnh; Map Recorder nhận ảnh và ghi theo chính sách sampling.
3. Joystick Driver publish input, Teleop chuyển thành velocity command.
4. Safety chỉ forward lệnh hợp lệ của Teleop trong TEACH.
5. Robot Driver chuyển lệnh chuẩn thành actuation của robot được chọn.
6. Khi kết thúc, Recorder validate map và báo trạng thái để Mission Manager hoàn tất.

### 3.3. Repeat phase — Shared Navigation Core

```mermaid
flowchart TB
    CAM["camera_node"]:::node
    IMG(["camera/image_raw"]):::topic
    CAM --> IMG

    subgraph NAV["Navigation Core — shared"]
        LOC["localizer_node"]:::node
        EST(["localization/estimate"]):::topic
        BEL(["localization/belief"]):::topic
        SELECT["subgoal_selector_node"]:::node
        SUB(["navigation/subgoal"]):::topic
        PLAN["local_planner_node"]:::node
        LOC --> EST --> SELECT
        LOC --> BEL
        SELECT --> SUB --> PLAN
    end

    MAP[("Topological Map")]:::storage
    IMG --> LOC
    IMG --> PLAN
    MAP -.->|"reference images / VPR cache"| LOC
    MAP -.->|"ordered route & references"| SELECT
    MAP -.->|"subgoal image"| PLAN

    MS["mission_manager_node"]:::node
    STATE(["mission/state"]):::topic
    MS --> STATE
    STATE --> LOC
    STATE --> SELECT
    STATE --> PLAN
    EST --> MS
    SELECT --> GS(["navigation/goal_status"]):::topic --> MS

    PLAN --> WP(["navigation/waypoints"]):::topic
    WP --> CTRL["motion_controller_node"]:::platform
    DIAG["diagnostics_node / evaluation subscriber"]:::node
    BEL --> DIAG
    WP --> DIAG

    classDef node fill:#e8efff,stroke:#4f6fa6,color:#142b4c
    classDef topic fill:#e7f4ed,stroke:#518469,color:#203c2b
    classDef platform fill:#fff0db,stroke:#b28a46,color:#493414
    classDef storage fill:#f1f2f5,stroke:#727985,color:#252e38
```

**Data flow:** Localizer cập nhật phân phối xác suất và ước lượng current node; Subgoal Selector chọn node đích ngắn hạn; Local Planner dùng context ảnh hiện tại và ảnh subgoal để sinh waypoint; motion controller tiêu thụ waypoint qua topic cố định.

Localizer, Selector và Planner không gửi bất kỳ lệnh PWM hoặc lệnh motor nào. Subgoal chứa reference/ID của ảnh; Planner đọc ảnh từ cùng map store (hoặc resolver tương ứng nếu chạy phân tán).

### 3.4. Repeat phase — Motion & actuation ROS graph

```mermaid
flowchart TB
    WP(["navigation/waypoints"]):::topic --> CTRL["motion_controller_node"]:::platform
    CTRL --> NAVCMD(["cmd_vel/navigation"]):::topic --> SAFE["safety_node"]:::platform

    TELE["teleop_node"]:::node --> TELCMD(["cmd_vel/teleop"]):::topic --> SAFE
    MISSION["mission_manager_node"]:::node --> STATE(["mission/state"]):::topic
    STATE --> SAFE
    STATE --> CTRL
    EST(["localization/estimate"]):::topic --> SAFE

    SAFE --> CMD(["cmd_vel"]):::topic --> DRIVER["robot_driver_node"]:::platform
    DRIVER --> ACT["Physical / simulated robot"]:::platform
    DRIVER --> PS(["platform/status"]):::topic --> MISSION
    SCAN(["scan — optional"]):::topic -.-> SAFE

    classDef node fill:#e8efff,stroke:#4f6fa6,color:#142b4c
    classDef topic fill:#e7f4ed,stroke:#518469,color:#203c2b
    classDef platform fill:#fff0db,stroke:#b28a46,color:#493414
```

Baseline dùng motion controller kiểu differential drive. Có thể thay controller theo động học của nền tảng và thay adapter driver mà không sửa các node trong Navigation Core.

Safety chọn nguồn lệnh theo mission (chỉ sử dụng localization validity để chặn navigation trong REPEAT, không yêu cầu định vị trong TEACH), kiểm tra độ mới của command và các giới hạn platform. Robot Driver có watchdog độc lập. Không để bất kỳ publisher khác gửi lệnh bình thường trực tiếp tới `cmd_vel`. Nếu robot cần cơ chế actuation khác Twist, bổ sung adapter hoặc controller tương ứng mà không thay waypoint contract.

### 3.5. Mission control interfaces — Services & Actions

```mermaid
flowchart LR
    USER["User interface / CLI"] -->|"Service: teach/start and teach/stop"| MISSION["mission_manager_node"]
    USER -->|"Action: repeat/navigate"| MISSION
    USER -->|"Service: mission/stop"| MISSION
    MISSION --> STATE(["mission/state"])
    STATE --> REC["map_recorder_node"]
    STATE --> NAV["Navigation nodes"]
    STATE --> SAFE["safety_node"]
    MISSION -.->|"Service: localization/reset"| LOC["localizer_node"]
    STATUS(["mapping/status; navigation/goal_status;<br/>localization/estimate; platform/status"]) --> MISSION
```

Action/Service arrows là request interface, không phải ROS topic. Các node trả response hoặc status theo contract; Action hỗ trợ feedback/result/cancel. Các topics trạng thái được rút gọn thành một khối trong sơ đồ này; topic thực tế vẫn riêng biệt như các bảng bên dưới.

## 4. ROS 2 node specification

| Node | Layer | Trách nhiệm | Scope |
|---|---|---|---|
| `camera_node` | Input | Đọc camera, chuẩn hóa output, timestamp | MVP |
| `joystick_driver_node` | Input | Đọc joystick, publish Joy | MVP Teach |
| `teleop_node` | Input | Mapping joystick → TwistStamped | MVP Teach |
| `map_recorder_node` | Mapping | Ghi ảnh, tạo ordered topological map | MVP Teach |
| `localizer_node` | Core | VPR + belief estimation → location | MVP Repeat |
| `subgoal_selector_node` | Core | Chọn node mục tiêu ngắn hạn và báo goal candidate | MVP Repeat |
| `local_planner_node` | Core | GNM hoặc model khác → normalized waypoint sequence | MVP Repeat |
| `motion_controller_node` | Platform | Bám waypoint theo động học robot | MVP |
| `safety_node` | Shared logic + platform config | Arbitration, command validation, watchdog | MVP |
| `robot_driver_node` | Platform | Chuyển lệnh sang actuation, dừng khi timeout | MVP |
| `mission_manager_node` | Core | Quản lý Teach, Repeat, Stop, Goal, Cancel | MVP |
| `diagnostics_node` | Evaluation | Thu thập status, rate, latency | Evaluation |
| `recovery_node` | Research | Failure detection / relocalization policy | Optional |
| `lidar_node` | Input | Publish dữ liệu scan | Optional |

Mỗi node chỉ đảm nhiệm trách nhiệm logic độc lập; có thể gộp nhiều module vào cùng process hoặc package nếu tài nguyên hạn chế. `diagnostics_node` nhận status từ các node; việc lưu bag có thể dùng rosbag2 khi cần thay vì phát triển một package recording riêng.

## 5. ROS 2 communication contracts

### 5.1. Topic registry

Tên dưới đây tương đối với namespace của robot.

| Topic | ROS message | Publisher | Subscribers |
|---|---|---|---|
| `camera/image_raw` | sensor_msgs/msg/Image | camera_node | map_recorder_node, localizer_node, local_planner_node |
| `joy` | sensor_msgs/msg/Joy | joystick_driver_node | teleop_node |
| `cmd_vel/teleop` | geometry_msgs/msg/TwistStamped | teleop_node | safety_node |
| `mapping/status` | vtr_interfaces/msg/MappingStatus | map_recorder_node | mission_manager_node |
| `localization/belief` | vtr_interfaces/msg/LocalizationBelief | localizer_node | diagnostics_node, optional recovery_node |
| `localization/estimate` | vtr_interfaces/msg/LocalizationEstimate | localizer_node | subgoal_selector_node, mission_manager_node, safety_node |
| `navigation/subgoal` | vtr_interfaces/msg/Subgoal | subgoal_selector_node | local_planner_node |
| `navigation/goal_status` | vtr_interfaces/msg/GoalStatus | subgoal_selector_node | mission_manager_node |
| `navigation/waypoints` | vtr_interfaces/msg/WaypointSequence | local_planner_node | motion_controller_node, diagnostics_node |
| `cmd_vel/navigation` | geometry_msgs/msg/TwistStamped | motion_controller_node | safety_node |
| `mission/state` | vtr_interfaces/msg/MissionState | mission_manager_node | map_recorder_node, localizer_node, subgoal_selector_node, local_planner_node, motion_controller_node, safety_node |
| `cmd_vel` | geometry_msgs/msg/Twist | safety_node | robot_driver_node |
| `platform/status` | vtr_interfaces/msg/PlatformStatus | robot_driver_node | mission_manager_node, diagnostics_node |
| `diagnostics` | diagnostic_msgs/msg/DiagnosticArray | Diagnostic sources | diagnostics_node / monitor |
| `scan` | sensor_msgs/msg/LaserScan | lidar_node | Optional safety/obstacle module |

`vtr_interfaces` là package custom dự kiến, chưa phải interface đã hiện thực.

### 5.2. Services & Actions

| Name | Interface đề xuất | Server | Purpose |
|---|---|---|---|
| `teach/start` | vtr_interfaces/srv/StartTeach | Mission Manager | Bắt đầu thu map và cấp session ID |
| `teach/stop` | vtr_interfaces/srv/StopTeach | Mission Manager | Kết thúc Teach; xác nhận khi map được ghi thành công |
| `repeat/navigate` | vtr_interfaces/action/NavigateRoute | Mission Manager | Nhận map, goal; báo feedback/result; hỗ trợ cancel |
| `mission/stop` | std_srvs/srv/Trigger | Mission Manager | Yêu cầu dừng mission |
| `localization/reset` | std_srvs/srv/Trigger | Localizer | Reset belief; không tự kích hoạt lệnh di chuyển |

Việc dừng an toàn không được phụ thuộc duy nhất vào thời gian phản hồi của service.

### 5.3. Custom message fields

| Message | Các trường quan trọng |
|---|---|
| MappingStatus | header, session_id, map_id, map_version, status, node_count |
| LocalizationBelief | header, session_id, map_id, map_version, node_ids[], probabilities[] |
| LocalizationEstimate | header, session_id, map_id, map_version, current_node_id, confidence, status |
| Subgoal | header, session_id, map_id, map_version, node_id, image_reference |
| GoalStatus | header, session_id, target_node_id, status, evidence |
| WaypointSequence | header, session_id, subgoal_node_id, points[], valid |
| MissionState | header, session_id, mode, active_map_id, map_version, target_node_id, status |
| PlatformStatus | header, ready, error_state |

**Waypoint contract:**

- `header.frame_id` chỉ frame tương đối robot của sequence (baseline: base frame tại thời điểm inference).
- Waypoints là các điểm theo thứ tự `(x, y)` với đơn vị mét, hướng trục và timestamp thống nhất.
- GNM adapter chịu trách nhiệm chuyển output chuẩn hóa của model sang contract; kiểm chứng scale theo model/training setup. Controller không được tự giả định pixel hay giá trị chuẩn hóa là mét.
- Khi đổi sang ViNT/NoMaD, giữ contract này hoặc cung cấp adapter tương thích.
- Controller loại dữ liệu quá hạn, sai frame hoặc session không hợp lệ. Cần reset các buffer lệnh khi chuyển mode; Safety chỉ bật lại khi nhận input mới hợp lệ. Velocity command có timestamp nội bộ và driver có timeout riêng.
- Raw confidence của Localizer không mặc định là xác suất định vị đúng; cần xác định cách tính và đánh giá calibration.

### 5.4. QoS & execution assumptions

Camera: queue ngắn, ưu tiên frame mới. Topic control: freshness/timeout được kiểm tra, tránh xử lý lệnh tồn đọng. Mission state: có heartbeat và giữ trạng thái hiện tại phù hợp cho subscriber tham gia muộn, nhưng trạng thái quá hạn không được cho phép chuyển động.

QoS cụ thể, frequency và timeout là tham số cần kiểm thử trên ROS 2 distribution, middleware và phần cứng thực tế. Không mặc định mọi subscriber dùng cùng một cấu hình QoS.

## 6. Replaceable robot platform

### 6.1. Robot-specific adapters

```mermaid
flowchart LR
    CORE["Common Navigation Core"] --> WP(["navigation/waypoints"])
    WP --> C["Motion controller selected by profile"]
    C --> V(["cmd_vel/navigation"])
    V --> S["Shared Safety + limits"]
    S --> CMD(["cmd_vel"])
    CMD --> D["Robot driver selected by profile"]
    D --> R["JetBot OR TurtleBot OR Simulator"]
```

| Component | JetBot (initial) | Differential-drive robot khác | Simulator |
|---|---|---|---|
| Camera | JetBot camera adapter | Camera driver tương thích ROS image | Simulated camera |
| Motion controller | Differential-drive waypoint tracker | Có thể dùng lại tracker và hiệu chỉnh | Tracker theo mô hình robot giả lập |
| Velocity limits | JetBot profile | Platform profile riêng | Simulated limits |
| Robot Driver | Twist → JetBot motor commands | Twist → base driver / firmware | Twist → simulator actuation |
| Navigation Core | Shared | Shared | Shared |

Với robot cùng loại động học, có thể tái sử dụng ngay cả motion controller. Với robot Ackermann, holonomic hoặc dạng chân, có thể cần controller/actuator contract khác, kiểm tra tính khả thi của waypoint, hoặc phải thay local model. Không cam kết robot mới theo được mọi waypoint chỉ nhờ đổi driver.

### 6.2. Example platform profiles

```text
config/
├── common/
│   ├── mapping.yaml
│   ├── localization.yaml
│   ├── navigation.yaml
│   └── mission.yaml
└── platforms/
    ├── jetbot.yaml
    ├── differential_drive.yaml
    └── simulator.yaml
```

Mỗi profile định nghĩa robot type, controller plugin, driver package, sensor remapping, base frame, camera calibration/mount, giới hạn vận tốc/gia tốc và timeout đã kiểm thử. Không hardcode duty cycle, wheelbase hoặc motor driver trong VPR/Local Planner.

### 6.3. Multiple robot instances

```mermaid
flowchart TB
    CORE["Same reusable vtr_core packages and contracts"]
    CORE --> A
    CORE --> B
    subgraph A["Namespace: /robot_01"]
        A1["localizer / planner"] --> A2(["/robot_01/navigation/waypoints"]) --> A3["JetBot controller & driver"]
        A3 --> A4["JetBot"]
    end
    subgraph B["Namespace: /robot_02"]
        B1["localizer / planner"] --> B2(["/robot_02/navigation/waypoints"]) --> B3["Second platform controller & driver"]
        B3 --> B4["Robot 2 / simulator"]
    end
```

Mỗi instance có topic, mission state và localization belief độc lập. Cần remap driver có topic tuyệt đối, cấu hình frame IDs riêng nếu dùng TF và kiểm soát truy cập mạng/command phù hợp khi đưa lên robot thật.

Đây là kiến trúc tái sử dụng cho nhiều robot hoặc nhiều instance; chưa bao gồm multi-robot cooperation, shared task allocation hay collision avoidance giữa robot.

## 7. Data & mission management

### 7.1. Topological map

```text
maps/
└── route_001/
    ├── metadata.yaml
    ├── nodes.csv
    ├── images/
    │   ├── 000000.jpg
    │   ├── 000001.jpg
    │   └── ...
    └── embeddings.npy  # optional VPR cache
```

Map MVP là ordered route, chưa yêu cầu SLAM hoặc graph đa nhánh. Node entry lưu ID, image reference, order và capture timestamp. Metadata lưu map ID/version, camera profile, capture platform, preprocessing, sampling policy và model/cache version.

Core nodes đọc cùng map snapshot đã validate. Có thể dùng local shared storage ở MVP; sau này tách `map_server_node` khi cần distributed map access hoặc cập nhật graph trực tuyến.

**Cross-platform map reuse** là khả năng cần đánh giá, không mặc định. Camera thay đổi vị trí, góc nhìn, FOV hoặc exposure có thể gây appearance/domain shift. Cần log platform và calibration để biết khi nào phải teach lại hoặc dùng phương pháp adaptation.

### 7.2. Mission state machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> TEACH: Start teach
    TEACH --> IDLE: Map successfully saved
    IDLE --> REPEAT: Valid map and goal
    REPEAT --> PAUSED: Pause
    PAUSED --> REPEAT: Resume
    REPEAT --> SUCCEEDED: Goal confirmed
    REPEAT --> RECOVERY: Localization failure (optional)
    RECOVERY --> REPEAT: Localization restored
    RECOVERY --> FAILED: Recovery timeout
    REPEAT --> FAILED: Unrecoverable error
    TEACH --> FAILED: Recording error
    SUCCEEDED --> IDLE: Reset
    FAILED --> IDLE: Reset
    TEACH --> IDLE: Cancel
    REPEAT --> IDLE: Cancel
    PAUSED --> IDLE: Cancel
    RECOVERY --> IDLE: Cancel
```

MVP dừng khi mất định vị, dữ liệu hết hạn hoặc robot không ready; không tự động di chuyển để recovery. Goal Reached cần bằng chứng đủ ổn định, không chỉ một lần argmax belief ở node cuối. Mode chuyển đổi phải vô hiệu hóa nguồn command cũ.

## 8. Research extensibility

```mermaid
flowchart TD
    IMAGE(["camera/image_raw"]) --> VPR
    MAP[("Topological Map")] --> VPR
    subgraph L["localizer_node — interchangeable algorithms"]
        VPR["VPR interface: CosPlace / alternative encoder"] -->|"Per-node observation scores"| FILTER["Belief estimator: Bayes / alternative filter"]
        FILTER --> EX["Estimate + uncertainty"]
        FILTER --> DET["Failure detection module"]
    end
    EX --> EST(["localization/estimate"])
    FILTER --> BEL(["localization/belief"])
    DET --> REC["Recovery policy — optional"]
    REC -.->|"Reset / broaden hypotheses"| FILTER
```

VPR và Bayesian Filter là module nội bộ của Localizer, không bắt buộc tách thành hai ROS 2 processes. Tương tự, mỗi model Local Planner có adapter riêng bên trong `local_planner_node`.

| Research direction | Thay đổi bên trong | Interface giữ nguyên |
|---|---|---|
| Localization Failure & Recovery | Belief estimator, detector, recovery policy | estimate, belief, mission status |
| Perceptual Aliasing | VPR, temporal consistency, multi-hypothesis tracking | observation scoring, estimate, belief |
| Appearance-based Domain Shift | Encoder, preprocessing, adaptation | camera input, observation scoring |
| Local Planning | GNM / ViNT / NoMaD adapter | subgoal, waypoint sequence |
| Cross-platform navigation | Controller, platform profile, đánh giá sensor shift | waypoint sequence và shared core |
| Obstacle avoidance | LiDAR, obstacle module, safety integration | safe command / mission status |

## 9. Proposed workspace structure

```text
vtr_ws/
└── src/
    ├── vtr_interfaces/          # shared msg, srv, action
    ├── vtr_bringup/             # launch, common configs, platform profiles
    ├── vtr_mapping/             # map recorder, storage & map resolver
    ├── vtr_localization/        # VPR, filter, localizer
    ├── vtr_navigation/          # subgoal selector, local planner, model adapters
    ├── vtr_mission/             # mission manager
    ├── vtr_control/             # controller interfaces, reusable trackers
    ├── vtr_safety/              # shared command arbitration and watchdog
    ├── vtr_teleop/              # joystick-to-command mapping
    ├── vtr_evaluation/          # diagnostics, replay, metrics
    ├── vtr_platform_jetbot/      # JetBot driver + platform-specific adapters
    ├── vtr_platform_diffdrive/   # other compatible robot adapters (future)
    └── vtr_platform_sim/         # simulator adapters (future)
```

`vtr_*` packages không được import `vtr_platform_jetbot`, ngoại trừ bringup khi chọn implementation. Platform package phụ thuộc interface chung. Runtime parameter `platform` chọn cấu hình và backend ở launch time.

**Proposed launch entry points** (chưa được hiện thực):

```bash
ros2 launch vtr_bringup teach.launch.py platform:=jetbot namespace:=robot_01
ros2 launch vtr_bringup repeat.launch.py platform:=jetbot namespace:=robot_01
ros2 launch vtr_bringup repeat.launch.py platform:=sim namespace:=robot_02
```

Inspect khi hệ thống chạy:

```bash
ros2 node list
ros2 topic list
ros2 topic info /robot_01/navigation/waypoints -v
ros2 topic echo /robot_01/localization/estimate
rqt_graph
```

Sơ đồ trong tài liệu là intended graph. Khi triển khai, dùng rqt_graph và ROS 2 CLI để kiểm tra graph thật, bao gồm namespace, publisher, subscriber và topic types.

## 10. Implementation roadmap

| Phase | Work items | Definition of Done |
|---|---|---|
| 0. Environment | Xác nhận ROS 2 distro, JetPack/Python/CUDA/TensorRT, camera và driver | ROS node mẫu và inference smoke test hoạt động trên target |
| 1. Interfaces & Platform | Tạo custom msg; camera, joystick, controller, safety, JetBot driver | Kết nối bằng shared contracts, điều khiển thủ công và timeout đúng |
| 2. Teach | Map Recorder + Mission Manager | Tạo, validate, load route thành công |
| 3. Offline Repeat | Port CosPlace, Bayes, subgoal, GNM | Replay data, kiểm tra belief, subgoal, normalized waypoint; không bật motor |
| 4. Online Repeat | Tích hợp controller, safety, mission và goal | Thử nghiệm route ở tốc độ kiểm soát, cancel/dừng đúng |
| 5. Platform test | Thêm adapter simulator hoặc robot thứ hai | Core packages không thay đổi, chỉ thay profile/adapter; topic contracts tương thích |
| 6. Evaluation | Diagnostics, rosbag2, experiment metrics | Replay được dữ liệu và đo localization failure, success rate, latency, RAM |
| 7. Research | Robust VPR, aliasing, recovery | So sánh với baseline trên cùng protocol |

### Acceptance checklist

- [ ] Core không import JetBot API, GPIO, PWM hoặc platform driver.
- [ ] Controller nhận waypoint contract thống nhất; driver nhận velocity command.
- [ ] ROS graph thật đúng publisher/topic/subscriber dự kiến.
- [ ] Safety và independent driver watchdog dừng khi mất lệnh.
- [ ] Map version, route ID và session ID nhất quán.
- [ ] Hai namespaces không nhận nhầm command của nhau.
- [ ] Thay platform adapter cho simulator hoặc robot thứ hai mà không đổi Core.
- [ ] Repeat cùng điều kiện Teach; tiếp tục thử lighting shift, đoạn giống nhau và khởi động sai prior trong khu vực kiểm soát.
- [ ] Có ground truth độc lập khi đo localization error và false goal reached.
- [ ] Đo memory, latency và inference rate trên nền tảng thật.

## 11. Open decisions & limitations

- Chưa đối chiếu với source code PlaceNav/JetBot hiện tại; tên package, topic, message và launch là thiết kế đề xuất.
- Jetson Nano 4GB/JetPack 4.5 cần một compatibility spike trước khi chốt ROS 2 distribution và inference stack.
- Không có odometry, SLAM, Nav2 và LiDAR trong MVP trừ khi có yêu cầu cụ thể. Không có cảm biến vật cản phù hợp thì chưa có obstacle avoidance đầy đủ.
- Robot-agnostic là mục tiêu ở **software architecture**, không phải bảo đảm khả năng generalization của mô hình, visual map hay động học robot.
- Control limits, watchdog và manual stop cần được kiểm thử trên từng nền tảng; chỉ chạy thử nghiệm có giám sát trong phạm vi an toàn.

