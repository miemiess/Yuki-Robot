# Yuki 阶段 2 · ROS 2 拓扑规划桥接

桥接层在 Python 3.11+ 上调用 Yuki `make_planner("auto", ...)` 和 Wait-vs-Detour 决策。它用同一份地图和车型参数生成节点路径，并通过可选的 ROS 2 Jazzy 节点传输。当前演示使用仓库的 [sample_fab 合成地图](../../configs/maps/sample_fab.json) 和 [Micron 占位车型](../../configs/robot_classes/micron_placeholder.json)。ROS 2 的导入延迟到节点启动，比赛规划器和纯 Python 测试可离线运行。

## 话题和 QoS

| 方向 | 话题 | ROS 2 类型 | QoS |
| --- | --- | --- | --- |
| 输入 | `/yuki/goal_pose` | `geometry_msgs/msg/PoseStamped` | Reliable、Volatile、Keep Last 1 |
| 输入 | `/yuki/blocked_edges` | `std_msgs/msg/String` | Reliable、Volatile、Keep Last 1 |
| 输出 | `/yuki/plan` | `nav_msgs/msg/Path` | Reliable、Transient Local、Keep Last 1 |
| 输出 | `/yuki/cmd_vel` | `geometry_msgs/msg/Twist` | Reliable、Volatile、Keep Last 1，收到输入时立即发布，另有 10 Hz 心跳 |
| 输出 | `/yuki/decision_status` | `std_msgs/msg/String` | Reliable、Transient Local、Keep Last 1 |

- **位姿和路径**使用 `map` 坐标系。坐标单位是米，`z=0`，四元数表示绕地图 `+Z` 轴的偏航。目标位置吸附到容差内唯一的最近节点，路径点沿下一段朝向，末点采用目标偏航。输入时间戳接受全零值，节点验证字段范围。路径和各路径点共用本次发布的 ROS 时钟时间戳，状态 JSON 包含同一 `header`。桥接以配置的 `start_node` 代表调用方提供的当前拓扑位置，`arrived_from` 可绑定入向巷道以检查首个转弯。节点运行期间该位置固定。
- **封边**采用一个权威发布者提供的全量快照，`String.data` 的格式为 `{"edges":[{"edge":["A2","A3"],"clearing_time_s":8}]}`。`edge` 是一对无向地图节点 ID。秒数表示从节点收到快照起的预计剩余封闭时间，`null` 表示未知。相同边及相同估计的重发不延长倒计时，冲突的重复项使整份快照无效。预计时间到期（或收到 `0`）时该边仍封闭，桥接以未知清障时间重新决策。实际解除通过下一份快照省略该边，`{"edges":[]}` 清除全部动态封边。地图静态限制继续生效。
- **决策**包含 `action`、`start_node`、`goal_node`、可立即采用的 `route`、`original_route`、算法与 ETA（秒，未知为 `null`）。`WAIT` 给出 `wait_s` 和 `hold_node`，并清空可采用路径。`SAFE_HOLD`、`NO_ROUTE`、`IDLE` 和 `INVALID_INPUT` 也发布空路径。`ARRIVED` 发布当前位置的单点路径。非法目标会清除目标，非法封边快照会暂停输出，直至收到合法快照。请用状态判断路径是否可供下游采用，并保持状态与路径时间戳对应。
- **速度**默认全零，单位为 m/s 和 rad/s。显式开启 `simulation_preview` 时，仅在 `CONTINUE` 或 `DETOUR` 可产生首段 `linear.x` 预览，取 `0.20 m/s`、车型上限与首段限速中的最小值。每个有效目标最多授权 3 秒预览，封边更新不会续期，非法输入会立即撤销。等待、无路线、到达和过期都输出零速。这里没有定位反馈、轨迹跟踪或避障控制。`/yuki/cmd_vel` 拒绝重映射，须保持为仿真专用话题，仿真接收方也应实现消息超时停车。严禁接入实体底盘、速度复用器或 ROS 跨域转发器。

## 启动与复现

需要已配置的 Ubuntu 24.04 / Jazzy 和系统 Python，运行依赖见 [package.xml](package.xml)。使用官方 Noble 签名源时，需要 `ros-jazzy-rclpy`、`ros-jazzy-nav-msgs`、`ros-jazzy-geometry-msgs`、`ros-jazzy-std-msgs`、`ros-jazzy-rmw-fastrtps-cpp` 及其依赖。节点使用 Fast DDS 的 [UDP 回环配置](loopback.xml) 将传输绑定到 `127.0.0.1`。从 1–101 选择一台仿真机上的专用 ROS 域，在每个参与终端设置相同环境。以下从检出根目录初始化，之后可切换到任意目录。请按安装情况调整 Jazzy 环境脚本的路径。

```bash
export YUKI_REPO="$PWD"
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$YUKI_REPO${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$YUKI_REPO/simulation/ros2_bridge/loopback.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY
export ROS_LOG_DIR="$(mktemp -d -t yuki-ros-logs.XXXXXXXX)"
python3 -m simulation.ros2_bridge.yuki_planner_node --ros-args -p arrived_from:=A1
```

安装入口使用 `ament_python` 和 `yuki_planner_node`。在具备 `colcon` 的环境中可以将包复制到仓库外构建，以避免在检出中生成元数据。继承上面的环境，尤其是包含 `planner/` 的检出根目录 `PYTHONPATH`。

```bash
stage="$(mktemp -d -t yuki-ros-build.XXXXXXXX)"
cp -R "$YUKI_REPO/simulation/ros2_bridge" "$stage/src"
cd "$stage"
colcon build --base-paths src --packages-select yuki_ros2_bridge
source install/local_setup.bash
ros2 run yuki_ros2_bridge yuki_planner_node --ros-args -p arrived_from:=A1
```

没有 `colcon` 的 Jazzy 环境也可使用系统 setuptools 来复现已验证的临时安装。从同样的初始环境执行以下命令。停止节点后可删除对应的临时构建和日志目录。

```bash
stage="$(mktemp -d -t yuki-ros-build.XXXXXXXX)"
cp -R "$YUKI_REPO/simulation/ros2_bridge" "$stage/src"
cd "$stage/src"
python3 setup.py build --build-base "$stage/build" install \
  --prefix "$stage/install" --install-data "$stage/install" \
  --install-lib "$stage/install/lib/python" --single-version-externally-managed \
  --record "$stage/install-files.txt" --no-compile
export AMENT_PREFIX_PATH="$stage/install${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export PYTHONPATH="$stage/install/lib/python:$PYTHONPATH"
cd "$stage"
ros2 pkg executables yuki_ros2_bridge
ros2 run yuki_ros2_bridge yuki_planner_node --ros-args -p arrived_from:=A1
```

安装仅注册桥接包，`planner` 由外部检出提供。`map_file` 和 `robots_file` 默认从已导入的 `planner` 所在检出定位。若数据放在别处，通过启动参数传入实际文件的绝对路径。相对路径不会依赖启动目录。

| 启动参数 | 默认值 | 含义 |
| --- | --- | --- |
| `map_file` | `configs/maps/sample_fab.json` | 检出中的地图，可覆盖 |
| `robots_file` | `configs/robot_classes/micron_placeholder.json` | 检出中的车型配置，可覆盖 |
| `robot_id` | `class_b` | 车型 ID |
| `start_node` | `A2` | 起点或当前地图节点 |
| `arrived_from` | 空 | 可选的上一节点 ID，示例设为 `A1` |
| `goal_snap_m` | `0.25` | 目标吸附距离上限，单位 m |
| `simulation_preview` | `false` | 专用仿真域内的限时速度预览 |

在其他使用同一域的终端观察和发送消息。若要逐步观察每个状态，等订阅端显示相应结果后再发送下一条。

```bash
ros2 topic echo /yuki/decision_status --no-daemon --qos-reliability reliable --qos-durability transient_local
ros2 topic echo /yuki/plan --no-daemon --qos-reliability reliable --qos-durability transient_local
ros2 topic echo /yuki/cmd_vel --no-daemon --qos-reliability reliable
```

```bash
ros2 topic pub --once /yuki/goal_pose geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 40.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}'
ros2 topic pub --once /yuki/blocked_edges std_msgs/msg/String \
  '{data: "{\"edges\":[{\"edge\":[\"A2\",\"A3\"],\"clearing_time_s\":8}]}"}'
ros2 topic pub --once /yuki/blocked_edges std_msgs/msg/String \
  '{data: "{\"edges\":[{\"edge\":[\"A2\",\"A3\"],\"clearing_time_s\":45}]}"}'
ros2 topic pub --once /yuki/blocked_edges std_msgs/msg/String '{data: "{\"edges\":[]}"}'
```

## Nav2 和产线适配边界

Yuki 负责巷道拓扑、车型通过约束和封边决策。Nav2 端可用自定义行为树节点或任务适配器，将匹配当前目标和封边状态的 `CONTINUE` / `DETOUR` 路径送入 `FollowPath`。常规 Nav2 树中的 `ComputePathToPose` 调用规划服务器，行为树须显式增加 Yuki 路径的输入及切换逻辑。遇到 `WAIT`、`SAFE_HOLD`、`NO_ROUTE`、无效输入或数据过期，适配器应撤销活动的跟踪请求并向调度器报告。`ARRIVED` 是固定起点和目标吸附到同一拓扑节点的结果，实际到站需要控制器或其他定位反馈确认。

产线对接由调度器发布经过确认的边快照，并将机器人当前位姿和来向经 TF 与地图匹配后提供给集成层。Nav2 的局部代价地图、控制器、进度检查和目标检查负责跟踪及局部避障，底盘链路应独立实现安全停机和看门狗。Yuki 输出是巷道中心节点折线。控制前须校验地图对齐、占据栅格、足迹、转弯、平滑和路径有效性。本桥接只交付本机仿真话题节点。Nav2 插件或行为树适配、动态定位、实体控制、联锁与产线验收均需后续集成验证。

## 实测

在 WSL 3.0.5.0 / WSL2 Ubuntu 24.04.5 LTS、内核 6.18.58.1、系统 CPython 3.12.3 上复用已有 Jazzy 软件包。Fast DDS 测试启用独立 ROS 域及 `127.0.0.1` UDP 传输白名单，由独立客户端发 PoseStamped 和封边 String，并订阅 Path、Twist、状态 String。节点进程退出码为 `0`。

| 输入或事件 | 状态 | 路径点 | `linear.x`（预览开启） |
| --- | --- | --- | --- |
| 目标 `G1` | `CONTINUE` | `A2 → A3 → A4 → G1` | `0.20 m/s` |
| 封 `A2–A3`，预计 8 s | `WAIT` | 空 | `0.00 m/s` |
| 同一边改为 45 s | `DETOUR` | `A2 → P1 → P2 → A3 → A4 → G1` | `0.20 m/s` |
| 空快照 | `CONTINUE` | `A2 → A3 → A4 → G1` | `0.20 m/s` |
| 预览授权到期 | `CONTINUE` | `A2 → A3 → A4 → G1` | `0.00 m/s` |
| 非法 JSON | `INVALID_INPUT` | 空 | `0.00 m/s` |

仓库根目录运行 `python -m unittest discover -s tests -p 'test_*.py'`。有 Jazzy 时先加载其环境，聚焦测试可将模式替换为 `test_ros2_bridge_optional.py`。要使用临时安装的可执行文件跑同一话题测试，将 `YUKI_BRIDGE_TEST_ENTRY` 设为安装前缀下的 `lib/yuki_ros2_bridge/yuki_planner_node` 路径。默认源码启动和临时安装入口均实跑了话题测试。另用 `ros2 run` 启动临时安装的节点，从独立 CLI 读到 `IDLE`。全量结果如下。

| 环境 | 发现 | 通过 | 跳过原因 |
| --- | ---: | ---: | --- |
| Windows 默认 CPython 3.14.7 | 318 | 304 | MuJoCo 13 项，rclpy 1 项 |
| Windows MuJoCo CPython 3.12.16 | 318 | 317 | rclpy 1 项 |
| Windows 干净 CPython 3.12.16 | 318 | 304 | MuJoCo 13 项，rclpy 1 项 |
| WSL2 系统 Python，未加载 Jazzy | 318 | 304 | MuJoCo 13 项，rclpy 1 项 |
| WSL2 系统 Python，加载 Jazzy | 318 | 305 | MuJoCo 13 项 |

此记录验证软件话题及合成地图上的路径与封堵状态转换。Nav2 未安装或联调。测试未连接实体设备，也未测量控制精度、规划性能或生产安全指标。

## DEVLOG 摘要

> 2026-12-28 · 阶段 2 可选 ROS 2 桥接。新增纯标准库拓扑适配层和延迟加载 Jazzy 节点，继续使用 Yuki `auto` 与 Wait-vs-Detour。WSL2 Jazzy 的隔离回环实测覆盖 Path、Twist、状态发布，验证短封堵等待、长封堵绕行、解除恢复和预览过期零速。Windows MuJoCo 环境 318 项中通过 317 项，跳过缺 rclpy 的话题测试。WSL2 Jazzy 环境通过 305 项，跳过 13 项 MuJoCo 测试。数据为合成地图和占位车型，验证范围为软件回环。
