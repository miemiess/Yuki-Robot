# Yuki 开发日志（DEVLOG · 按日期/阶段倒序）

> **适用项目**：Yuki（NAISC 2027 Local Track 03 — Micron Technology 美光赛道）<br>
> **文档定位**：团队迭代事实流水账与里程碑可溯源台账（**严格按日期/阶段倒序排列，最新记录永远位于最上方**）<br>
> **配套入口**：[`README.md`](../README.md) · [`NAISC-2027-Micron-项目总企划与技术路线.md`](NAISC-2027-Micron-项目总企划与技术路线.md) · [`NAISC-2027-Micron-任务拆解与分工清单.md`](NAISC-2027-Micron-任务拆解与分工清单.md) · [`simulation/dashboard.html`](../simulation/dashboard.html)

---

## 长期维护规范（马总两条团队铁律 · Definition of Done）

全队自即日起将以下两条规则列为每次迭代交付的**固定验收红线（Definition of Done）**，未同步完成即视为未收口：

1. **铁律一 · 每次迭代倒序更新开发日志**：所有项目开发在每次迭代（功能合入、架构升级、重大文档/基准更新）完成时，必须按**日期/阶段倒序（最新在最上方）**在 [`docs/DEVLOG.md`](DEVLOG.md) 追加真实可查记录，注明日期、提交锚点、核心交付物、实测验证结果与遗留边界；严禁编造未实测数据，严禁泄漏外部私有项目名、私人硬件板卡代号或本机绝对路径。
2. **铁律二 · Yuki 每次迭代同步更新雪白进度看板**：Yuki 项目在每次迭代合拢时，必须同步核对并更新零 CDN 雪白主题团队进度看板 [`simulation/dashboard.html`](../simulation/dashboard.html)（注：仅在文件白名单受限的纯文档治理分支中如暂未改动看板，须在交接说明中明确标注由主线整合批次同步看板，确保每次发布版本中日志、文档与看板口径 100% 一致）。

### 标准条目模板

```markdown
## [YYYY-MM-DD] 阶段 / 迭代标题（锚点 `<short-sha>`）

- **状态**：已合入 `main` / 待合入 `<branch>`
- **对应 WBS**：`A8`、`E4` 等
- **核心交付**：
  - 简述本轮新增或修改的真实模块、文档与相对链接。
- **验证与实测**：
  - 单测数量与通过状态、基准复现命令及实测值、`scripts/repo_guard.py` 退出码。
- **边界与待办**：
  - 诚实列出未实现项、占位参数范围或下一迭代动作（未实测指标统一标 `[TBD / 实测后回填]`）。
```

---

## [2026-12-28] 阶段 2：可选 ROS 2 Jazzy 拓扑规划桥接层与 WSL2 本机回环实测（分支 `miemiess/yuki-stage2-ros2-integration`，基于 `origin/main` `20c4521` 快进合入 `3ec2be4`）

- **状态**：待合入 `main`（本地分支 `miemiess/yuki-stage2-ros2-integration` 零冲突快进合入 `3ec2be4`）
- **对应 WBS**：`F3`（阶段 2 可选 ROS 2 话题桥接原型；Nav2 行为树与实车联调仍待完成）、`E4`
- **核心交付**：
  - **可选 ROS 2 桥接层与纯标准库适配**（`3ec2be4`）：在既有 `simulation/` 目录下新增 [`simulation/ros2_bridge/`](../simulation/ros2_bridge/README.md)（含 [`bridge_core.py`](../simulation/ros2_bridge/bridge_core.py)、[`yuki_planner_node.py`](../simulation/ros2_bridge/yuki_planner_node.py)、[`loopback.xml`](../simulation/ros2_bridge/loopback.xml) 及 `ament_python` 包配置 [`package.xml`](../simulation/ros2_bridge/package.xml)、[`setup.py`](../simulation/ros2_bridge/setup.py)、[`setup.cfg`](../simulation/ros2_bridge/setup.cfg)），直接复用仓库 `make_planner("auto", ...)` 与 Wait-vs-Detour 决策；ROS 2 导入延迟至节点启动，纯标准库适配层可完全脱离 ROS 离线运行，零新增顶层目录、零侵入必跑核心依赖；
  - **话题接口与仿真安全护栏**：订阅 `/yuki/goal_pose`（`PoseStamped`）与 `/yuki/blocked_edges`（`String` 全量权威快照），发布 `/yuki/plan`（`nav_msgs/Path`，`Transient Local`）、`/yuki/decision_status`（`String` JSON，`Transient Local`）与 `/yuki/cmd_vel`（`Twist`，含 10 Hz 心跳）；默认全零速，显式开启 `simulation_preview` 时仅在 `CONTINUE` / `DETOUR` 授权最多 3 s 首段 `linear.x` 预览（上限 `0.20 m/s`），非法输入或授权到期立即归零，拒绝 `/yuki/cmd_vel` 重映射，严禁接入实体底盘；
  - **自动化测试与全口径同步**：新增 [`test_ros2_bridge_optional.py`](../tests/test_ros2_bridge_optional.py)（8 项：7 项离线标准库测试 + 1 项 `rclpy` 活体回环测试，全套单测 310 → 318 项），同步更新 [`simulation/dashboard.html`](../simulation/dashboard.html)、[`README.md`](../README.md)、[`README.en.md`](../README.en.md)、[`NAISC-2027-Micron-任务拆解与分工清单.md`](NAISC-2027-Micron-任务拆解与分工清单.md) 与 [`NAISC-2027-Micron-项目总企划与技术路线.md`](NAISC-2027-Micron-项目总企划与技术路线.md)。
- **阶段 2 实测**（WSL2 Ubuntu 24.04.5 LTS，内核 6.18.58.1，系统 CPython 3.12.3，ROS 2 Jazzy `rclpy` 7.1.13 + Fast DDS 2.14.7，独立 ROS 域 + `127.0.0.1` UDP 回环白名单；使用 `sample_fab.json` 合成地图与 `micron_placeholder.json` 占位车型；节点退出码 `0`，源码启动、临时安装可执行入口及 `ros2 run` 均实跑验证）：

  | 输入或事件 | 决策状态 | `/yuki/plan` 路径点 | `linear.x`（开启预览） |
  |---|---|---|---:|
  | 目标 `G1` | `CONTINUE` | `A2 → A3 → A4 → G1` | `0.20 m/s` |
  | 封 `A2–A3`，预计 8 s | `WAIT` | 空 | `0.00 m/s` |
  | 同一边改为 45 s | `DETOUR` | `A2 → P1 → P2 → A3 → A4 → G1` | `0.20 m/s` |
  | 空快照解除封边 | `CONTINUE` | `A2 → A3 → A4 → G1` | `0.20 m/s` |
  | 3 s 预览授权到期 | `CONTINUE` | `A2 → A3 → A4 → G1` | `0.00 m/s` |
  | 非法 JSON 输入 | `INVALID_INPUT` | 空 | `0.00 m/s` |

  - **五组环境 318 项回归零失败**：Windows 默认 CPython 3.14.7（`304 过 / 14 跳过`）、Windows 干净 CPython 3.12.16（`304 过 / 14 跳过`）、WSL2 未加载 Jazzy（`304 过 / 14 跳过`）、Windows MuJoCo CPython 3.12.16（`317 过 / 1 跳过`）、WSL2 加载 Jazzy（`305 过 / 13 跳过`）。
- **验证**：
  - 全套自动化单测由 310 项增至 **318 项**：无依赖系统 Python 单进程离线必过 **304 项**（14 项跳过：MuJoCo 13 项 + `rclpy` 1 项，0 失败）；含 MuJoCo 可选环境 **317 项通过、1 项跳过（缺 `rclpy`）、0 失败**；WSL2 ROS 2 Jazzy 环境 **305 项通过、13 项跳过（缺 MuJoCo）、0 失败**；五组环境 318 项回归零失败；
  - [`scripts/repo_guard.py`](../scripts/repo_guard.py) 退出码 `0`：11 个顶层目录、相对链接零死链、零隐私与本机路径泄漏、`simulation/` 零外链资源、R4.1 校验 25/25；`git diff --check` 干净。
- **边界与待办**：
  - 当前采用固定拓扑起点（`start_node` 与可选入向 `arrived_from` 在节点运行期间固定）与本机回环（`127.0.0.1`），地图与车型均为合成/占位数据；
  - `/yuki/cmd_vel` 仅为有限时长的开环仿真预览速度，不含定位反馈、轨迹跟踪、局部避障或硬件安全停机联锁，严禁接入实体底盘；
  - **Nav2 行为树插件 / 任务适配器对接、动态 TF 定位匹配、产线调度对接与实车联调均未安装或未验证，仍待后续完成**；测试未测量控制精度、规划性能或生产安全指标；
  - 主线最高优先待办不变：`E3`（2027-02-07 12:00 SGT 官方报名硬截止）与 `E2`（根目录正式 `LICENSE` 待马总拍板）。

---

## [2026-12-28] 阶段 1.5：规划器接通 MuJoCo 双轮闭环、空间湿滑区实测与 Blender 5.3.1 3D 实证（分支 `miemiess/yuki-stage15-integration`，基于 `origin/main` `2c85bca` 快进合入 `804775b`）

- **状态**：已合入 `main`（零冲突快进合入 `804775b`，同步记录 `9c597f2`）
- **对应 WBS**：`F1`（阶段 1.5 规划闭环与空间湿滑区扩展）、`F2` 的前期对照数据（任务本身仍为 `[规划中]`）、`F4`（Blender 3D 纯视觉实证脚本与仓库外成片验证，完整阶段 3 仍为 `[规划中]`）、`E4`
- **核心交付**：
  - **规划器与 MuJoCo 阶段 1.5 双轮闭环**（`804775b`）：新增 [`fab_planner_loop.xml`](../simulation/mujoco/fab_planner_loop.xml) 与 [`planner_bridge.py`](../simulation/mujoco/planner_bridge.py)，在 [`sample_fab.json`](../configs/maps/sample_fab.json) 南侧巷道摘录（`A1 → A2 → A3 → A4` 与 `A2 → P1 → P2 → A3`）接入仓库 `auto` 规划器与 MuJoCo 4.2.0 双轮驱动闭环（500 Hz 物理步、100 Hz 零阶保持控制、有界力矩与一阶滞后、5 Hz 带噪位姿修正）；
  - **空间共面湿滑区实测（含左右轮跨区）**：干湿地坪以共面互补几何块构建（湿区世界坐标 `x = 3.0…6.4 m, y = −0.64…0.64 m`），两轮各自按真实接触地坪切换双切向摩擦系数 `μ = 0.65 → 0.25 → 0.65`；HOSMC 种子 41 于 `2.546 s` 在 `x ≈ 3.000 m` 双轮采得承载湿接触（法向力 `36.44 N` / `35.31 N`），`5.242 s` 在 `x ≈ 6.400 m` 恢复干接触；另含横向干湿边界跨区单测验证左右轮在同一物理时刻分别承载于干、湿地坪；
  - **长封路绕行与短封路等待回归**：HOSMC 种子 41 于 `4.33 s` 投入滑动门障碍、`4.64 s` 检出进入 `A2–A3` 通行包络并封边、`7.16 s` 在 `A2` 触发 `auto` 重规划（临界清障时间 `20.27 s`）：`45 s` 长封路实跑绕行 `A2 → P1 → P2 → A3 → A4` 并于 `46.48 s` 抵达；`2 s` 短封路选择停车等待（实测停车位移 `0.013 m`），门于 `9.76 s` 退出包络后沿 `A3` 于 `24.19 s` 抵达 `A4`。9 次绕行与 1 次等待均抵达且障碍及墙体接触计数均为 `0`；
  - **Blender 5.3.1 OptiX 雪白洁净室 3D 实证回放**：新增 [`render_blender_cleanroom.py`](../simulation/mujoco/render_blender_cleanroom.py)，直接消费 MuJoCo 导出的 60 Hz 刚体位姿流（渲染端零二次物理求解），实测渲染 13 s 雪白洁净室 3D 实证片与 3 张 1080p 关键帧（分别对应物理时标 `1.30 s`、`7.2833 s`、`46.8833 s`）；所有大体积视频与 PNG 帧均存于仓库外，绝不入库；
  - **单测扩充与全口径同步**：扩充 [`test_mujoco_optional.py`](../tests/test_mujoco_optional.py)（301 → 310 项），同步刷新 [`simulation/dashboard.html`](../simulation/dashboard.html)、[`README.md`](../README.md)、[`README.en.md`](../README.en.md) 与 [`NAISC-2027-Micron-任务拆解与分工清单.md`](NAISC-2027-Micron-任务拆解与分工清单.md)。
- **阶段 1.5 实测**（Windows x64、Intel Core i9-14900HX、CPython 3.12.16、MuJoCo 4.2.0；长封路绕行三评测种子 41 / 73 / 101 均值，净距为各组观测最小值；PPO 在 CPU 上以独立种子 1000–1035 训练 6 批共 79,200 次控制交互并冻结均值策略权重）：

  | 托盘控制器 | 抵达 (s) | 终点误差 (m) | 路径 RMSE (m) | 轮滑 RMS (m/s) | 滚转峰值 (°) | 滚转 MAE (°) | 力矩 TV (N·m) | 障碍 / 墙最小净距 (m) |
  |---|---:|---:|---:|---:|---:|---:|---:|---:|
  | PID | 46.61 | 0.0181 | 0.1343 | 0.03835 | **0.2029** | 0.0441 | 91.08 | 3.4915 / 0.6728 |
  | HOSMC | 46.58 | **0.0169** | 0.1335 | **0.03807** | 0.2415 | 0.0483 | 1177.05 | 3.4906 / 0.6712 |
  | PPO | 46.61 | 0.0186 | **0.1333** | 0.03840 | 0.3833 | **0.0427** | **19.12** | 3.4912 / 0.6734 |

  - PID 平均滚转峰值最低（`0.2029°`）；PPO 平均滚转 MAE（`0.0427°`）与托盘力矩 TV（`19.12 N·m`）最低，但峰值滚转最高（`0.3833°`）；HOSMC 终点误差与轮滑 RMS 略低但力矩 TV 最高（`1177.05 N·m`）。短封路等待场景最小障碍净距 `0.5082 m`。
- **验证**：
  - 全套自动化单测由 301 项增至 **310 项**：无 MuJoCo 离线环境 **297 项通过、13 项跳过、0 失败**；含 MuJoCo 4.2.0 可选环境 **310 / 310 全部通过**；
  - [`scripts/repo_guard.py`](../scripts/repo_guard.py) 退出码 `0`：11 个顶层目录、相对链接零死链、零隐私与本机路径泄漏、`simulation/` 零外链资源、R4.1 校验 25/25；`git diff --check` 干净。
- **边界与待办**：
  - 结果仅限于 `sample_fab.json` 南侧合成摘录、单一闭塞与两种清障时长；载荷固定在单滚转轴托盘上，地坪、车体、托盘、脚轮与障碍参数均为待实车标定的名义值；
  - 规划 ETA 假设边限速行驶，实跑包含加减速、节点停车与转向；5 Hz 位姿修正、障碍检测与清障估计依赖仿真状态及已知几何；Blender 的玻璃、设备外观、照明、镜头与叠字为展示几何，大体积成片与 PNG 关键帧存于仓库外；
  - 工厂环氧接触系数实测、实体车安全验证、赛道官方验收，以及 `F2` 完整对照（SAC / 推理耗时 / 跨摩擦泛化 / 正式报告）与 `F3`（ROS 2 Nav2 桥接）均仍待开展；
  - 主线最高优先待办不变：`E3`（2027-02-07 12:00 SGT 报名截止）与 `E2`（根目录 `LICENSE` 待拍板）。

---

## [2026-12-28] Sprint 5：AGENTS.md、三阶段路线与 MuJoCo 阶段 1 刚体物理对照三路整合（分支 `miemiess/yuki-sprint5-integration`，基于 `a145556`）

- **状态**：已合入 `main`（合入提交：`cef772d`、`37f7b92`、`aacfed5`，三次合并均无冲突）
- **对应 WBS**：`F1`（原型已完成）、`F2` 的前期数据（任务本身仍为 `[规划中]`）、`E4`
- **核心交付**：
  - **总企划 / WBS 三阶段分层路线与本日志**（`0c17de7`）：以 MuJoCo 为唯一刚体物理真值源，依次为阶段 1 物理对照、阶段 2 ROS 2 Nav2 桥接、阶段 3 纯视觉 3D 渲染；
  - **仓库级协作指引**（`9b14df9`）：新增根目录 [`AGENTS.md`](../AGENTS.md)，写明 11 个顶层目录的职责、70/20/10 优先级、诚实报告边界与提交前自检；
  - **MuJoCo 阶段 1 可选刚体对照**（`e50e6cc`）：新增 [`simulation/mujoco/`](../simulation/mujoco/README.md)，包含 MJCF 模型、评测脚本、轻量 PPO 与 60 fps 轨迹导出。托盘控制直接复用 [`hosmc_controller.py`](../planner/hosmc_controller.py)。MuJoCo 只装在仓库外的可选环境中，必跑核心仍为零第三方依赖；
  - **口径同步**：看板 [`simulation/dashboard.html`](../simulation/dashboard.html)、双语 README、总企划与 WBS 已更新到本轮状态。
- **阶段 1 实测**（MuJoCo 4.2.0、CPython 3.12.16、CPU；2 ms 物理步长、100 Hz 控制；单一 6 s 合成场景，数值为评测种子 41 / 73 / 101 的均值）：

  | 控制器 | 峰值滚转 (°) | 尾段平均误差 (°) | 托盘力矩总变差 (N·m) |
  |---|---:|---:|---:|
  | PID | 0.4606 | 0.0395 | 13.350 |
  | 一阶 SMC | 0.2969 | 0.0765 | 412.472 |
  | HOSMC | **0.2856** | 0.0468 | 148.698 |
  | 轻量 PPO | 0.7100 | **0.0281** | **3.598** |

  - 左右驱动轮的实际接触摩擦系数均按 0.65 → 0.25 → 0.65 切换；
  - HOSMC 峰值滚转最低，力矩总变差比一阶 SMC 低 63.9%，但仍高于 PID；
  - 轻量 PPO 尾段误差最低、力矩最平稳，但峰值滚转为四者最高。没有哪种控制器在各项指标上全面占优；
  - 导出 12 条轨迹，每条 361 帧，共 4332 帧，时间戳严格为 `n/60`（精确 60 fps）。
- **验证**：
  - 单测由 288 项增至 301 项：无 MuJoCo 的环境 **294 项通过、7 项跳过、0 失败**；装有 MuJoCo 4.2.0 的环境 **301 / 301 全部通过**；
  - [`scripts/repo_guard.py`](../scripts/repo_guard.py) 退出码 `0`：11 个顶层目录、相对链接零死链、零隐私与本机路径泄漏、`simulation/` 零外链资源、R4.1 校验 25/25。
- **边界与待办**：
  - 湿滑按仿真时间切换，不是地面上的局部湿滑区域；载荷固定在托盘上，托盘只有滚转自由度；动态障碍碰撞只作为扰动验证，不含避障；
  - 参考轨迹是固定 S 形，尚未接入 `planner/` 输出的路径。质量、惯量、摩擦、执行器与传感器参数均为待实车标定的名义值，结果不能外推到其他场景或实车；
  - `F2` 的完整对照（SAC、推理耗时、跨摩擦泛化、正式报告）与 `F3`、`F4` 仍为 `[规划中]`；
  - 主线最高优先待办不变：`E3`（2027-02-07 12:00 SGT 报名截止）与 `E2`（根目录 `LICENSE` 待拍板）。

---

## [2026-12-28] 顶层规划与工程治理升级：三阶段物理仿真扩展路线与双红线建档（分支 `miemiess/yuki-sim-roadmap-docs`，基于 `a145556`）

- **状态**：已随 Sprint 5 合入 `main`（`0c17de7`，严格白名单仅改动 `docs/` 下 3 份文档；[`simulation/dashboard.html`](../simulation/dashboard.html) 由 Sprint 5 整合同步更新）
- **对应 WBS**：`E4`、F 组顶层规划（`F1`–`F4` `[规划中]`）
- **核心交付**：
  - 更新最高纲领 [`NAISC-2027-Micron-项目总企划与技术路线.md`](NAISC-2027-Micron-项目总企划与技术路线.md)：同步 Sprint 4 @ `a145556` 真实基线；新增第四章记录马总拍板的**「单一物理真值源」三阶段分层物理仿真与具身扩展路线**（全部标注 `[规划中]`、未实测指标标 `[TBD / 实测后回填]`，附 Mermaid 分层数据流图、四层合规验收总表与「仿真十全」职责边界）；将两条长期维护铁律写入工程协作约定并更新文档地图；
  - 更新任务拆解清单 [`NAISC-2027-Micron-任务拆解与分工清单.md`](NAISC-2027-Micron-任务拆解与分工清单.md)：同步 `a145556` 基线与各任务状态，在 `0.4` 正式纳入**「仿真十全（物理仿真与强化学习）」**轨道，将 F 组升级为 `F1`–`F4`（阶段 1 MuJoCo + HOSMC vs RL 公平对照、阶段 2 ROS 2 Nav2 工业桥接、阶段 3 UE5 关物理 / Blender 光追纯视觉 3D 渲染壳，全部标注 `[规划中]` 且零侵入必跑核心），同步更新附表一、附表二并在顶部红线及 `E4` 写入双铁律；
  - 新增本倒序开发日志 [`DEVLOG.md`](DEVLOG.md)，完整回溯自初始化（`6e44188`）至 Sprint 4（`a145556`）的真实可查提交里程碑。
- **验证与实测**：
  - 本次仅修改 `docs/` 白名单文档，未改动代码与测试；通过 [`scripts/repo_guard.py`](../scripts/repo_guard.py) 全站零死链零泄漏守卫（退出码 `0`）与 `git diff --check` 零告警验收。
- **边界与待办**：
  - 阶段 1–3（`F1`–`F4`）全部处于 `[规划中]`，MuJoCo / RL / Nav2 / 3D 渲染指标均为 `[TBD / 实测后回填]`；
  - 主线最高优先待办仍为 `E3`（2027-02-07 12:00 SGT 官方报名硬截止）与 `E2`（待马总在 `MIT` / `Apache-2.0` 中拍板落盘根目录 `LICENSE`）。

---

## [2026-12-28] Sprint 4：六条工作线整合、雪白双页看板、C3 官方队标与仓库门禁上线（锚点 `a145556`）

- **状态**：已合入 `origin/main`（关键提交：`a145556`、`579722d`、`369e9ef`、`9736147`、`66c190d`、`5f48703`、`128974a`、`09dfcbf`、`44b526a`）
- **对应 WBS**：`A5`、`A8`、`A9`、`C2`、`C3`、`D5` 预备、`E4`
- **核心交付**：
  - **自适应寻路与端到端耦合流程**（`44b526a` / `857a9b5` / `979c6b2`）：新增 [`adaptive.py`](../planner/algorithms/adaptive.py)（`--algo auto` 按地图结构在 A\* 与 Corridor-ALT 间路由）与 [`coupled_pipeline.py`](../planner/coupled_pipeline.py)（联动编队、平衡规划、定位不确定度净距膨胀、走廊护栏与等待/绕行决策）；
  - **软件协议层与几何扫掠包络**（`66c190d` / `109aa7b`、`9736147` / `5a7f844`）：新增 [`hil_protocol.py`](../planner/hil_protocol.py)（CRC-16 二进制帧、流式解码与看门狗故障注入测试）与 [`geometry_envelope.py`](../planner/geometry_envelope.py)（直角弯精确扫掠净宽与准静态抗倾覆限速）；
  - **雪白双页可视化与 C3 官方队标**（`09dfcbf` / `77e0aff`、`369e9ef`、`a145556`）：[`simulation/index.html`](../simulation/index.html) 升级雪晶白主题并增补打滑注入与 PID / SMC / HOSMC 波形；上线零 CDN 雪白主题团队进度看板 [`simulation/dashboard.html`](../simulation/dashboard.html) 与 C3 官方队标 SVG 套件（[`yuki-logo.svg`](../simulation/assets/yuki-logo.svg) 等）并纳入 GitHub Pages 发布；
  - **旗舰白皮书与自动化仓库守卫**（`5f48703` / `e0c8009`、`128974a` / `d477947`、`579722d`）：交付 [`reports/hardware-aware-closed-loop.md`](reports/hardware-aware-closed-loop.md)；上线 [`scripts/repo_guard.py`](../scripts/repo_guard.py)（顶层目录白名单、全站相对链接、隐私/路径扫描、`simulation/` 全页面与静态资源零外链及完整性校验）与 [`CONTRIBUTING.md`](../CONTRIBUTING.md) 并接入 CI。
- **验证与实测**：
  - 自动化单测由 195 项跃升至 **288 项全绿**（含 9 项耦合端到端测试、49 项软件协议层故障注入测试、31 项几何包络测试）；
  - `adaptive.py`（`--algo auto`）在 `fab_3600` 大图热查询首次 P50 为 `0.1485 ms`（10.36× 相对 A\*，整合后复测 9.26×），与 Dijkstra 的 ETA 误差为 `0`；密集网格热查询比直接调用 A\* 慢 3.05%，中/大图冷启动因建索引慢于 A\*；
  - CI 命令行冒烟覆盖 5 种算法（含 `auto`），仓库门禁 `scripts/repo_guard.py` 通过。
- **边界与待办**：
  - 默认算法仍为 A\*（待 2/18 官方地图实测后在 `A7` 定型）；`coupled_pipeline.py`、`hil_protocol.py`、`geometry_envelope.py` 均为纯软件仿真/协议预研，未接入 CLI 与网页，不代表真实硬件在环验证或安全认证。

---

## [2026-12-28] Sprint 3：Corridor-ALT 寻路王牌（`A8`）、三大特色与 Phase 2 纯软件物理闭环（`A9`）（锚点 `c7d4537`）

- **状态**：已合入 `origin/main`（关键提交：`c7d4537`、`90f994b`、`64d2bfc`、`3aab432`、`7040f19`、`1c5edac`、`a1d5b7f`、`fc2de4d`、`dc43af4`、`245663f`、`289ea49`、`64abf67`、`3b2e2a1`）
- **对应 WBS**：`A8`、`A9`、顶层总企划与论证报告
- **核心交付**：
  - **`A8` Corridor-Contracted ALT A\***（`a1d5b7f` / `dc43af4`、`64d2bfc`）：实现 [`corridor_alt.py`](../planner/algorithms/corridor_alt.py)（按车型预剪枝 + 走廊拓扑收缩 + 动态安全 ALT 地标启发式），注册 `--algo corridor_alt`，配套大规模晶圆厂基准 [`benchmark_speed_ace.py`](../benchmarks/benchmark_speed_ace.py) 与实测报告 [`speed_ace.md`](../benchmarks/results/speed_ace.md)；
  - **`A9` 三大特色与 Phase 2 纯软件仿真**（`fc2de4d` / `245663f`、`64abf67`、`dd48cf6`）：实现 [`formation.py`](../planner/formation.py)（`1×1` / `1×2` / `2×2` 编队选型）、[`balance_planner.py`](../planner/balance_planner.py)（托盘平衡规划）、[`corridor_guard.py`](../planner/corridor_guard.py)（前向扫描与预期走廊护栏）、[`hosmc_controller.py`](../planner/hosmc_controller.py)（PID / SMC / Super-Twisting HOSMC 三方对照）、[`hardware_dynamics.py`](../planner/hardware_dynamics.py)（弯道限速与降额）与 [`sensor_fusion.py`](../planner/sensor_fusion.py)（编码器/陀螺仪差检滑与扫描融合），配套复现脚本 [`signature_metrics.py`](../benchmarks/signature_metrics.py)；
  - **可视化与顶层文档**（`1c5edac` / `289ea49`、`7040f19` / `3b2e2a1`、`3aab432` / `ca67d84`）：[`simulation/index.html`](../simulation/index.html) 增补 `2×2` 编队、托盘平衡气泡与走廊锁轨展示；交付 [`NAISC-2027-Micron-项目总企划与技术路线.md`](NAISC-2027-Micron-项目总企划与技术路线.md) 与 [`reports/signature-differentiators.md`](reports/signature-differentiators.md)。
- **验证与实测**：
  - 自动化单测由 113 项提升至 **195 项全绿**；
  - [`speed_ace.md`](../benchmarks/results/speed_ace.md) 实测（100 查询 × 3 次重复，`seed = 2027`）：`fab_3600` 下 Corridor-ALT 首次 P50 `0.1729 ms`（7.11× 相对 A\*）/ 重规划 P50 `0.0924 ms`（5.41×），`fab_1200` 首次 P50 `0.0771 ms`（3.75×）/ 重规划 P50 `0.0581 ms`（3.84×），所有路线与 Dijkstra ETA 误差 `< 1e-9 s`；小图不领先（`sample_fab` 0.46×、`medium_fab` 0.84×）；
  - 物理仿真默认种子实测：托盘峰值倾角 PID `0.356°` / SMC `0.077°` / HOSMC `0.064°`；力矩总变差 `6.46` / `69.14` / `30.21 N·m`；融合检滑 70 ms 报警，真实在线率由 36.9% 升至 100%（20 种子最大真实偏移 `0.011 m`）。
- **边界与待办**：
  - 滑移代价写入寻路、检滑直接触发重规划、Jerk 与 `2×2` 转向同步动力学尚未实现；所有物理参数均为合成占位值。

---

## [2026-12-27] Sprint 2 · Phase 1 v0.2：全栈桥接、可解释性 UI、D1–D4 交付文档与 CI 上线（锚点 `9bef141`）

- **状态**：已合入 `origin/main`（关键提交：`9bef141`、`0768b09`、`4a3e1dc`、`3f9c4d6`、`80fce25`、`5807b39`、`395fa66`、`a97876c`、`1cab12f`）
- **对应 WBS**：`A5`、`B3`、`C2`、`C3`、`D1`–`D4`、`E2`（审计部分）、`E4`
- **核心交付**：
  - **本地 Python 桥接与算法扩展**（`1cab12f`、`a97876c`、`0768b09`、`4a3e1dc`）：新增纯标准库 HTTP/JSON 接口 [`planner/server.py`](../planner/server.py)、中等规模地图 [`medium_fab.json`](../configs/maps/medium_fab.json)、航向 A\* 原型 [`heading_astar.py`](../planner/algorithms/heading_astar.py) 与清障不确定度风险决策 [`risk_decision.py`](../planner/risk_decision.py)；统一 `decide()` 等价容差为 `1e-9 s`；
  - **评委可解释性可视化升级**（`395fa66`）：[`simulation/index.html`](../simulation/index.html) 增补几何最短路被拒原因高亮、新旧路径对比、Wait-vs-Detour ETA 条形图、实时计算耗时徽章与 Python Core 联调模式；
  - **交付物起步文档包与合规治理**（`80fce25`、`5807b39`、`3f9c4d6`）：交付 [`architecture-and-dataflow.md`](architecture-and-dataflow.md)、[`presentation/outline.md`](presentation/outline.md)、[`reports/spatial-constraints-analysis.md`](reports/spatial-constraints-analysis.md)、[`reports/obstacle-decision-analysis.md`](reports/obstacle-decision-analysis.md)、[`reports/system-overview-and-limitations.md`](reports/system-overview-and-limitations.md)、[`briefing-questions-2027-02-18.md`](briefing-questions-2027-02-18.md) 与 [`license-and-compliance-audit.md`](license-and-compliance-audit.md)；拆分中英双语 [`README.md`](../README.md) 与 [`README.en.md`](../README.en.md)；启用 GitHub Actions CI（[`.github/workflows/ci.yml`](../.github/workflows/ci.yml)）。
- **验证与实测**：
  - 自动化单元测试达 **113 项全绿**；前后端联调一致性 **735/735** 通过；GitHub Actions CI 与 GitHub Pages 双绿。
- **边界与待办**：
  - 根目录正式 `LICENSE` 待马总在 `MIT` / `Apache-2.0` 拍板落盘（`E2`）；官方地图与 3 类正式车型规格待 2027-02-18 说明会发布。

---

## [2026-12-27] Sprint 1 · Phase 1 v0.1 与仓库初始化：零依赖纯 Python 规划核心与 2D 交互原型（锚点 `db292ac` / `6e44188`）

- **状态**：已合入 `origin/main`（关键提交：`db292ac`、`b6b4bac`、`efb0e4d`、`b70a781`、`3c5ad2a`、`c8867c9`、`a38e870`、`8b51db4`、`a5a99a7`、`fbff825`、`c6e3502`、`f08d0a0`、`99dbade`、`88b3122`、`45a0aea`、`6e44188`）
- **对应 WBS**：`A1`–`A4`、`B1`–`B2`、`C1`、`E1`
- **核心交付**：
  - **仓库初始化与卫生治理**（`6e44188`–`8b51db4`）：建立 Yuki-Robot 参赛仓库骨架，完成品牌统一、本地路径清理、双语 README 与离线 2D 演示原型发布，创建任务拆解清单 [`NAISC-2027-Micron-任务拆解与分工清单.md`](NAISC-2027-Micron-任务拆解与分工清单.md)；
  - **Python 核心规划器与基准框架 v0.1**（`c8867c9`、`b70a781`、`db292ac`）：零第三方依赖实现图模型、净宽/禁行区/转角扫掠约束检查、Dijkstra / Time-Weighted A\* / D\* Lite 三算法、Wait-vs-Detour 决策引擎、CLI 与 [`benchmarks/run_all.py`](../benchmarks/run_all.py) 计时基准；
  - **2D 交互演示页 v0.1**（`3c5ad2a`、`efb0e4d`、`b6b4bac`）：升级 [`simulation/index.html`](../simulation/index.html) 支持 3 类占位车型切换、任意起终点点选、三算法对比、障碍注入与清障时间滑块。
- **验证与实测**：
  - [`benchmarks/results/latest.md`](../benchmarks/results/latest.md)（100 次随机查询，`seed = 2027`，`time.perf_counter_ns()` 隔离纯求解耗时）：`synthetic_grid_30x30`（900 节点 / 1740 边）下 A\* 首次 P50 `0.406 ms` / 重规划 P50 `0.130 ms`，三算法在全部合法用例上最优行驶时间与决策完全一致。
- **边界与待办**：
  - 初期全部地图、车型与场景均为合成占位数据，为后续 2027-02-18 官方题包接入预留非侵入式适配器接口。
