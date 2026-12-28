<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="simulation/assets/yuki-logo-dark.svg">
    <img src="simulation/assets/yuki-logo.svg" width="170" alt="YUKI 队标">
  </picture>
</p>

**简体中文** | [English](README.en.md) · [中文在线演示](https://miemiess.github.io/Yuki-Robot/?lang=zh) · [English Demo](https://miemiess.github.io/Yuki-Robot/?lang=en) · [任务拆解清单](docs/NAISC-2027-Micron-任务拆解与分工清单.md)

# Yuki · 面向类晶圆厂环境的 AI 实时 AMR 路径规划系统

> **NAISC 2027 · 本地赛道 03（Micron Technology）**

**参赛队伍**：`LUCA` · `ZOEY` · `YUCHEN` · `AIKO`（3–5 人，角色分工见文末）<br>
**当前阶段**：v0.2 就绪——Python 规划核心、本地接口服务、基准测试、中英双语交互演示与交付文档初稿已完成，等待 2027-02-18 Micron 赛题说明会（Challenge Briefing）的官方题包接入。Corridor-ALT 算法与三大特色仿真已完成测试并合入 `main`；Sprint 4 的六条工作线（自适应 `auto`、软件耦合流程、软件协议层、几何包络、仓库门禁、白皮书与演示升级）已合入 `main`。Sprint 5 已合入 `main`，新增协作指引 [`AGENTS.md`](AGENTS.md)、[开发日志](docs/DEVLOG.md)与[可选 MuJoCo 阶段 1 / 1.5 刚体对照与规划闭环](simulation/mujoco/README.md)；阶段 1.5 已合入 `main`，接通 `sample_fab` 南侧巷道 `auto` 规划双轮闭环、共面空间湿滑区实测与 Blender 5.3.1 OptiX 纯视觉 3D 回放脚本（大体积渲染成片与关键帧存于仓库外）。阶段 2（本地分支 `miemiess/yuki-stage2-ros2-integration`，快进合入 `3ec2be4`）新增[可选 ROS 2 Jazzy 拓扑规划桥接](simulation/ros2_bridge/README.md)，复用 `auto` 与等待/绕行决策且标准库适配层可脱离 ROS 运行，WSL2 Ubuntu 24.04.5 实测 ROS 2 Jazzy `rclpy` 7.1.13 + Fast DDS 2.14.7 本机回环通过（当前采用固定拓扑起点与本机回环，Nav2 行为树及实车联调待完成）。全套单测共 318 项：无可选依赖时离线必过 304 项、14 项跳过；含 MuJoCo 时 317 项通过、1 项跳过；WSL2 加载 ROS 2 Jazzy 时 305 项通过、13 项跳过（五组环境均 0 失败）。

---

## 1. 赛道定位与核心价值

**Yuki** 是为 **NAISC 2027 本地赛道 03（Micron Technology）** 打造的实时、具备空间感知能力的自主移动机器人（AMR）路径规划与重规划系统。

在类似半导体晶圆厂的环境中，几何最短路径经常因为窄巷道、禁行区、安全净距、车辆转弯包络和突发拥堵而无法通行。Yuki 针对官方三大评审维度：

- **算法新颖性与严谨性**：统一的多车型空间约束检查（巷道宽度、禁行区、两侧安全净距、转弯扫掠包络），结合多算法对比（**Dijkstra**、**时间加权 A\***、**D\* Lite** 增量重规划）与基于 ETA 的**等待/绕行（Wait-vs-Detour）**决策模型。
- **展示与可视化效果**：零依赖的中英双语交互式 2D 网页可视化（普通笔记本即可离线运行），并可选配 3D CAD / 实体模块化双轮腿机器人（`Solo R4.1 DD`）验证，展示抽象的晶圆厂路径规划如何落到真实 AMR 底盘与协同 `1×2` 载荷运输上。
- **现场实测计算速度**：独立轻量的规划引擎与界面渲染解耦，实测首次规划 P50 为 0.41 ms、重规划 P50 为 0.13 ms（A\*，合成 900 节点网格，见第 3.4 节），支持评委现场任意指定 `(起点, 终点)` 查询与实时注入障碍。可选的 Corridor-ALT A\* 在合成长巷道大图上更快，但在小图上不及 A\*，见第 3.5 节。

> **独立软件优先原则**：核心参赛软件可在普通笔记本上原生运行，**不依赖任何硬件、ROS 2 或互联网**。实体机器人 / ROS 2 集成是可选展示层，严格构建在同一套规划核心之上。

<details>
<summary>预览：现有交互原型与实体底盘视觉参考</summary>

- **交互式 2D 规划原型**：[中文在线演示](https://miemiess.github.io/Yuki-Robot/?lang=zh) · [英文在线演示](https://miemiess.github.io/Yuki-Robot/?lang=en) · [离线 HTML](simulation/index.html)
- **团队进展看板**：[在线查看](https://miemiess.github.io/Yuki-Robot/dashboard.html) · [离线 HTML](simulation/dashboard.html)（单文件、中英双语）
- **3D 机器人底盘查看器（离线）**：[Solo R4.1 DD 3D 查看器](hardware/cad/solo-r41-dd/Solo-R41-DD.html) · [Solo R3 DD 3D 查看器](hardware/cad/solo-r3-dd/Solo-R3-DD.html)

![Solo R4.1 DD 参考渲染图](hardware/cad/solo-r41-dd/view/overall.png)

</details>

---

## 2. 系统架构与官方 8 项交付物映射

### 2.1 端到端数据流架构

```mermaid
flowchart LR
    A["地图/巷道/禁行区导入"] --> B["空间约束构建器<br/>3 类车型净距与转弯扫掠建模"]
    P["3 类机器人配置<br/>Micron 官方三类车型"] --> B
    Q["实时起终点查询<br/>评委现场任意指定"] --> C["核心路径规划器<br/>Dijkstra / A* / D* Lite"]
    B --> C
    C --> D["路线校验与解释器<br/>可行性校验 / 最短路拒因记录"]
    O["动态障碍与清障时间<br/>突发障碍与预计清障时间输入"] --> E["等待/绕行决策引擎<br/>ETA 决策 + 实时重规划"]
    D --> E
    E --> F["基准性能分析<br/>纯求解耗时：典型值 / 最坏值"]
    E --> G["2D 交互可视化<br/>路径/重规划/时间轴"]
    E -. 可选扩展 .-> H["ROS 2 与 Yuki 底盘<br/>实体小车与 1×2 协同闭环验证"]
```

### 2.2 官方 8 项 Micron 交付物逐一映射

| # | Micron 官方交付物 | Yuki 对应实现与路径 | 状态 |
|---|---|---|---|
| **1** | 架构与数据流展示（地图接入 → 调度 → 实时重规划） | 第 2.1 节 + [架构与数据流](docs/architecture-and-dataflow.md) + [演示文稿大纲](docs/presentation/outline.md) | `[已起草]` |
| **2** | 适用于 **3 类 Micron 机器人**的点到点规划器，支持现场任意起终点 | [`planner/`](planner/) + [`configs/robot_classes/`](configs/robot_classes/)（占位车型）+ [开发计划](docs/NAISC-2027-Micron-开发计划.md) | `[v0.1 就绪]` |
| **3** | 算法选型与对比分析（≥2 种备选：距离、行驶时间、可行性） | 第 3.1 节 + [`benchmarks/run_all.py`](benchmarks/run_all.py) + [算法扩展说明](docs/design/algorithm-extensions.md) | `[v0.1 就绪]` |
| **4** | 路径规划及障碍出现时动态更新的可视化演示 | [simulation/index.html](simulation/index.html)（实时起终点、障碍注入、3 种算法）+ [`planner/server.py`](planner/server.py)（可选 Python 核心接口） | `[v0.2 就绪]` |
| **5** | 首次规划与重规划计算耗时实测（典型与最坏情况） | 第 3.4 节 + [`benchmarks/results/`](benchmarks/results/latest.md) + 中等规模压测地图 [`medium_fab.json`](configs/maps/medium_fab.json) | `[v0.1 就绪]` |
| **6** | 空间约束建模（含具体的“几何最短路被拒”案例） | 第 3.2 节 + [`rejected_shortest.json`](configs/scenarios/rejected_shortest.json) + [空间约束分析](docs/reports/spatial-constraints-analysis.md) | `[v0.1 就绪]` |
| **7** | 障碍处理分析（绕行与等待场景及假定清障时间） | 第 3.3 节 + [`wait_vs_detour.json`](configs/scenarios/wait_vs_detour.json) + [障碍决策分析](docs/reports/obstacle-decision-analysis.md) | `[v0.1 就绪]` |
| **8** | 系统能力、约束、工具、数据来源与已知局限 | 第 4、5 节 + [系统说明与局限](docs/reports/system-overview-and-limitations.md) + [许可证与合规审计](docs/license-and-compliance-audit.md) + [说明会提问清单](docs/briefing-questions-2027-02-18.md) + 持续集成 [`ci.yml`](.github/workflows/ci.yml) + 仓库门禁 [`repo_guard.py`](scripts/repo_guard.py) + [贡献指南](CONTRIBUTING.md) | `[已起草]` |

### 2.3 仓库目录结构（现状 + 起步规划）

```text
Yuki/
├── README.md                         # 项目主文档（全中文版）
├── README.en.md                      # 项目主文档（全英文版）
├── LICENSE                           # [待办] 根目录 OSI 许可证（MIT 或 Apache-2.0）
├── CONTRIBUTING.md                   # [现有] 贡献指南：目录边界、自检命令、离线与许可要求
├── AGENTS.md                         # [现有] 协作工具与队友的仓库级工作约定
├── .github/workflows/ci.yml          # [现有] 持续集成：仓库门禁、测试、命令行与基准冒烟、离线资源检查
├── scripts/repo_guard.py             # [现有] 仓库门禁：目录、链接、隐私、外链资源与 R4.1 校验和
├── simulation/
│   ├── index.html                    # [现有] 零依赖中英双语 2D 演示 v0.2，可连接本地 Python 核心
│   ├── dashboard.html                # [现有] 中英双语团队进展看板
│   ├── mujoco/                       # [现有] 可选 MuJoCo 阶段 1 / 1.5 刚体对照、规划闭环与 Blender 回放脚本（依赖与成片在仓库外）
│   ├── ros2_bridge/                  # [现有] 可选阶段 2 ROS 2 Jazzy 拓扑规划桥接与本机回环配置（ROS 2 依赖在仓库外，Nav2 与实车联调待完成）
│   └── assets/                       # [现有] 队标 SVG（亮色、暗色、图标）
├── docs/
│   ├── NAISC-2027-Micron-开发计划.md   # [现有] 参赛路线图与 ROS 2 计划
│   ├── NAISC-2027-Micron-任务拆解与分工清单.md  # [现有] 任务拆解（WBS）与角色认领表
│   ├── NAISC-2027-Micron-项目总企划与技术路线.md  # [现有] 总企划与技术路线
│   ├── DEVLOG.md                     # [现有] 开发日志（倒序，最新在最上方）
│   ├── 方案企划.md                    # [现有] 原始模块化底盘企划
│   ├── protocol/README.md            # [现有] 通信接口草案
│   ├── architecture-and-dataflow.md  # [现有] 架构与数据流说明（交付物 #1）
│   ├── presentation/outline.md       # [现有] 演示文稿大纲（交付物 #1）
│   ├── design/algorithm-extensions.md  # [现有] 航向 A* 与清障风险决策（交付物 #3、#6、#7）
│   ├── reports/
│   │   ├── spatial-constraints-analysis.md     # [现有] 空间约束与最短路被拒案例（交付物 #6）
│   │   ├── obstacle-decision-analysis.md       # [现有] 等待/绕行分析（交付物 #7）
│   │   ├── system-overview-and-limitations.md  # [现有] 系统能力与局限（交付物 #8）
│   │   ├── signature-differentiators.md        # [现有] 三大特色论证
│   │   └── hardware-aware-closed-loop.md       # [现有] 硬件感知闭环技术白皮书
│   ├── briefing-questions-2027-02-18.md  # [现有] 说明会提问清单
│   └── license-and-compliance-audit.md   # [现有] 许可证与合规审计
├── planner/                          # [现有] v0.2 独立 Python 规划核心（交付物 #2、#3、#6、#7）
│   ├── cli.py                        #   命令行查询（python -m planner.cli）
│   ├── server.py                     #   本地 JSON 接口，供网页演示调用（python -m planner.server）
│   ├── models.py                     #   地图、机器人、结果数据结构
│   ├── graph.py                      #   所有算法共用的带朝向搜索图
│   ├── map_loader.py                 #   地图 / 巷道 / 禁行区解析与适配
│   ├── constraints.py                #   净距、车体投影与转弯扫掠可行性检查
│   ├── algorithms/                   #   dijkstra.py、astar.py、dstar_lite.py、heading_astar.py、corridor_alt.py、adaptive.py（auto）
│   ├── decision.py                   #   等待/绕行 ETA 与清障时间评估
│   ├── risk_decision.py              #   清障时间不确定时的风险加权决策
│   ├── formation.py、balance_planner.py、corridor_guard.py              #   [现有] 三大特色
│   ├── hosmc_controller.py、hardware_dynamics.py、sensor_fusion.py      #   [现有] 物理仿真
│   ├── coupled_pipeline.py           #   [现有] 规划、平衡、定位与护栏的软件耦合流程
│   ├── hil_protocol.py               #   [现有] 软件协议层与看门狗（故障注入测试）
│   └── geometry_envelope.py          #   [现有] 扫掠轮廓与抗倾覆包络（占位参数）
├── configs/                          # [现有] v0.2 合成地图、占位车型与场景
│   ├── maps/                         #   sample_fab.json、medium_fab.json、web_demo.json（网页地图）
│   ├── robot_classes/                #   micron_placeholder.json、web_demo.json（网页车型）
│   └── scenarios/                    #   最短路被拒、等待/绕行场景
├── benchmarks/                       # [现有] v0.1 run_all.py + results/latest.{csv,json,md}（交付物 #3、#5）
│   └── benchmark_speed_ace.py、signature_metrics.py  # [现有] Corridor-ALT 测速与特色仿真数据
├── tests/                            # [现有] v0.2 单元与场景回归测试（标准库 unittest）
├── hardware/                         # [现有] 复用的底盘 CAD（Solo R4.1 DD / R3 DD）与 PCB 评审资料
├── firmware/                         # [现有] 复用的早期双板 PlatformIO 参考
└── licenses/
    └── mini-wheel-foot-robot-MIT.txt # [现有] 上游第三方 MIT 许可声明
```

---

## 3. 算法路线、空间约束与耗时基准

### 3.1 算法选型与实测对比（已实现 3 种）

所有候选规划器使用**完全相同的图/栅格表示、空间可行性校验器和行驶时间代价模型**，以保证公平对比：

| 备选算法 | 定位 | 重规划方式 | 预期特点与权衡 |
|---|---|---|---|
| **1. Dijkstra（时间代价）** | 基线 1（确定性最优基线） | 全量重算 | 保证精确的时间最优路径；用于验证约束正确性；在大型晶圆厂网格上展开节点更多。 |
| **2. 时间加权 A\*** | 基线 2（高效启发式搜索） | 全量重算 | 可采纳的下界启发函数 $h(n) = \frac{d_{\text{euclid}}(n, g)}{v_{\max}}$；展开数少于 Dijkstra 且保持精确最优；v0.1 中位耗时最快。 |
| **3. D\* Lite（增量）** | 候选 3（增量实时重规划） | 局部增量修复 | 局部巷道封堵时复用先前的搜索树；在 900 节点网格上重规划展开更少（P50 42 对 86），但纯 Python 下墙钟耗时慢于 A\*。 |
| **4. 连续朝向 A\***（扩展，原型） | 扩展候选（带朝向/转角约束） | 全量重算 | [`heading_astar.py`](planner/algorithms/heading_astar.py) 以巷道航向为状态，并把原地转弯时间计入 ETA；连续航向与最小转弯半径尚未实现。只能通过模块调用，不参与下方对比，见[算法扩展说明](docs/design/algorithm-extensions.md)。 |
| **5. Corridor-ALT A\***（扩展） | 大图加速候选 | 复用离线索引后重新搜索 | 精确最优；长巷道大图上明显快于 A\*，小图上较慢。用 `--algo corridor_alt` 调用，不参与下方对比，见第 3.5 节。 |
| **6. 自适应 `auto`**（扩展） | 按地图结构选择算法 | 由所选算法决定 | [`adaptive.py`](planner/algorithms/adaptive.py) 对每张图分类一次：小图与密集图用 A\*，长走廊图用 Corridor-ALT。用 `--algo auto` 调用，默认算法仍是 A\*，见第 3.5 节。 |

**v0.1 实测结论**（纯 Python 标准库，合成地图 + 占位车型）：

- 在 21 节点示例图与 900 节点网格上，**时间加权 A\* 首次规划与重规划的 P50 墙钟耗时均最低**，因此是当前默认算法（`--algo astar`）。
- **D\* Lite 仅在重规划展开数上于 900 节点网格占优**（P50 42，A\* 为 86），但耗时更长（0.289 ms 对 0.130 ms），因为纯 Python 下每个被修复状态的队列与 `rhs` 维护开销更高。在 21 节点图上，其展开数也多于 A\*（16 对 11）。
- 以上为中位数结论。Dijkstra 有时快于 A\*：个别场景的 P50 快几微秒，在波动较大的 P100 列中也会如此。最终求解器选型待官方地图实测（任务 `A7`）。

**对比矩阵**（`sample_fab`，每个案例重复 100 次，P50 / P100 单位 ms；合成地图 + 占位车型）：

| 场景 | 算法 | 路径距离 (m) | 行驶时间 (s) | 含等待的 ETA (s) | 可行性 | 首次规划 P50 / P100 (ms) | 重规划 P50 / P100 (ms) |
|---|---|---:|---:|---:|---|---:|---:|
| 窄巷拒收（C 类，`S3→G2`） | Dijkstra | 56.00 | 70.00 | 70.00 | 可行 | 0.022 / 0.063 | — |
| 窄巷拒收（C 类，`S3→G2`） | A\* | 56.00 | 70.00 | 70.00 | 可行 | 0.028 / 0.049 | — |
| 窄巷拒收（C 类，`S3→G2`） | D\* Lite | 56.00 | 70.00 | 70.00 | 可行 | 0.075 / 0.263 | — |
| 转角扫掠拒收（C 类，`S1→G3`） | Dijkstra | 54.00 | 67.50 | 67.50 | 可行 | 0.021 / 0.190 | — |
| 转角扫掠拒收（C 类，`S1→G3`） | A\* | 54.00 | 67.50 | 67.50 | 可行 | 0.027 / 0.120 | — |
| 转角扫掠拒收（C 类，`S1→G3`） | D\* Lite | 54.00 | 67.50 | 67.50 | 可行 | 0.057 / 0.646 | — |
| 短堵 8 s → `WAIT`（B 类，`A2→G1`） | Dijkstra | 24.00 | 20.00 | 28.00 | 可行 | 0.013 / 0.202 | 0.025 / 0.203 |
| 短堵 8 s → `WAIT`（B 类，`A2→G1`） | A\* | 24.00 | 20.00 | 28.00 | 可行 | 0.010 / 0.079 | 0.014 / 0.065 |
| 短堵 8 s → `WAIT`（B 类，`A2→G1`） | D\* Lite | 24.00 | 20.00 | 28.00 | 可行 | 0.036 / 0.050 | 0.049 / 0.197 |
| 长堵 45 s → `DETOUR`（B 类，`A2→G1`） | Dijkstra | 32.00 | 40.00 | 40.00 | 可行 | 0.013 / 0.049 | 0.024 / 0.147 |
| 长堵 45 s → `DETOUR`（B 类，`A2→G1`） | A\* | 32.00 | 40.00 | 40.00 | 可行 | 0.009 / 0.083 | 0.014 / 0.021 |
| 长堵 45 s → `DETOUR`（B 类，`A2→G1`） | D\* Lite | 32.00 | 40.00 | 40.00 | 可行 | 0.035 / 0.063 | 0.049 / 0.167 |
| 全部巷道封堵 → `SAFE_HOLD`（B 类，`A2→G1`） | Dijkstra | — | — | — | 不可行 | 0.013 / 0.021 | 0.015 / 0.152 |
| 全部巷道封堵 → `SAFE_HOLD`（B 类，`A2→G1`） | A\* | — | — | — | 不可行 | 0.010 / 0.016 | 0.023 / 0.054 |
| 全部巷道封堵 → `SAFE_HOLD`（B 类，`A2→G1`） | D\* Lite | — | — | — | 不可行 | 0.035 / 0.056 | 0.057 / 0.114 |

三种算法在每个案例中返回相同的行驶时间与决策；一旦结果不一致，基准脚本会中止运行。完整数据见 [`latest.md`](benchmarks/results/latest.md) · [`latest.csv`](benchmarks/results/latest.csv) · [`latest.json`](benchmarks/results/latest.json)。

### 3.2 空间约束建模与“最短路被拒”案例

#### 支持的机器人车型（2027-02-18 Micron 说明会前为占位值）

| 车型 | 车体尺寸（宽 × 长） | 安全净距（单侧） | 速度上限 | 数据来源 |
|---|---|---|---|---|
| **Micron A 类（紧凑型）** | `0.60 m × 0.80 m` | `0.15 m` | `1.50 m/s` | 团队占位值，非 Micron 数据 |
| **Micron B 类（标准型）** | `0.80 m × 1.00 m` | `0.20 m` | `1.20 m/s` | 团队占位值，非 Micron 数据 |
| **Micron C 类（重载 / 宽体）** | `1.30 m × 1.70 m` | `0.25 m` | `0.80 m/s` | 团队占位值，非 Micron 数据 |
| *Yuki 扩展：`1×1` 单机* | `0.70 m × 0.65 m` | `0.20 m` | `1.20 m/s` | 当前演示示例 |
| *Yuki 扩展：`1×2` 双机* | `1.90 m × 1.65 m` | `0.20 m` | `1.05 m/s` | 当前演示示例 |

> 以上数值来自 [`micron_placeholder.json`](configs/robot_classes/micron_placeholder.json)，用于驱动 Python 规划器与基准测试。网页演示使用另一套地图和尺寸更大的 A/B/C 类占位车型（例如 B 类为 `1.15 m × 1.45 m`），其数据已导出为 [`web_demo.json` 地图](configs/maps/web_demo.json)与[车型](configs/robot_classes/web_demo.json)。CLI 指定这两个文件后，结果与网页的 Python 核心模式一致。

#### 核心可行性规则

1. **巷道净宽约束**：当且仅当 $W_{\text{aisle}}(e) \ge W_{\text{robot}} + 2 c_{\text{safe}}$ 时，边 $e$ 可通行。
2. **禁行区硬约束**：与静态/动态禁行多边形相交的节点或扫掠路段，会在展开前被剪除。
3. **转角扫掠包络约束**：在边 $e_1 \to e_2$ 的路口转弯处，所需扫掠直径 $D_{\text{turn}} = \sqrt{(W_{\text{robot}} + 2 c_{\text{safe}})^2 + (L_{\text{robot}} + 2 c_{\text{safe}})^2}$ 必须不超过 $\min(W_{\text{aisle}}(e_1), W_{\text{aisle}}(e_2))$（铰接/大型载荷则需通过多边形扫掠面积检查）。

#### 具体案例：几何最短路径被拒

两个案例均在 `sample_fab` 上使用占位 C 类车型，可用 CLI 复现：

- **巷道净宽**：`python -m planner.cli --robot class_c --start S3 --goal G2`
  - 几何最短路径（40.00 m）走 `1.35 m` 宽的捷径 `M2-M3`。C 类需要 $1.30 + 2 \times 0.25 = 1.80\text{ m}$ → **拒绝（`INSUFFICIENT_AISLE_WIDTH`）**。规划器返回 56.00 m 的可行路线。B 类只需 1.20 m，可以通过。
- **转角扫掠**：`python -m planner.cli --robot class_c --start S1 --goal G3`
  - C 类能直行通过 `2.40 m` 巷道，但 90° 拐角 `A2>A3>G3` 的扫掠直径为 $\sqrt{1.80^2 + 2.20^2} = 2.84\text{ m}$ → **拒绝（`SWEPT_TURN_VIOLATION`）**。规划器返回 54.00 m 的可行路线，而非 30.00 m 的最短路线。
- **网页演示**：[`simulation/index.html`](simulation/index.html) 中的预设 1 展示宽度案例，“紧转角拒因”与“禁行区拒因”按钮展示另外两种拒绝原因，使用网页演示自己的地图与占位车型。

### 3.3 动态障碍决策：等待还是绕行

当突发障碍堵住当前路段，且已知或假定清障时间为 $T_{\text{clear}}$ 时，Yuki 从机器人当前状态出发，按**预计到达时间（ETA）**评估两种策略：

$$T_{\text{wait}} = T_{\text{direct\_remaining}} + T_{\text{clear}}, \qquad T_{\text{detour}} = T_{\text{replan\_alternate}}$$

- **临界清障时间**：$T_{\text{clear}}^* = T_{\text{detour}} - T_{\text{direct\_remaining}}$
- **决策规则**：
  - 若 $T_{\text{clear}} \le T_{\text{clear}}^*$（且存在安全停靠区）：**原地等待（WAIT）**，清障后继续行驶。
  - 若 $T_{\text{clear}} > T_{\text{clear}}^*$（且存在可行绕行路线）：**立即绕行重规划（DETOUR）**。
  - 若不存在可行绕行路线，且封堵为永久或时长未知：**安全停靠并上报无可行路线（SAFE HOLD & ESCALATE）**。

| 场景 | 假定清障时间 $T_{\text{clear}}$ | 决策结果 | 决策依据 |
|---|---|---|---|
| 短时交会拥堵 | 短（$T_{\text{clear}} < T_{\text{clear}}^*$，如 `8 s`） | **等待** | 绕行路程更长且限速更低；等待能更早到达终点。 |
| 长时间设备维护封堵 | 长（$T_{\text{clear}} > T_{\text{clear}}^*$，如 `45 s`） | **绕行** | 虽然路径更长，绕行通道的 ETA 严格更短。 |
| 全部可行巷道封堵 | 未知 / 持续 | **安全停靠（`SAFE_HOLD`）** | 规划器明确报告约束违反，而不是退回不安全的方案。 |

### 3.4 计算耗时基准测试规范

为透明地满足现场速度评估要求：

- **计时隔离**：仅测量纯求解耗时（`time.perf_counter_ns()`），与地图渲染 / 界面刷新严格隔离。
- **统计口径**：**典型值 = 中位数（P50）**，**最坏值 = 观测最大值（P100）**，基于 $N \ge 100$ 次随机合法 `(起点, 终点)` 查询 + 障碍注入运行，并报告 CPU 型号、操作系统、Python/C++ 版本和地图规模（节点/边数或栅格数）。

**v0.1 实测结果**：合成地图与占位车型，每张地图 100 次随机查询，每次注入一处实时封堵，随机种子 2027。测试平台：Intel Core i9-14900HX、Windows 11、CPython 3.14.7。

| 测试集 | 地图规模 | 算法 | 首次规划典型 P50 (ms) | 首次规划最坏 P100 (ms) | 重规划典型 P50 (ms) | 重规划最坏 P100 (ms) | 展开节点 P50（首次 / 重规划） |
|---|---|---|---:|---:|---:|---:|---:|
| `sample_fab`（合成） | 21 节点 / 32 边 | Dijkstra | 0.014 | 0.113 | 0.019 | 0.035 | 18 / 30 |
| `sample_fab`（合成） | 21 节点 / 32 边 | A\* | 0.011 | 0.080 | 0.016 | 0.055 | 5 / 11 |
| `sample_fab`（合成） | 21 节点 / 32 边 | D\* Lite | 0.043 | 0.132 | 0.088 | 2.090 | 11 / 16 |
| `synthetic_grid_30x30`（合成） | 900 节点 / 1740 边 | Dijkstra | 1.142 | 4.195 | 0.426 | 2.842 | 1378 / 502 |
| `synthetic_grid_30x30`（合成） | 900 节点 / 1740 边 | A\* | 0.406 | 4.710 | 0.130 | 4.481 | 280 / 86 |
| `synthetic_grid_30x30`（合成） | 900 节点 / 1740 边 | D\* Lite | 1.362 | 8.861 | 0.289 | 5.561 | 428 / 42 |
| Micron 官方晶圆厂地图（说明会后） | `[说明会后确定]` | — | `[待定]` | `[待定]` | `[待定]` | `[待定]` | `[待定]` |

- **不计入求解耗时**：每张地图、每个车型只需构建一次约束图，耗时 P50 为 3.2 ms（`sample_fab`）和 38.9 ms（900 节点网格），单独统计。
- P100 为单次观测最大值，受系统抖动影响，每次运行都会变化。
- 网页演示显示的是浏览器内或本地 Python 核心的单次求解耗时，与本表无关。

### 3.5 Corridor-ALT A\* 大图加速（已合入 main）

[`corridor_alt.py`](planner/algorithms/corridor_alt.py) 把无分叉的长巷道收缩成一条边，合并转向选择相同的状态，再用 ALT 地标下界引导 A\*。结果仍为精确最优：基准中的每次查询都与 Dijkstra 比对（误差 < 1e-9 s），路线逐条通过约束复检。封堵只会增大真实行驶时间，因此重规划时无需重算地标表。

| 地图（合成） | 节点 / 边 | 首次 P50：A\* / Corridor-ALT (ms) | 首次加速比 | 重规划 P50：A\* / Corridor-ALT (ms) | 重规划加速比 | 平均展开减少（首次 / 重规划） |
|---|---|---:|---:|---:|---:|---:|
| `sample_fab` | 21 / 32 | 0.0143 / 0.0311 | **0.46×** | 0.0163 / 0.0277 | **0.59×** | 51.9% / 58.9% |
| `medium_fab` | 98 / 143 | 0.0399 / 0.0473 | **0.84×** | 0.0374 / 0.0354 | **1.06×** | 68.8% / 83.1% |
| `synthetic_grid_30x30` | 900 / 1740 | 0.3202 / 0.1578 | **2.03×** | 0.1003 / 0.0902 | **1.11×** | 85.5% / 75.6% |
| `fab_1200` | 1174 / 1226 | 0.2893 / 0.0771 | **3.75×** | 0.2233 / 0.0581 | **3.84×** | 97.5% / 96.0% |
| `fab_3600` | 3638 / 3815 | 1.2284 / 0.1729 | **7.11×** | 0.4996 / 0.0924 | **5.41×** | 98.4% / 96.9% |

- **小图不领先**：`sample_fab` 首次规划只有 A\* 的 0.46×，`medium_fab` 为 0.84×，因为每次查询都有固定开销。同机连续三次运行的首次规划加速比范围：`sample_fab` 0.42–0.46×，`medium_fab` 0.81–0.85×，`fab_3600` 7.1–8.0×。模块交付时的另一次记录为 0.42× 和 0.76×。因此默认算法仍是 A\*。
- **地图边界**：`fab_1200` 与 `fab_3600` 是为长巷道结构生成的合成占位图，正是走廊收缩最擅长的情形，不代表 Micron 官方布局。没有走廊的 30×30 网格更能反映一般情况，重规划 P50 与 A\* 接近（三次运行 0.99–1.22×）。
- **不计入求解耗时**：每张图、每个车型需要离线构建一次走廊索引（`fab_3600` 为 39.2 ms），另需构建共享约束图（同图 2.2 s）。
- 每图 100 次查询，每次重复 3 遍，随机种子 2027，测试平台同第 3.4 节。计时口径与第 3.4 节的脚本不同，两表数字不要混用。完整 P50 / P95 / P100：[`speed_ace.md`](benchmarks/results/speed_ace.md)。

**自适应 `auto`**（[`adaptive.py`](planner/algorithms/adaptive.py)）：节点少于 128 个或可收缩走廊不足时选 A\*，否则选 Corridor-ALT。下表为 P50，每格为 `auto` / A\*：

| 地图（合成） | 节点 / 边 | `auto` 选择 | 热查询首次 (µs) | 首次加速比 | 热查询重规划 (µs) | 冷启动首次 (ms) |
|---|---|---|---:|---:|---:|---:|
| 小图 `sample_fab` | 21 / 32 | A\* | 20.00 / 20.48 | 1.02× | 21.95 / 22.05 | 0.029 / 0.030 |
| 密集网格 30×30 | 900 / 1740 | A\* | 475.73 / 461.65 | **0.97×** | 140.62 / 137.15 | 0.783 / 0.908 |
| 中型走廊图 | 263 / 272 | Corridor-ALT | 48.65 / 93.83 | **1.93×** | 54.17 / 154.10 | 1.451 / 0.372 |
| 大图 `fab_3600` | 3638 / 3815 | Corridor-ALT | 148.50 / 1538.45 | **10.36×** | 97.35 / 610.00 | 33.274 / 1.563 |

- **密集网格没有收益**：`auto` 的热查询首次 P50 比直接调用 A\* 高 3.05%，逐查询配对差的中位数为 +0.38 µs。充分预热后，直接指定 Corridor-ALT 在这张图上更快（225.53 µs），但其冷启动约 114 ms。
- **冷启动更慢**：中、大图首次使用要构建走廊索引，耗时明显高于 A\*（见表中最后一列，不含建图）。只查询一次时应直接用 A\*。
- **复测波动**：整合后在同一台机器复测，大图首次加速比为 9.26×，中图为 2.03×，密集网格的差值为 −1.4%。四张图上与 Dijkstra 的 ETA 误差均为 0。
- 每图 120 次查询、8 轮配对，种子 2027，仅用 A 类车型，因此与上表数字不可混用。复现：`python -m tests.test_adaptive_planner --benchmark`。

### 3.6 三大特色与物理感知仿真（已合入 main）

以下模块是纯软件仿真，**没有接入 CLI、本地接口或默认求解流程**，也不影响 A/B/C 三类车型的结果。载荷、摩擦系数、传感器噪声和车体参数均为合成假设，未经实机标定。

| 模块 | 仿真场景 | 实测结果 |
|---|---|---|
| 编队选择 [`formation.py`](planner/formation.py) | `sample_fab`，`S1→G1`，载荷 0.3 / 2 / 4 kg | 依次选择 `1×1` / `1×2` / `2×2`；直行需 1.10 / 2.30 / 2.40 m，90° 转弯需 1.521 / 3.081 / 3.538 m |
| 托盘平衡规划 [`balance_planner.py`](planner/balance_planner.py) | `1×1`，`sample_fab` `S1→M2` | 行驶时间 24.43 → 27.52 s（+12.6%）；峰值横向加速度 1.50 → 0.35 m/s²，等效倾角 8.70° → 2.04° |
| 走廊护栏 [`corridor_guard.py`](planner/corridor_guard.py) | 0.8 m/s 行驶，2.0 m 外突现障碍，含指令延迟 | 50 帧全部在预期路线内，停车后剩余间距 0.34 m；障碍直接闯入车体包络时无法避免违规（该用例在线率 75%） |
| 托盘控制 [`hosmc_controller.py`](planner/hosmc_controller.py) | 急弯 + 加载 + 湿滑地面，PID / SMC / HOSMC | 峰值倾角 0.356° / 0.077° / 0.064°；力矩总变差 6.46 / 69.14 / 30.21 N·m |
| 检滑与融合 [`sensor_fusion.py`](planner/sensor_fusion.py) | 1000 帧直巷，中途右轮打滑 | 真实在线率：仅轮速 36.9%，融合陀螺仪与扫描 100%；最大真实偏移 2.611 m / 0.006 m；打滑后 70 ms 报警 |

- HOSMC 的力矩变化比 SMC 小，但仍明显大于 PID；20 个随机种子下其峰值倾角为 0.060–0.098°，与 SMC（0.072–0.084°）重叠，因此不能说它在每次运行中都优于 SMC。
- 护栏本身不调用等待/绕行决策：备选路线由调用方提供，并且只在路口静止时切换。两者的联动由下方的耦合流程完成。
- 融合方案在 20 个随机种子下真实在线率均为 100%，最大偏移 0.011 m。这是单一合成场景的结果，不是安全保证。
- 复现：`python -m benchmarks.signature_metrics`；护栏数据由 [`test_signature_features.py`](tests/test_signature_features.py) 断言。完整论证见[三大特色论证报告](docs/reports/signature-differentiators.md)与[硬件感知闭环技术白皮书](docs/reports/hardware-aware-closed-loop.md)（白皮书的性能数据采自 Sprint 3 基线 `c7d4537`，模块状态已更新至 Sprint 4）。

**Sprint 4 新增模块**（同样未接入 CLI、本地接口与网页演示）：

| 模块 | 内容 | 验证与边界 |
|---|---|---|
| 软件耦合流程 [`coupled_pipeline.py`](planner/coupled_pipeline.py) | 把编队、平衡规划、定位不确定度、走廊护栏与等待/绕行决策串成一个流程：定位变差时加大净距并重新选路，扫描到入侵时触发等待、绕行或 `SAFE_HOLD` | [9 项端到端测试](tests/test_multi_scenario_e2e.py)，全部为合成场景；只在路口静止时重新派发路线 |
| 软件协议层 [`hil_protocol.py`](planner/hil_protocol.py) | 运动指令与底盘遥测的 CRC-16 二进制帧、流式解码与看门狗；超时、急停或传感器超限进入 `SAFE_HOLD`，须显式复位 | 软件协议层与故障注入测试，[49 项](tests/test_hil_protocol.py)。只使用合成字节，未连接真实底盘，不代表硬件在环验证或安全认证，也不保证硬实时 |
| 几何包络 [`geometry_envelope.py`](planner/geometry_envelope.py) | 直角弯所需净宽与抗倾覆限速。A / B / C 类按最优转弯半径需 1.055 / 1.389 / 2.110 m，现有外接圆模型为 1.421 / 1.844 / 2.843 m | [31 项测试](tests/test_geometry_envelope.py)。车型尺寸、质量与重心均为占位参数；半径偏大时所需净宽反而更大，不能据此放宽现有判定；模块不检查摩擦，限速必须与 `corner_limits` 的打滑限速取较小值 |

**Sprint 5 新增：可选 MuJoCo 阶段 1 刚体对照**（[说明与复现](simulation/mujoco/README.md)）。必跑软件不依赖 MuJoCo。下表为 MuJoCo 4.2.0、2 ms 步长、100 Hz 控制下三个评测种子的均值：

| 控制器 | 峰值滚转 (°) | 尾段平均误差 (°) | 托盘力矩总变差 (N·m) |
|---|---:|---:|---:|
| PID | 0.4606 | 0.0395 | 13.350 |
| 一阶 SMC | 0.2969 | 0.0765 | 412.472 |
| HOSMC | 0.2856 | 0.0468 | 148.698 |
| 轻量 PPO | 0.7100 | 0.0281 | 3.598 |

- HOSMC 峰值滚转最低，力矩总变差比一阶 SMC 低 63.9%。轻量 PPO 尾段误差最低、力矩最平稳，但峰值滚转最高。
- 边界：单一 6 s 合成场景；湿滑按时间切换，载荷固定且托盘只有滚转自由度，碰撞仅作扰动，物理参数待实车标定。这些数字与上文纯 Python 仿真的场景不同，不可混用。

**阶段 1.5 增补：规划闭环、空间湿滑区与 Blender 5.3.1 OptiX 纯视觉实证**（[说明与复现](simulation/mujoco/README.md)）。在 `sample_fab.json` 南侧摘录（`A1 → A2 → A3 → A4` 与 `A2 → P1 → P2 → A3`）接入仓库 `auto` 规划器与 MuJoCo 4.2.0 双轮闭环，湿滑区改为共面空间地坪块（`μ = 0.65 → 0.25 → 0.65`，含左右轮跨区承载实测），并回归 `45 s` 长封路绕行（`A2 → P1 → P2 → A3 → A4`，46.48 s 抵达）与 `2 s` 短封路等待（停车位移 0.013 m，24.19 s 抵达）；9 次绕行与 1 次等待均抵达且障碍/墙接触计数为 0。下表为长封路绕行三评测种子（41 / 73 / 101）均值：

| 托盘控制器 | 抵达 (s) | 终点误差 (m) | 路径 RMSE (m) | 滚转峰值 (°) | 滚转 MAE (°) | 力矩 TV (N·m) |
|---|---:|---:|---:|---:|---:|---:|
| PID | 46.61 | 0.0181 | 0.1343 | 0.2029 | 0.0441 | 91.08 |
| HOSMC | 46.58 | 0.0169 | 0.1335 | 0.2415 | 0.0483 | 1177.05 |
| PPO | 46.61 | 0.0186 | 0.1333 | 0.3833 | 0.0427 | 19.12 |

- 配套脚本 [`render_blender_cleanroom.py`](simulation/mujoco/render_blender_cleanroom.py) 直接消费 60 Hz 物理位姿流（渲染端零二次物理求解），已在仓库外使用 Blender 5.3.1 OptiX 渲染 13 s 雪白洁净室 3D 实证片与 3 张 1080p 关键帧。
- 边界：仅覆盖合成地图南侧摘录、单一闭塞与两种清障时长；载荷固定于单滚转轴托盘，物理参数待实车标定，5 Hz 位姿修正与清障估计基于仿真状态及已知几何；Blender 场景外观与叠字为展示几何，大体积视频与 PNG 帧存于仓库外。

**阶段 2 增补：可选 ROS 2 Jazzy 拓扑规划桥接**（[说明与复现](simulation/ros2_bridge/README.md)）。在 [`simulation/ros2_bridge/`](simulation/ros2_bridge/README.md) 新增纯标准库适配层（[`bridge_core.py`](simulation/ros2_bridge/bridge_core.py)）与延迟加载的 ROS 2 Jazzy 节点（[`yuki_planner_node.py`](simulation/ros2_bridge/yuki_planner_node.py)），直接复用仓库 `auto` 规划器与 Wait-vs-Detour 决策；必跑软件与纯标准库测试不依赖 ROS 2。在 WSL2 Ubuntu 24.04.5（ROS 2 Jazzy `rclpy` 7.1.13 + Fast DDS 2.14.7，`127.0.0.1` 隔离 UDP 回环）上，针对 `sample_fab.json` 合成地图与占位车型实测 `/yuki/goal_pose`、`/yuki/blocked_edges`、`/yuki/plan`、`/yuki/decision_status` 与 `/yuki/cmd_vel`：通过目标规划（`CONTINUE`）、8 s 短封等待（`WAIT`，空路径与零速）、45 s 长封绕行（`DETOUR`，`A2 → P1 → P2 → A3 → A4 → G1`）、空快照解除恢复（`CONTINUE`）、3 s 预览超时回零与非法 JSON 拦截（`INVALID_INPUT`）。全套 318 项单测在五组环境下均 0 失败（无可选依赖离线必过 304 项 / 14 跳过；含 MuJoCo 317 项过 / 1 跳过；WSL2 Jazzy 305 项过 / 13 跳过）。

- 边界：当前采用固定拓扑起点（`start_node` 与可选 `arrived_from` 运行期间固定）与本机回环，未接入动态定位或轨迹跟踪；`/yuki/cmd_vel` 仅作限时开环仿真预览且禁止重映射，严禁接入实体底盘；**Nav2 行为树插件对接与实车联调仍待完成**，测试未测量控制精度、规划性能或生产安全指标。

---

## 4. 原创增量、底座复用边界与许可说明

### 4.1 原创增量与底座复用边界声明

`Yuki` 从队长个人的双轮腿机器人项目中选取部分公开设计资料作为可选硬件参考；**NAISC 2027 的全部路径规划软件、约束模型、基准测试与晶圆厂可视化均为本次比赛原创开发**：

| 范畴 | 包含内容 | 归属界定 |
|---|---|---|
| **NAISC 2027 比赛原创增量** | 独立路径规划器（`planner/`）、Micron 三类车型配置与地图适配器（`configs/`）、多算法与速度基准套件（`benchmarks/`）、晶圆厂 2D 交互演示（`simulation/index.html`）、等待/绕行与转角扫掠逻辑、比赛文档与幻灯片（`docs/NAISC-2027-Micron-开发计划.md`、`docs/presentation/`）。 | **`Yuki` 为 NAISC 2027 原创** |
| **个人机器人底座复用** | 历史机械 CAD（`hardware/cad/solo-r3-dd/`、`solo-r41-dd/`）、PCB 评审文件（`hardware/pcb/`）、早期固件评估（`firmware/platformio-eval/`）、早期模块化企划与协议笔记（`docs/方案企划.md`、`docs/protocol/`）。 | **复用的参考底座（仅用于可选的硬件展示层）** |

### 4.2 开源许可证与合规

- **NAISC 合规要求**：使用的所有第三方库、代码与素材必须采用 OSI 认可且无商业使用限制的许可证（如 **MIT**、**Apache-2.0**、**BSD-3-Clause**）。
- **上游署名**：保留于 [`licenses/mini-wheel-foot-robot-MIT.txt`](licenses/mini-wheel-foot-robot-MIT.txt)（MIT 许可证）。
- **根目录许可证【待仓库所有者确认】**：建议在根目录添加 **MIT**（或 **Apache-2.0**）许可的 `LICENSE` 文件，覆盖本仓库全部 NAISC 2027 原创代码与文档。

---

## 5. 系统能力、工具栈、数据来源与已知局限

- **当前能力**：带 CLI 的 Python 规划器，支持任意起终点查询、三种算法、带拒绝原因的巷道宽度 / 禁行区 / 转角扫掠检查、等待/绕行决策与 P50/P100 基准测试；供网页调用的本地 JSON 接口；航向 A\* 与风险加权决策原型；可选的 Corridor-ALT A\* 与自适应 `auto`；编队、托盘平衡、走廊护栏、托盘控制与检滑融合的纯软件仿真及其耦合流程；软件协议层与几何包络模块；中英双语离线/在线 2D 演示，支持实时起终点、障碍注入、算法对比与 `1×1 / 1×2 / 2×2` 回放。
- **核心技术栈**：Python 3.11+（规划器、基准与测试仅使用标准库；在 CPython 3.14 上开发与测试）、HTML5 Canvas / 原生 JS（零依赖离线可视化）、可选 ROS 2 Jazzy 拓扑规划桥接（本机回环已实测，Nav2 行为树与实车联调待完成）。
- **数据来源**：
  - 规划器、基准测试与网页演示使用**合成的晶圆厂巷道与示例机器人尺寸**，均明确标注为占位数据。
  - 官方晶圆厂布局、3 类机器人车型与评测案例将在 **2027-02-18 Micron 赛题说明会**发布后接入。
- **已知局限**：
  1. 网页演示默认运行内置 JavaScript 求解器，并计入转弯时间；切换到 Python 核心后，结果来自本地服务，ETA 不含转弯时间，因此两种模式的 ETA 和路线可能不同。本地服务加载的地图或车型与网页不一致时，网页会提示并回退到内置求解器。官方三类车型配置待说明会发布。起点和终点必须是地图节点，不支持自由坐标。
  2. 多智能体动态交通拥堵（车队级 MAPF）不在初始范围内，除非 Micron 说明会另有要求；当前聚焦于面对动态障碍的单次查询 / 单编队实时规划。
  3. 清障时间 $T_{\text{clear}}$ 作为显式的场景参数 / 敏感性输入处理，不从历史晶圆厂遥测数据预测（除非官方题包提供遥测数据）。
  4. 实体双机硬件集成（`1×2`）取决于台架安全验证，不会阻塞软件交付物。
  5. 第 3.6 节的特色模块只在合成场景中验证，未做实机标定。耦合流程已在软件仿真中联动规划决策，但没有接入 CLI、本地接口与网页演示。
  6. 网页中的 `2×2` 编队只由内置求解器支持，其占位尺寸（`2.10 m × 2.10 m`，净距 `0.22 m`）与 Python 模块（`2.00 m × 2.20 m`，净距 `0.20 m`）不同，数字不可直接比较。

---

## 6. 队友快速上手、角色分工与里程碑

### 6.1 快速上手

```bash
# 1. 克隆仓库
git clone https://github.com/miemiess/Yuki-Robot.git
cd Yuki-Robot

# 2. 打开现有的零依赖 2D 交互演示
# 用任意现代浏览器（Chrome / Edge / Safari）直接打开 simulation/index.html，
# 或访问：https://miemiess.github.io/Yuki-Robot/?lang=zh
```

**Python 规划器与基准测试**（Python 3.11+，无需安装任何依赖），在仓库根目录运行：

```bash
# 3. 任意起终点 + 指定车型规划
python -m planner.cli --map configs/maps/sample_fab.json --robot class_b --start S1 --goal G4

# 4. 查看最短路被拒原因（中文输出）
python -m planner.cli --robot class_c --start S1 --goal G3 --lang zh

# 5. 封堵巷道并比较等待与绕行
python -m planner.cli --robot class_b --start A2 --goal G1 --arrived-from A1 --block-edge A2-A3 --clearing-time 45 --algo dstar_lite

# 6. 启动本地接口，再打开 simulation/index.html 并点击“Python Core”
python -m planner.server

# 7. 运行全部测试
python -m unittest discover -s tests -v

# 8. 基准测试，输出到已被 git 忽略的目录
python -m benchmarks.run_all --runs 100 --export benchmark-results/latest.csv

# 9. Corridor-ALT 测速与特色仿真数据（输出到终端）
python -m benchmarks.benchmark_speed_ace
python -m benchmarks.signature_metrics

# 10. 自适应 auto 测速（约 1–2 分钟）与仓库门禁
python -m tests.test_adaptive_planner --benchmark
python scripts/repo_guard.py
```

- 车型：`class_a`、`class_b`、`class_c`、`yuki_1x1`、`yuki_1x2`。算法：`dijkstra`、`astar`（默认）、`dstar_lite`、`corridor_alt`、`auto`，通过 `--algo` 或 `--algorithm` 指定。添加 `--json` 可获得机器可读输出。
- 退出码：`0` 找到路线，`1` 无可用路线或 `SAFE_HOLD`，`2` 输入无效。
- 不加 `--export` 时，基准测试会覆盖 `benchmarks/results/` 中已提交的文件。仅在确实要更新发布数据时这样做，并同步更新第 3.1 与 3.4 节。

### 6.2 角色分工建议（3–5 人）

| 角色方向 | 负责范围 | 建议认领（`LUCA / ZOEY / YUCHEN / AIKO`） |
|---|---|---|
| **1. 规划算法与基准** | 图/栅格引擎、Dijkstra / A\* / D\* Lite、转角扫掠约束、等待/绕行逻辑、耗时基准 | `[待定]` |
| **2. 地图接入与交互可视化** | Micron 地图与三类车型导入、实时点选起终点、障碍注入界面、拒绝/决策解释器 | `[待定]` |
| **3. 测试验证、文档与答辩** | 边界场景、干净环境评审预演、8 项交付物核对清单、答辩幻灯片与 README 同步 | `[待定]` |
| **4. ROS 2 与实机演示**（可选 / 第 4–5 名成员） | ROS 2 规划节点封装、RViz2 闭环、Solo R4.1 DD 单/双底盘台架验证 | `[待定]` |

> **任务拆解与认领清单**：[`docs/NAISC-2027-Micron-任务拆解与分工清单.md`](docs/NAISC-2027-Micron-任务拆解与分工清单.md)（A–F 类任务、依赖关系、验收口径与“现在可立即做”速查表）

### 6.3 关键里程碑（2027 年 2 月–5 月）

> 详细的内部周计划见 [`docs/NAISC-2027-Micron-开发计划.md`](docs/NAISC-2027-Micron-开发计划.md)

| 时间节点 | 里程碑目标 | 验收标准 |
|---|---|---|
| **现在 – 2027-02-07**（官方报名截止） | 团队报名 + 独立 Python 规划器 v0.1 + 三算法原型 | 在 **2027-02-07 12:00 SGT** 前完成官方报名；CLI 与演示支持任意查询、Dijkstra/A\*/D\* Lite 对比及合成晶圆厂地图上的计时脚本。 |
| **2027-02-18**（官方说明会） | **合作伙伴见面会 / Micron 赛题说明会** | 接入官方晶圆厂地图、**3 类官方机器人**、约束规格、清障时间规则，并确认现场评审与提交评分标准。 |
| **2027-02-19 – 2027-03-28** | 按官方规格完成全功能冻结与交付包 v1.0 | 3 类官方车型全部通过现场任意查询；完成“最短路被拒”与等待/绕行案例文档；导出典型/最坏计算基准；队友干净机器测试通过。 |
| **2027-03-29 – 2027-05-09** | 优化、压力测试与可选的 ROS 2 / 底盘展示 | 重规划速度调优完成；对可选的实体 `1×1` / `1×2` 机器人演示做最终取舍决定（**2027-05-09**）。 |
| **2027-05-10 – 2027-05-27** | 冻结与现场评审彩排 | 离线演示包、备用笔记本、幻灯片（`docs/presentation/`），以及 ≥2 次冷启动模拟评审彩排，代码与幻灯片数字一致。 |
| **2027-05-28 – 2027-05-29**（官方总决赛） | **NAISC 2027 总决赛展示** | 3 类 Micron 车型现场任意起终点查询、现场障碍重规划与速度检验，外加 Yuki 模块化运输扩展展示。 |

---

## 相关链接

- [NAISC 2027 官方网站与参赛资格](https://naisc.aisingapore.org/#eligibility)
- [NAISC 2027 官方时间表](https://naisc.aisingapore.org/#timeline)
- [Yuki 详细开发计划](docs/NAISC-2027-Micron-开发计划.md)
- [Yuki Micron 赛道任务拆解与分工清单](docs/NAISC-2027-Micron-任务拆解与分工清单.md)
- [Yuki 开发日志](docs/DEVLOG.md)
- [仓库协作指引 AGENTS.md](AGENTS.md)
- [可选 MuJoCo 阶段 1 / 1.5 刚体对照与规划闭环](simulation/mujoco/README.md)
- [可选 ROS 2 Jazzy 阶段 2 拓扑规划桥接](simulation/ros2_bridge/README.md)
