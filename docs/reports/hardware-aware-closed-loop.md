# Yuki Phase 2 旗舰技术白皮书：硬件物理感知四层闭环与极速寻路架构 | Hardware-Aware Closed-Loop & High-Speed Pathfinding Whitepaper

> **适用赛道 / Track**：NAISC 2027 · Local Track 03（Micron Technology 美光赛道）<br>
> **目标读者 / Audience**：NAISC 2027 Micron Track Technical Judges & Engineering Reviewers<br>
> **仓库代码基线 / Code Baseline**：第 2–5 章的性能与仿真数据采自 Sprint 3 基线 `c7d4537`；模块状态、测试数量与实现边界已更新至 Sprint 4 整合版本（纯 Python 3.11+ 标准库零第三方依赖）<br>
> **实测复验状态 / Verification Status**：`py -m unittest discover -s tests` **288 / 288 项测试全部通过**（Sprint 3 为 195 项，Sprint 4 新增 93 项；CPython 3.11.9、3.12.10、3.14.7 均已在 Windows 上实跑）；全部性能与仿真数据均可由仓库脚本一键复现<br>
> **诚实性边界声明 / Placeholder Notice**：截至 2027-02-18 Micron Challenge Briefing 前，本文引用的全部厂区地图、3 类 Micron 车型、Yuki 编队尺寸、地坪摩擦系数与传感器噪声参数均为**合成占位数据（Synthetic Placeholders）**，且 Layer 3–4 闭环为**纯软件确定性仿真**，不替代实机标定与安全认证<br>
> **关联仓库文档 / Related Docs**：[项目总企划与技术路线](../NAISC-2027-Micron-项目总企划与技术路线.md) · [系统架构与数据流](../architecture-and-dataflow.md) · [三大差异化特色论证](signature-differentiators.md) · [Corridor-ALT 测速基准](../../benchmarks/results/speed_ace.md) · [三算法基线汇总](../../benchmarks/results/latest.md) · [系统能力与局限](system-overview-and-limitations.md) · [2/18 说明会提问清单](../briefing-questions-2027-02-18.md)

---

## Bilingual Executive Summary | 中英双语执行摘要

### English Executive Summary

**Yuki** is a standalone, zero-dependency Python pathfinding and hardware-aware closed-loop simulation framework built for **NAISC 2027 Local Track 03 (Micron Technology)**. To align engineering effort strictly with the three official judging criteria—*Algorithmic Novelty & Soundness*, *Live Calculation Speed*, and *Presentation & Visualisation*—the project enforces an uncompromising **70 / 20 / 10 Gold-Medal Strategy**:

- **70% Core Pathfinding & Live Replanning (Mandatory Baseline First)**: Built on an exact heading-aware spatial constraint graph (`PlanningGraph`) serving Micron's three fixed robot classes (`Class A / B / C`) with zero third-party runtime dependencies. On top of exact parity across `Dijkstra`, `Time-Weighted A*`, and `D* Lite`, Sprint 3 introduced **Corridor-Contracted ALT A\*** (`corridor_alt`), which merges straight fab aisles into hub-to-hub corridor moves and applies dynamically safe Farthest-Point Landmark bounds. Across synthetic fab topologies with long corridors (`fab_1200`: 1,174 nodes; `fab_3600`: 3,638 nodes), `corridor_alt` preserves exact optimality (`< 1e-9 s` error vs. Dijkstra, zero constraint violations) while reducing expanded states by **97.5%–98.4%** (initial) and **96.0%–96.9%** (replan), achieving **7.11× initial** and **5.41× replan P50 speedups** over `A*` on `fab_3600` (`0.1729 ms` / `0.0924 ms` pure solve time) without recomputing landmark tables after blockages.
- **20% Hardware Physics-Aware 4-Layer Closed-Loop Moat (Pure-Software Verification)**: Rather than building distracting physical hardware for a software track, Yuki encodes real semiconductor wafer-handling physics into orthogonal, toggleable software modules:
  1. **Modular Multi-Robot Formations** (`1×1 / 1×2 / 2×2` parametric envelopes) strictly decoupled from Micron's fixed `Class A / B / C`;
  2. **Absolute Tray Balance Planning** (`BalancePlanner`), cutting peak lateral acceleration from `1.500` to `0.350 m/s²` and equivalent wafer-tray tilt from `8.70°` to `2.04°` at `+12.6%` (`sample_fab`) / `+4.8%` (`medium_fab`) travel-time overhead;
  3. **Super-Twisting Second-Order HOSMC & IMU/Wheel-Odometry Slip Detection**, lowering peak tray roll to `0.0639°` (vs. `0.3559°` PID) and cutting torque total variation by **56.3%** relative to first-order SMC (`30.21` vs. `69.14 N·m`), while flagging a 14% wet-epoxy wheel slip within **`70 ms`**;
  4. **Periodic Scan Calibration & Expected-Route Corridor Guardrail**, compressing lateral localization uncertainty $\sigma_{\text{loc}}$ from `0.0321 m` to `0.0064 m` (tightening $3\sigma$ clearance inflation from `0.2964 m` to `0.2191 m`), raising true on-route compliance through a wet patch from **`36.9%` to `100.0%`** (peak true drift `2.6112 m` → `0.0060 m`), and enforcing bounded-latency braking (`0.3415 m` stop margin from `0.8 m/s` at `2.0 m` obstacle range).
- **10% Visualisation & Technical Defense**: Zero-CDN offline 2D interactive visualiser backed by optional local HTTP bridge (`planner/server.py`) and 288 reproducible unit tests (`288 / 288` passing; 195 at the Sprint 3 baseline).

**Engineering Honesty & Boundaries**: All current benchmarks and closed-loop replays use synthetic placeholder maps, robot classes, and friction/noise assumptions prior to the **2027-02-18 Micron Challenge Briefing**. On small graphs (`sample_fab`: 21 nodes; `medium_fab`: 98 nodes), `corridor_alt` is intentionally documented as slower than plain `A*` (`0.46×` and `0.84×` initial P50) due to fixed per-query setup overhead; therefore `astar` remains the default. Sprint 4 added an optional router (`--algo auto`) that picks `astar` or `corridor_alt` from the map structure; its thresholds still need profiling on the official maps. Sprint 4 also added `coupled_pipeline.py`, which couples formation, balance planning, localization uncertainty, the corridor guard and Wait-vs-Detour in software simulation. It is not connected to the CLI, the local API or the web demo, dispatches new routes only while stopped at a junction, and does not include the HOSMC controller or the slip alarm. Official spec ingestion and those remaining links are scoped for the post-briefing phase.

---

### 中文执行摘要

**Yuki** 是面向 **NAISC 2027 Local Track 03（Micron Technology 美光赛道）** 构建的纯 Python 零第三方依赖实时路径规划与硬件物理感知闭环仿真架构。为将研发算力精准对齐官方三大评审标准（**算法新颖性与严谨性**、**现场计算速度**、**展示与可视化**），项目严格执行 **「70 / 20 / 10」金奖战略**：

- **70% 核心寻路与实时重规划（官方基线优先）**：基于带入边朝向的空间约束图（`PlanningGraph`）100% 优先保障美光 3 类固定车型（`Class A / B / C`），在 `Dijkstra`、`Time-Weighted A*`、`D* Lite` 严格同源一致的基础上，Sprint 3 合入 **Corridor-Contracted ALT A\***（`corridor_alt`）——将晶圆厂长直巷道收缩为枢纽间走廊宏移动，并叠加动态加障下 100% 保持可采纳性的最远点地标三角不等式下界。在合成长廊晶圆厂大图（`fab_1200` 1,174 节点、`fab_3600` 3,638 节点）上，`corridor_alt` 与 Dijkstra 误差 `< 1e-9 s`、全部路线零违规，同时将搜索展开节点压缩 **97.5%–98.4%**（首算）与 **96.0%–96.9%**（重规划），在 `fab_3600` 上相对 `A*` 取得 **7.11× 首算**与 **5.41× 重规划 P50 加速比**（纯求解中位耗时 `0.1729 ms` / `0.0924 ms`），且突发封堵后无需重算地标表。
- **20% 硬件物理感知四层闭环护城河（纯软件仿真验证）**：不在纯软件赛道盲目搭建实机，而是将晶圆厂精密搬运的真实动力学约束抽象为与官方基线严格正交、可独立开关的软件模块：
  1. **多车模块化编队参数化**（`1×1 / 1×2 / 2×2`），与官方 `Class A / B / C` 配置零污染；
  2. **托盘绝对平衡规划器**（`BalancePlanner`），仅以 `+12.6%`（`sample_fab`）/ `+4.8%`（`medium_fab`）的行驶时间增量，将峰值横向加速度由 `1.500` 压降至 `0.350 m/s²`，等效托盘倾角由 `8.70°` 压降至 `2.04°`；
  3. **Super-Twisting 二阶高阶滑模控制（HOSMC）与 IMU/轮速差检滑**，将急弯加载湿滑工况的峰值托盘倾角压至 `0.0639°`（PID 为 `0.3559°`），力矩总变差较一阶 SMC 降低 **56.3%**（`30.21` vs. `69.14 N·m`），并在湿滑地坪发生 14% 轮速损失后 **`70 ms`** 内完成去抖检滑报警与摩擦/车速降额；
  4. **激光/视觉周期校准与预期线路安全走廊硬护栏**，通过 5 Hz 周期校准将横向定位标准差 $\sigma_{\text{loc}}$ 从 `0.0321 m` 压至 `0.0064 m`（$3\sigma$ 膨胀后单侧净距从 `0.2964 m` 收紧至 `0.2191 m`），将湿滑直巷真实在线率由仅轮速里程计的 **`36.9%` 提升至 `100.0%`**（最大真实偏移 `2.6112 m` → `0.0060 m`），并在 150 ms 指令延迟下实现 `0.8 m/s` 突障平稳刹停（剩 `0.3415 m` 间距）。
- **10% 交互可视化与现场答辩**：零 CDN 单文件离线 2D 交互界面配合可选本地 Python 桥接服务（`planner/server.py`）与 **288 / 288 项**全绿自动化单测（Sprint 3 基线为 195 项）。

**严谨诚实的工程边界声明**：本文全部地图、3 类 Micron 车型与动力学/传感参数均为 **2027-02-18 官方说明会前的合成占位数据**。我们如实保留并剖析 `corridor_alt` 在小图（`sample_fab` 21 节点、`medium_fab` 98 节点）上因固定查询开销而慢于 `A*`（首次 P50 `0.46×` / `0.84×`）的实测事实，故当前默认求解器仍为 `astar`。Sprint 4 新增可选的 `--algo auto`，按地图结构在 `astar` 与 `corridor_alt` 之间选择，其阈值仍须用官方地图复测。Sprint 4 还新增 `coupled_pipeline.py`，在**纯软件仿真**中耦合编队、平衡规划、定位不确定度、走廊护栏与等待/绕行决策；它没有接入 CLI、本地接口与网页，只在路口静止时派发新路线，也不包含 HOSMC 控制器与检滑报警。这些剩余环节与官方规格接入排入 2/18 后工程路线。

---

## 第 1 章：70 / 20 / 10 战略与 4 层硬件物理感知闭环全景 | Architecture Overview

### 1.1 战略锚定：纯软件赛道的「算法本体 + 物理深度」双核架构

NAISC 2027 Local Track 03（Micron Technology）的本质是面向半导体类晶圆厂 AMR 的**纯软件 AI 实时路径规划与动态重规划竞赛**——不考机械构型、不考 PCB 或实体小车搭建，但高度看重算法在复杂空间硬约束下的严谨性、现场实测求解速度与面向晶圆厂工业场景的说服力（详见 [总企划与技术路线](../NAISC-2027-Micron-项目总企划与技术路线.md)）。

Yuki 将核心工程架构划分为 **4 层硬件物理感知闭环**，其中 **Layer 1 承载 70% 核心必测与测速盘**，**Layer 2–4 承载 20% 硬件物理感知差异化护城河**，二者通过**严格正交（Baseline-First Orthogonality）**边界隔离：官方 3 类固定车型测速与任意起终点查询完全走 Layer 1 零额外分支开销路径，而物理感知规划、HOSMC 控制与传感融合护栏模块均以同源 `FabMap` / `Robot` / `PlanningGraph` 契约插拔验证。

### 1.2 四层硬件物理感知闭环架构图（对齐真实仓库模块与字段）

```mermaid
flowchart TB
    subgraph L1["Layer 1: 70% Core Pathfinding & Replanning (Mandatory Micron Baseline)"]
        G0["PlanningGraph (planner/graph.py)<br/>Per-Class 静态剪枝: 净宽 / 禁行区 / 转角扫掠<br/>入边朝向状态图 + 可变边时数组 time[]"]
        G1["Baseline Solvers<br/>Dijkstra / Time-Weighted A* / D* Lite / Heading A*"]
        G2["CorridorAltPlanner & CorridorIndex<br/>(planner/algorithms/corridor_alt.py)<br/>走廊收缩 + Hub 合并 + 动态安全 ALT 地标"]
        G3["Wait-vs-Detour Engine<br/>(planner/decision.py & risk_decision.py)<br/>CONTINUE / WAIT / DETOUR / SAFE_HOLD"]
        G0 --> G1
        G0 --> G2
        G1 --> G3
        G2 --> G3
    end

    subgraph L2["Layer 2: Physics-Aware Planning (20% Differentiator Moat)"]
        P1["select_formation() & LAYOUTS<br/>(planner/formation.py)<br/>1x1 / 1x2 / 2x2 载荷外悬与最小可行编队"]
        P2["BalancePlanner<br/>(planner/balance_planner.py)<br/>J = w_t * T + w_b * J_balance<br/>FASTEST vs ABSOLUTE_BALANCE"]
        P3["corner_limits() & effective_clearance()<br/>(planner/hardware_dynamics.py)<br/>v_slip / v_tip / c_eff = c_safe + 3*sigma_loc"]
        P1 --> P2
        P3 -->|"coupled_pipeline.py: 横向限速与 c_eff 净距"| P2
    end

    subgraph L3["Layer 3: Robust Control & Slip Detection (Pure-Software Simulation)"]
        C1["SuperTwisting & TrayController<br/>(planner/hosmc_controller.py)<br/>PID vs 1阶 SMC vs Super-Twisting HOSMC"]
        C2["SlipDetector<br/>(planner/hardware_dynamics.py)<br/>delta_omega = omega_enc - omega_gyro<br/>3 帧去抖 -> recommended_mps / segment_mu"]
        C1 --> C2
    end

    subgraph L4["Layer 4: Periodic Scan Calibration & Corridor Guardrail"]
        S1["CorridorEstimator & simulate_corridor()<br/>(planner/sensor_fusion.py)<br/>2 状态局部 EKF + 5 Hz Scan 校准压缩 sigma_loc"]
        S2["CorridorGuard<br/>(planner/corridor_guard.py)<br/>ON_TRACK / SPEED_CLAMP_BALANCE /<br/>REROUTE_VERIFIED_CORRIDOR / BALANCED_SAFE_HOLD"]
        S1 -->|"posterior.sigma_m -> aisle_feasible()"| S2
    end

    G0 -->|"共享静态合法地图与约束校验"| L2
    P2 -->|"平衡路线 path & slew_mps2"| S2
    C2 -->|"打滑降额: segment_mu, recommended_mps, slip_ratio"| S1
    S1 -->|"3*sigma_loc 动态净距与限速请求"| P3
    S2 -->|"coupled_pipeline.py (仅软件仿真):<br/>路口静止时触发 decide() / decide_risk()"| G3
    C2 -. "目标闭环 (尚未实现):<br/>打滑路段 mu 降额写回图边权" .-> G0
```

> **图注（实线 vs 虚线边界）**：图中**实线箭头**代表当前仓库代码中**已实现并通过单元测试验证**的调用与数据流，其中标注 `coupled_pipeline.py` 的两条只存在于该软件仿真流程中，不在默认求解路径上；**虚线箭头**代表尚未实现的反馈（详列于第 6 章）。

### 1.3 核心代码模块与验证矩阵表（Module & Verification Matrix）

下表将 Phase 2 四层闭环的 7 个核心 Python 模块、Sprint 4 新增的 4 个模块、基准评测脚本、实测结果文件与对应单元测试文件逐一映射：

| 架构层级 | 核心源码模块（点击直达） | 关键公开符号 / 接口 | 对应基准脚本与实测产出 | 对应测试文件（用例数） |
|---|---|---|---|---|
| **Layer 1**<br>极速寻路 | [`corridor_alt.py`](../../planner/algorithms/corridor_alt.py) | `CorridorIndex`, `CorridorAltPlanner`, `corridor_index`, `landmark_count` | [`benchmark_speed_ace.py`](../../benchmarks/benchmark_speed_ace.py) → [`speed_ace.md`](../../benchmarks/results/speed_ace.md) | [`test_corridor_alt.py`](../../tests/test_corridor_alt.py)（22 项） |
| **Layer 1**<br>三算法基线 | [`graph.py`](../../planner/graph.py) · [`astar.py`](../../planner/algorithms/astar.py) · [`dijkstra.py`](../../planner/algorithms/dijkstra.py) · [`dstar_lite.py`](../../planner/algorithms/dstar_lite.py) | `PlanningGraph`, `AStarPlanner`, `DijkstraPlanner`, `DStarLitePlanner` | [`run_all.py`](../../benchmarks/run_all.py) → [`latest.md`](../../benchmarks/results/latest.md) | [`test_algorithms.py`](../../tests/test_algorithms.py)（16 项）· [`test_constraints.py`](../../tests/test_constraints.py)（14 项） |
| **Layer 2**<br>多车编队 | [`formation.py`](../../planner/formation.py) | `Payload`, `Formation`, `LAYOUTS`, `Recommendation`, `select_formation` | [`signature_metrics.py`](../../benchmarks/signature_metrics.py)（`formations()`） | [`test_signature_features.py`](../../tests/test_signature_features.py)（`FormationTests` 8 项） |
| **Layer 2**<br>托盘平衡 | [`balance_planner.py`](../../planner/balance_planner.py) | `Leg`, `BalancePlan`, `BalancePlanner`, `compare_modes`, `FASTEST`, `ABSOLUTE_BALANCE` | [`signature_metrics.py`](../../benchmarks/signature_metrics.py)（`balance()`） | [`test_signature_features.py`](../../tests/test_signature_features.py)（`BalanceTests` 9 项） |
| **Layer 2 & 3**<br>动力学与检滑 | [`hardware_dynamics.py`](../../planner/hardware_dynamics.py) | `DRY_EPOXY`, `WET_EPOXY`, `corner_limits`, `effective_clearance`, `aisle_feasible`, `SlipDetector` | 被 `sensor_fusion.py` 与 `signature_metrics.py` 调用 | [`test_hardware_closed_loop.py`](../../tests/test_hardware_closed_loop.py)（`LimitsTests` 4 项 + `SlipTests` 4 项） |
| **Layer 3**<br>HOSMC 控制 | [`hosmc_controller.py`](../../planner/hosmc_controller.py) | `SuperTwisting`, `TrayController`, `TurnScenario`, `TrayResult`, `simulate_turn` | [`signature_metrics.py`](../../benchmarks/signature_metrics.py)（`tray()`） | [`test_hardware_closed_loop.py`](../../tests/test_hardware_closed_loop.py)（`TrayTests` 4 项 + `TimingTests` 1 项） |
| **Layer 4**<br>融合校准 | [`sensor_fusion.py`](../../planner/sensor_fusion.py) | `Pose`, `Covariance`, `Scan`, `CorridorEstimator`, `CorridorScenario`, `simulate_corridor` | [`signature_metrics.py`](../../benchmarks/signature_metrics.py)（`corridor()`） | [`test_hardware_closed_loop.py`](../../tests/test_hardware_closed_loop.py)（`EstimatorTests` 3 项 + `FeedbackTests` 6 项） |
| **Layer 4**<br>走廊护栏 | [`corridor_guard.py`](../../planner/corridor_guard.py) | `Obstacle`, `Frame`, `Audit`, `CorridorGuard`, 四态动作常量 | 被 `sensor_fusion.py` 与 `test_signature_features.py` 实测 | [`test_signature_features.py`](../../tests/test_signature_features.py)（`CorridorTests` 19 项） |
| **Layer 1**<br>自适应选择（Sprint 4） | [`adaptive.py`](../../planner/algorithms/adaptive.py) | `adaptive_planner`, `bind_adaptive_backend`（`--algo auto`） | `py -m tests.test_adaptive_planner --benchmark` | [`test_adaptive_planner.py`](../../tests/test_adaptive_planner.py)（4 项） |
| **Layer 1 / 2 / 4**<br>软件耦合流程（Sprint 4） | [`coupled_pipeline.py`](../../planner/coupled_pipeline.py) | `CoupledPipeline`, `Observation`, `Dispatch`, `Execution` | 仅合成场景测试 | [`test_multi_scenario_e2e.py`](../../tests/test_multi_scenario_e2e.py)（9 项） |
| **Layer 2 旁路**<br>几何包络（Sprint 4，未接入规划器） | [`geometry_envelope.py`](../../planner/geometry_envelope.py) | `corner_width_m`, `compare_corner`, `tipping_limits`, `corner_speed_limit_mps` | 占位参数计算 | [`test_geometry_envelope.py`](../../tests/test_geometry_envelope.py)（31 项） |
| **外部接口**<br>软件协议层（Sprint 4，未接入规划器） | [`hil_protocol.py`](../../planner/hil_protocol.py) | `encode_frame`, `StreamDecoder`, `WatchdogSafetySupervisor` | 合成字节与故障注入 | [`test_hil_protocol.py`](../../tests/test_hil_protocol.py)（49 项） |

---

## 第 2 章：Layer 1 · Corridor-Contracted ALT A\* 极速寻路底座 | 70% Core Pathfinding Engine

### 2.1 为何面向晶圆厂定制 Corridor-Contracted ALT A\*

经典世界寻路竞赛（GPPC）中的 JPS+BB 强依赖**均匀无权八连通栅格**，而 Contraction Hierarchies（CH）在动态新增障碍时会破坏离线捷径；仓储多机赛事（League of Robot Runners）的 PIBT/LaCAM\* 则面向千机同构 MAPF 而非异构车型硬空间约束。半导体晶圆厂（Fab）的真实拓扑恰恰呈现鲜明的结构特征：**长直无分叉洁净室主/支巷道 + 密集设备枢纽路口 + 3 类异构车型的硬净宽/转角扫掠约束 + 局部突发动态封堵**。

[`planner/algorithms/corridor_alt.py`](../../planner/algorithms/corridor_alt.py) 围绕这一物理结构，将**每车型静态约束预剪枝**、**无损走廊收缩**与**动态安全 ALT 地标三角不等式下界**融为一体，并在与 `Dijkstra`、`A*`、`D* Lite` 完全一致的 `PlanningGraph` 接口下实现精确时间最优求解。

### 2.2 四步离线索引与零重算在线同步机制（严格对齐源码实现）

对每个 `(FabMap, Robot)` 组合，`corridor_index(graph)` 通过 `WeakKeyDictionary` 惰性构建并复用一份共享 `CorridorIndex`，离线仅执行一次：

1. **按 3 类车型静态可行性预剪枝（Per-Class Pre-Pruning）**：
   直接消费 `PlanningGraph` 已过滤的入边朝向状态邻接表 `succ`（含直行净宽、多边形禁行区、转角扫掠与显式禁行边剪枝），在线搜索零重复几何校验。
2. **严格无损的走廊识别与折返表（Corridor Contraction & Turn-Back Preservation）**：
   - 在 `_find_corridors()` 中，仅当某节点恰有 2 条可用巷道且**双向直通均满足转角扫掠规则**（`b in succ[reverse[a]] and a in succ[reverse[b]]`）时，才归类为走廊内部节点（`interior`）；度为 1 的末端为 `tip`；**任何直通会触发转角扫掠违规的折点强制保留为枢纽（`junction`）**，从根源上杜绝非法转弯被隐藏在宏边内部；无枢纽的闭合环路也会自动锚定一个节点作为枢纽。
   - 紧窄路口有时必须先驶入相连宽走廊、在走廊内合规调头（`reverse[state] in succ[state]`）再返身出路口以获得合法入边朝向。`_find_corridors()` 为每条走廊方向预计算 `turn_at[m][i]`（位置 $\ge i$ 处首个合法折返点），并在 `_find_hubs()` 中仅当折返能打开当前枢纽缺失的离去方向时，才添加宏折返移动 `turn_base + move`（代价为两倍单程驶入折返点时间）。
3. **同未来枢纽等价类合并（Hub Merging）**：
   - 在原始 `PlanningGraph` 中，同一交叉口节点因入边朝向不同存在多个状态。`_find_hubs()` 将同一枢纽节点下**合法离去集合 `tuple(sorted(succ[state]))` 完全相同**的入边状态合并为单个 `hub`，离去集合不同的状态严格分离——既压缩状态数，又 100% 保持每个转角规则精确无损。
4. **最远点采样 ALT 地标与动态安全三角不等式（Farthest-Point ALT & Dynamic Admissibility）**：
   - 依据枢纽数量自适应选取地标数：`landmark_count(junctions) = min(16, max(4, junctions // 16))`。
   - 从出度最大的枢纽出发迭代执行最远点采样，为每个地标节点 $L$ 运行一次正向与一次反向枢纽 Dijkstra，保存双向势函数列：
     $$P_L^{\text{away}}(h) = -d_0(L, h), \qquad P_L^{\text{toward}}(h) = d_0(h, L)$$
     其中 $d_0(\cdot, \cdot)$ 为无封堵地图基线时间（`self.base`）。由最短路三角不等式，对任意两枢纽 $x, y$ 恒有：
     $$P_L(x) - P_L(y) \le d_0(x, y)$$
   - **动态封堵与临时限速的严格数学安全性**：
     - 当突发障碍封堵边或临时降速时，新边权 $t(e) \ge t_0(e)$，因此新真实最短路 $d(x, y) \ge d_0(x, y) \ge P_L(x) - P_L(y)$，**原离线地标表无需任何重算即可 100% 保持可采纳性**；
     - 更进一步，若某条巷道临时提速（$t(e) < t_0(e)$），`CorridorIndex.sync()` 自动追踪 `self.ratio[i] = now[i] / base[i]`，在线取全局最小缩放系数 $r = \min_i (t(e_i) / t_0(e_i)) \in (0, 1]$（无提速时 $r = 1.0$），并将所有地标下界统一乘以 $r$，确保任意增减速场景下严格满足 $r(P_L(x) - P_L(y)) \le d(x, y)$。
   - **在线局部挂载与增量重汇总（无需重建图或真解包）**：
     - 当 `start` 或 `goal` 位于走廊内部时，`solve()` 通过 `_legs(start)` 与 `place[goal]` 直接按位置索引计算到走廊两端的剩余时间，并直接检查同走廊直达候选解（`direct`），同时把到达各出口枢纽的剩余时间折算到地标目标向量 `target` 中；
     - `sync(graph.time, changed_edges)` 借助对象引用短路比对与 `CHUNK = 256` 分块扫描发现变化边，**仅对包含变化边的受影响走廊调用 `_reweigh(corridor)` 重新求和**；
     - 每次查询在启动节点处动态挑选收益最大的 **Top-4 紧致地标界**，与欧氏下界 $\text{hypot}(x - g_x, y - g_y) / v_{\max}$ 取最大值作为启发式 $h(h)$，配合 `TIE_TOLERANCE_S = 1e-10` 提前终止平局展开。

### 2.3 全量可复现精确实测数据（`benchmarks/results/speed_ace.md`）

**复现命令**：
```powershell
py -m benchmarks.benchmark_speed_ace
```

**测试环境与口径**（直接采自 [`benchmarks/results/speed_ace.md`](../../benchmarks/results/speed_ace.md)）：Intel(R) Core(TM) i9-14900HX / Windows 11 / Python 3.14.7；每张图 `100` 次随机合法查询（每查询轮转算法顺序重复 `3` 次取中位，暂停 GC，纯求解 `time.perf_counter_ns()` 计时，含 `corridor_alt` 的 `sync()` 耗时），`seed = 2027`；每条路线均经 `ConstraintValidator` 复检且强制校验与 Dijkstra 旅行时间差 `< 1e-9 s`。**全部 5 张图及 3 类车型均为 2/18 Briefing 前的合成占位数据**。

#### 表 2-1：五张合成图离线预处理规模与压缩率

| 合成地图 | 节点 / 边 | 状态数 → 枢纽数（压缩比） | 地标数 | 离线共享约束图构建（每车型中位） | 离线走廊索引构建（每车型中位） | 封堵后无解查询数 |
|---|---:|---|---:|---:|---:|---:|
| `sample_fab` | 21 / 32 | `81 → 32`（-60.5%） | 4 | `1.8 ms` | `0.4 ms` | 3 / 100 |
| `medium_fab` | 98 / 143 | `372 → 176`（-52.7%） | 4 | `26.0 ms` | `1.8 ms` | 10 / 100 |
| `synthetic_grid_30x30` | 900 / 1,740 | `4,380 → 2,139`（-51.2%，无走廊） | 16 | `43.2 ms` | `90.8 ms` | 1 / 100 |
| `fab_1200` | 1,174 / 1,226 | `3,606 → 257`（-92.9%） | 11 | `356.0 ms` | `6.5 ms` | 7 / 100 |
| `fab_3600` | 3,638 / 3,815 | `11,218 → 836`（-92.5%） | 16 | `2,203.7 ms` | `39.2 ms` | 3 / 100 |

#### 表 2-2：五张合成图全量纯求解耗时与展开数实测对照

| 合成地图 | 阶段 | 算法 | P50 (ms) | P95 (ms) | P100 (ms) | Raw max (ms) | Mean expanded | Max error (s) | `corridor_alt` 加速比 P50 / P95 / P100 | `corridor_alt` 展开减少 |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `sample_fab` | initial | `dijkstra` | 0.0171 | 0.0322 | 0.1016 | 0.8890 | 21.3 | 0.0e+00 | 0.55x / 0.71x / 1.21x | 83.0% |
| `sample_fab` | initial | `astar` | 0.0143 | 0.0326 | 0.0898 | 0.1545 | 7.5 | 0.0e+00 | **0.46x** / 0.72x / 1.07x | 51.9% |
| `sample_fab` | initial | `dstar_lite` | 0.0508 | 0.1181 | 0.3639 | 0.7752 | 16.6 | 0.0e+00 | 1.64x / 2.61x / 4.33x | 78.2% |
| `sample_fab` | initial | **`corridor_alt`** | **0.0311** | **0.0453** | **0.0840** | 0.8929 | **3.6** | 0.0e+00 | - | - |
| `sample_fab` | replan | `dijkstra` | 0.0202 | 0.0317 | 0.0738 | 0.1659 | 27.6 | 0.0e+00 | 0.73x / 0.70x / 0.68x | 79.6% |
| `sample_fab` | replan | `astar` | 0.0163 | 0.0341 | 0.0565 | 2.2854 | 13.7 | 0.0e+00 | **0.59x** / 0.75x / 0.52x | 58.9% |
| `sample_fab` | replan | `dstar_lite` | 0.0822 | 0.2060 | 0.3305 | 1.7534 | 17.6 | 0.0e+00 | 2.97x / 4.52x / 3.05x | 68.0% |
| `sample_fab` | replan | **`corridor_alt`** | **0.0277** | **0.0456** | **0.1082** | 0.3118 | **5.6** | 0.0e+00 | - | - |
| `medium_fab` | initial | `dijkstra` | 0.0824 | 0.1701 | 0.6098 | 2.4148 | 113.2 | 0.0e+00 | 1.74x / 2.02x / 5.04x | 91.9% |
| `medium_fab` | initial | `astar` | 0.0399 | 0.1101 | 0.2027 | 0.2400 | 29.5 | 0.0e+00 | **0.84x** / 1.31x / 1.67x | 68.8% |
| `medium_fab` | initial | `dstar_lite` | 0.1468 | 0.3279 | 0.4214 | 1.0718 | 54.5 | 0.0e+00 | 3.11x / 3.90x / 3.48x | 83.1% |
| `medium_fab` | initial | **`corridor_alt`** | **0.0473** | **0.0841** | **0.1211** | 0.3498 | **9.2** | 0.0e+00 | - | - |
| `medium_fab` | replan | `dijkstra` | 0.0699 | 0.1772 | 0.2011 | 0.8116 | 115.9 | 0.0e+00 | 1.97x / 2.58x / 1.61x | 92.2% |
| `medium_fab` | replan | `astar` | 0.0374 | 0.2491 | 0.3160 | 1.0567 | 53.1 | 0.0e+00 | **1.06x** / 3.63x / 2.53x | 83.1% |
| `medium_fab` | replan | `dstar_lite` | 0.1961 | 0.7016 | 1.1541 | 2.5755 | 43.0 | 0.0e+00 | 5.53x / 10.23x / 9.24x | 79.1% |
| `medium_fab` | replan | **`corridor_alt`** | **0.0354** | **0.0686** | **0.1249** | 0.2068 | **9.0** | 0.0e+00 | - | - |
| `synthetic_grid_30x30` | initial | `dijkstra` | 0.8455 | 2.7570 | 3.5461 | 9.2245 | 1305.4 | 0.0e+00 | 5.36x / 4.84x / 2.49x | 95.8% |
| `synthetic_grid_30x30` | initial | `astar` | 0.3202 | 1.6236 | 2.9777 | 4.5488 | 380.7 | 0.0e+00 | **2.03x** / 2.85x / 2.09x | 85.5% |
| `synthetic_grid_30x30` | initial | `dstar_lite` | 1.0607 | 3.8531 | 6.2121 | 8.7186 | 500.2 | 0.0e+00 | 6.72x / 6.76x / 4.36x | 89.0% |
| `synthetic_grid_30x30` | initial | **`corridor_alt`** | **0.1578** | **0.5699** | **1.4245** | 2.2049 | **55.1** | 0.0e+00 | - | - |
| `synthetic_grid_30x30` | replan | `dijkstra` | 0.3444 | 2.2305 | 4.3654 | 7.7683 | 684.9 | 0.0e+00 | 3.82x / 7.01x / 6.66x | 94.1% |
| `synthetic_grid_30x30` | replan | `astar` | 0.1003 | 0.9401 | 1.1573 | 2.0122 | 165.4 | 0.0e+00 | **1.11x** / 2.95x / 1.77x | 75.6% |
| `synthetic_grid_30x30` | replan | `dstar_lite` | 0.2838 | 3.2430 | 10.4479 | 11.4682 | 152.3 | 2.8e-14 | 3.15x / 10.19x / 15.94x | 73.5% |
| `synthetic_grid_30x30` | replan | **`corridor_alt`** | **0.0902** | **0.3184** | **0.6556** | 0.9179 | **40.4** | 2.8e-14 | - | - |
| `fab_1200` | initial | `dijkstra` | 0.6823 | 1.7213 | 1.9579 | 3.5759 | 1022.0 | 0.0e+00 | 8.84x / 13.61x / 8.01x | 99.1% |
| `fab_1200` | initial | `astar` | 0.2893 | 1.2635 | 2.2584 | 3.0471 | 346.7 | 0.0e+00 | **3.75x** / 9.99x / 9.24x | 97.5% |
| `fab_1200` | initial | `dstar_lite` | 0.7766 | 3.7555 | 4.7667 | 8.1975 | 387.2 | 0.0e+00 | 10.07x / 29.69x / 19.50x | 97.7% |
| `fab_1200` | initial | **`corridor_alt`** | **0.0771** | **0.1265** | **0.2444** | 3.9588 | **8.8** | 0.0e+00 | - | - |
| `fab_1200` | replan | `dijkstra` | 0.4288 | 1.5600 | 2.2996 | 3.5729 | 903.6 | 0.0e+00 | 7.38x / 11.64x / 9.02x | 98.2% |
| `fab_1200` | replan | `astar` | 0.2233 | 1.9962 | 2.6416 | 3.3024 | 400.2 | 0.0e+00 | **3.84x** / 14.90x / 10.36x | 96.0% |
| `fab_1200` | replan | `dstar_lite` | 0.7702 | 3.1506 | 7.2621 | 10.2927 | 233.6 | 0.0e+00 | 13.26x / 23.51x / 28.49x | 93.2% |
| `fab_1200` | replan | **`corridor_alt`** | **0.0581** | **0.1340** | **0.2549** | 1.2315 | **15.9** | 0.0e+00 | - | - |
| `fab_3600` | initial | `dijkstra` | 3.3062 | 7.3951 | 10.4530 | 13.1511 | 3901.3 | 0.0e+00 | 19.13x / 16.85x / 14.18x | 99.4% |
| `fab_3600` | initial | `astar` | 1.2284 | 5.4254 | 12.5088 | 15.5644 | 1404.1 | 0.0e+00 | **7.11x** / 12.36x / 16.97x | 98.4% |
| `fab_3600` | initial | `dstar_lite` | 3.5981 | 10.7965 | 16.9399 | 19.8486 | 1553.0 | 0.0e+00 | 20.82x / 24.60x / 22.98x | 98.5% |
| `fab_3600` | initial | **`corridor_alt`** | **0.1729** | **0.4389** | **0.7373** | 2.6331 | **22.8** | 0.0e+00 | - | - |
| `fab_3600` | replan | `dijkstra` | 1.5025 | 5.2204 | 9.7651 | 11.9356 | 2441.0 | 0.0e+00 | 16.27x / 20.70x / 12.33x | 99.0% |
| `fab_3600` | replan | `astar` | 0.4996 | 3.6150 | 9.3658 | 10.4775 | 823.1 | 0.0e+00 | **5.41x** / 14.33x / 11.83x | 96.9% |
| `fab_3600` | replan | `dstar_lite` | 1.0718 | 4.7894 | 10.1994 | 10.9861 | 312.8 | 0.0e+00 | 11.61x / 18.99x / 12.88x | 91.9% |
| `fab_3600` | replan | **`corridor_alt`** | **0.0924** | **0.2522** | **0.7920** | 0.9049 | **25.3** | 0.0e+00 | - | - |

### 2.4 Sprint 3 诚实审计剖析：小图开销边界与自动路由工程建议

> [!IMPORTANT]
> **小图不领先的真实规律与原因**：在 `sample_fab`（21 节点）与 `medium_fab`（98 节点）上，尽管 `corridor_alt` 的平均展开数仍比 `astar` 少 `51.9%–83.1%`，但其 P50 耗时却慢于或接近 `astar`（`sample_fab` 首算 `0.0311` vs `0.0143 ms`，加速比 `0.46×`；`medium_fab` 首算 `0.0473` vs `0.0399 ms`，加速比 `0.84×`）。根因在于 `corridor_alt` 每次查询需要支付约 `15–25 μs` 的固定常数开销（`sync()` 边时检查、起终点走廊两端挂载、Top-4 地标排序与路径宏边展开）。当普通 `astar` 仅展开 7–30 个状态就能结束时，固定开销占主导。

**Sprint 4 落地结果**：下方第 1 条建议已由 [`adaptive.py`](../../planner/algorithms/adaptive.py) 实现（`--algo auto`）：节点少于 128 个或可收缩走廊不足时选 `astar`，否则选 `corridor_alt`。大图 `fab_3600` 热查询首次 P50 为 A\* 的 10.36×（整合后复测 9.26×）；密集网格比直接调用 A\* 高 3.05%（复测为 −1.4%）；中、大图首次使用需构建索引，冷启动慢于 A\*。完整数据见 [README 第 3.5 节](../../README.md)，默认算法仍为 `astar`。

**Sprint 3 阶段的工程建议与跨拓扑观察**：

1. **按图规模自动路由（Scale-Aware Auto-Routing）**：2/18 获取官方地图后，可根据节点/状态规模与走廊压缩率配置确定性路由器：例如在 `n_nodes <= 120`（或高连通小图）直接路由至纯 `astar`（`~0.01–0.04 ms`），在 `n_nodes > 120` 或长廊主导的中大规模图路由至 `corridor_alt`——且对**最坏情况 P95/P100 尾部延迟**而言，即便在 `medium_fab` 上 `corridor_alt` 的首算 P95/P100（`0.0841 / 0.1211 ms`）和重规划 P95/P100（`0.0686 / 0.1249 ms`）已分别领先 `astar` 达 `1.31×–3.63×`。
2. **无走廊网格下的净地标收益**：`synthetic_grid_30x30` 几乎不含可收缩走廊（状态仅因 Hub 合并从 `4,380` 降至 `2,139`），但仅凭动态安全 ALT 地标启发式，首次 P50 仍取得 `2.03×`、P95 取得 `2.85×` 加速；而在 `fab_1200` 与 `fab_3600` 这类晶圆厂长廊拓扑上，“走廊收缩 × ALT 地标”叠加效应将 P95/P100 加速比推升至 **`9.99×–16.97×`**（相对 `astar`）。同时需诚实声明：`fab_1200` / `fab_3600` 由 `corridor_fab()` 专为长巷道结构合成，属于该算法的有利结构，不可直接外推为官方真实布局的实测加速比。

---

## 第 3 章：Layer 2 · 多车联动、托盘绝对平衡与动态净距膨胀 | Physics-Aware Planning

### 3.1 多车模块化编队参数化与零侵入设计（`planner/formation.py`）

[`planner/formation.py`](../../planner/formation.py) 将模块化载具编队抽象为与 Micron 官方固定 3 类车型（[`micron_placeholder.json`](../../configs/robot_classes/micron_placeholder.json) 中 `class_a / class_b / class_c`）**完全正交独立**的 `LAYOUTS` 族，共用同一套 `Robot` 数据模型、`ConstraintValidator` 与 `PlanningGraph`：

| 编队构型 `layout` | 车辆数 `vehicles` | 载重上限 `capacity_kg` | 基础包络 `W × L` (m) | 安全净距 `clearance_m` | 最高车速 `max_speed_mps` | 直行需宽 $W_{\text{req}}$ (m) | 90° 扫掠直径 $D_{\text{turn}}$ (m) | 定位与假设边界 |
|---|---:|---:|---|---:|---:|---:|---:|---|
| **`1x1`**（`yuki_1x1`） | 1 | `0.5 kg` | `0.70 × 0.65` | `0.20` | `1.20` | `1.10` | `1.521` | 单车敏捷模式；可穿窄捷径 |
| **`1x2`**（`yuki_1x2`） | 2 | `3.0 kg` | `1.90 × 1.65` | `0.20` | `1.05` | `2.30` | `3.081` | 双车联体托盘；自动剪除窄旁路 |
| **`2x2`**（`yuki_2x2`） | 4 | `5.0 kg` | `2.00 × 2.20` | `0.20` | `0.80` | `2.40` | `3.538` | 四车重载矩阵；仅路线级几何仿真，不含刚性连杆转向动力学 |

`select_formation(fab_map, start, goal, payload, available_vehicles=4)` 按从小到大的顺序依次校验：
1. 载重约束：$m_{\text{payload}} \le \text{capacity\_kg}$；
2. 协同车数与车队可用量：$\text{min\_vehicles} \le \text{vehicles} \le \text{available\_vehicles}$；
3. 载荷外悬包络融合：$W_{\text{eff}} = \max(W_{\text{team}}, W_{\text{payload}}),\; L_{\text{eff}} = \max(L_{\text{team}}, L_{\text{payload}})$；
4. 端到端全路线合法性校验（含起终点重合时的禁行区端点保护 `check_endpoint()`），返回首个可行的最小编队、见证路线及逐项可读解释 `reasons`。

### 3.2 托盘绝对平衡规划器的真实公式与速度剖面（`planner/balance_planner.py`）

[`planner/balance_planner.py`](../../planner/balance_planner.py) 构造独立的状态空间规划器，在状态三元组 $(\text{directed\_edge},\; v_{\text{entry}},\; \text{previous\_turn})$ 上运行精确 Dijkstra，最小化复合目标函数：

$$J(\pi) = w_t \, T_{\text{travel}}(\pi) + w_b \, J_{\text{balance}}(\pi), \qquad w_t > 0,\; w_b \ge 0$$

两种内置运行模式的源码参数定义如下：

| 模式常量 | 默认权重 $(w_t, w_b)$ | 纵加速度上限 $a$ ($\text{m/s}^2$) | 横向加速度上限 $a_{\text{lat,lim}}$ ($\text{m/s}^2$) | 适用场景 |
|---|---|---|---|---|
| `FASTEST`（极速模式） | `(1.0, 0.0)` | `0.80` | $1.50 / \sqrt{N_{\text{veh}}}$ | 纯时间最优（强制要求 $w_b = 0$） |
| `ABSOLUTE_BALANCE`（绝对平衡模式） | `(1.0, 4.0)` | `0.45` | $0.35 / \sqrt{N_{\text{veh}}}$ | 精密晶圆盒搬运，严格抑制急弯横向力与倾角 |

对每一有向路段 $(u \to v)$（长度 $L_1$，限速 $v_{\text{lim},1}$）衔接下一路段 $(v \to w)$（长度 $L_2$，限速 $v_{\text{lim},2}$，转角 $\theta$），`_leg()` 严格执行以下物理计算：

1. **弯道等效半径与出口安全车速**：
   - 预留制动裕度：$v_{\text{exit}} \le \min\!\big(v_{\text{lim},1},\; v_{\text{lim},2},\; \sqrt{2 a \min(L_1, L_2)}\big)$；
   - 若 $\theta \ge \pi - \varepsilon$（180° 原地折返）：强制刹停 $v_{\text{exit}} = 0$ 并叠加原地旋转时间 $t_{\text{pivot}} = \pi\text{ s}$（按 $1\text{ rad/s}$ 建模）；
   - 若 $0 < \theta < \pi - \varepsilon$：按最长 $1.0\text{ m}$ 名义弦长计算等效过弯半径与横向加速度限制：
     $$R_{\text{eff}} = \frac{\min(1.0,\; L_1 / 2,\; L_2 / 2)}{2 \sin(\theta / 2)}, \qquad v_{\text{exit}} \leftarrow \min\!\left(v_{\text{exit}},\; \sqrt{a_{\text{lat,lim}} R_{\text{eff}}}\right), \qquad a_{\text{lat}} = \frac{v_{\text{exit}}^2}{R_{\text{eff}}}$$
   - 等效静态托盘倾角（取标准重力加速度 $g = 9.80665\text{ m/s}^2$）：
     $$\phi_{\text{tilt}} = \arctan\!\left(\frac{a_{\text{lat}}}{g}\right)$$
2. **梯形 / 三角形速度剖面与行驶时间**：
   $$v_{\text{peak}} = \min\!\left(v_{\text{lim},1},\; \sqrt{a L_1 + \frac{v_{\text{in}}^2 + v_{\text{exit}}^2}{2}}\right), \qquad L_{\text{ramp}} = \frac{2 v_{\text{peak}}^2 - v_{\text{in}}^2 - v_{\text{exit}}^2}{2 a}$$
   $$t_{\text{leg}} = \frac{2 v_{\text{peak}} - v_{\text{in}} - v_{\text{exit}}}{a} + \frac{\max(0, L_1 - L_{\text{ramp}})}{v_{\text{peak}}} + t_{\text{pivot}}$$
3. **托盘平衡代价与百分制有界评分**：
   $$\text{shock} = a\!\left[(v_{\text{peak}} - v_{\text{in}})^2 + (v_{\text{peak}} - v_{\text{exit}})^2\right], \qquad \text{flatness} = 0.25\,(N_{\text{veh}} - 1)\,(a_{\text{lat}}^2 + \text{shock})$$
   $$J_{\text{balance,leg}} = a_{\text{lat}}^2 + \left(\frac{\theta}{\pi/2}\right)^2 (1 + \mathbb{I}_{\text{repeated}}) + \text{shock} + \text{flatness}, \qquad \text{Score} = \frac{100}{1 + J_{\text{balance}} / 10}$$
   其中 $\mathbb{I}_{\text{repeated}} \in \{0, 1\}$ 惩罚连续路口转弯（`previous_turn and angle > EPS`），`flatness` 对多车联体编队（$N_{\text{veh}} > 1$）施加附加平整度惩罚。

### 3.3 地坪摩擦无滑约束与 $3\sigma$ 动态净距膨胀（`planner/hardware_dynamics.py`）

[`planner/hardware_dynamics.py`](../../planner/hardware_dynamics.py) 提供两项核心物理前置计算：

1. **弯道防滑与防倾覆双重限速 `corner_limits()`**：
   综合底盘质量 $m_c$（默认 `13.0 kg`，质心高 `0.24 m`）与载荷质量 $m_p$（默认 `0.5 kg`，质心高 `0.60 m`）求取合成质心高度 $h_{\text{com}} = \frac{m_c h_c + m_p h_p}{m_c + m_p}$；给定转弯半径 $R$、有效摩擦系数 $\mu$（干环氧地坪 `DRY_EPOXY = 0.65`，湿环氧地坪 `WET_EPOXY = 0.25`）与支撑轮距 $W_{\text{sup}}$（默认 `0.50 m`）：
   $$v_{\text{slip}} = \sqrt{\mu g R}, \qquad v_{\text{tip}} = \sqrt{\frac{g R W_{\text{sup}}}{2 h_{\text{com}}}}, \qquad v_{\text{cap}} = \min(v_{\text{slip}}, v_{\text{tip}}), \qquad \text{skid\_risk} = \left(\frac{v}{v_{\text{slip}}}\right)^2$$
   在预设紧避让曲率半径 $R = 0.30\text{ m}$、巡航速度 $v = 1.05\text{ m/s}$ 下，干/湿环氧地坪精确对比如下（$h_{\text{com}} = 0.2533\text{ m}$）：
   - **干环氧地坪（$\mu = 0.65$）**：$v_{\text{slip}} = 1.3829\text{ m/s}$，$v_{\text{tip}} = 1.7039\text{ m/s}$，$v_{\text{cap}} = 1.3829\text{ m/s}$，$\text{skid\_risk} = 0.5765 < 1$（安全）；
   - **湿环氧地坪（$\mu = 0.25$）**：$v_{\text{slip}} = 0.8576\text{ m/s}$，$v_{\text{tip}} = 1.7039\text{ m/s}$，$v_{\text{cap}} = 0.8576\text{ m/s}$，$\text{skid\_risk} = 1.4990 > 1$（立即触发降速约束）。
2. **定位不确定度 $3\sigma$ 动态净距膨胀与航向投影校核**：
   $$c_{\text{eff}} = c_{\text{safe}} + k \, \sigma_{\text{loc}} \quad (\text{默认 } k = 3.0)$$
   `aisle_feasible()` 将膨胀后的矩形包络 $(W_{\text{robot}} + 2c_{\text{eff}},\; L_{\text{robot}} + 2c_{\text{eff}})$ 按当前航向误差 $\psi$ 投影到巷道法线方向，校验：
   $$|\cos\psi| (W_{\text{robot}} + 2 c_{\text{eff}}) + |\sin\psi| (L_{\text{robot}} + 2 c_{\text{eff}}) + 2 |y_{\text{lat}}| \le W_{\text{aisle}} + \varepsilon$$

### 3.4 编队与平衡模式实测数据表（`benchmarks/signature_metrics.py`）

**复现命令**：
```powershell
py -m benchmarks.signature_metrics
```

#### 表 3-1：多车编队自动选型实测（`sample_fab`, `S1 -> G1`, 载荷尺寸 `0.5 m × 0.5 m`）

| 载荷质量 (kg) | 自动选定编队 | 所需直行净宽 $W_{\text{req}}$ (m) | 90° 扫掠直径 $D_{\text{turn}}$ (m) | 合法见证路线长度 (m) |
|---:|---|---:|---:|---:|
| `0.3` | `1x1` | `1.10` | `1.521` | `40.00` |
| `2.0` | `1x2` | `2.30` | `3.081` | `40.00` |
| `4.0` | `2x2` | `2.40` | `3.538` | `40.00` |

#### 表 3-2：极速模式 vs 绝对平衡模式实测对比（`1x1` 编队，50 次求解中位数）

| 合成地图（规模） | 模式 | 选定路径 | 总行驶时间 (s) | 时间增量 | 峰值横向加速度 ($\text{m/s}^2$) | 峰值等效倾角 (deg) | 平衡评分 | 纯求解中位耗时 (ms)* |
|---|---|---|---:|---:|---:|---:|---:|---:|
| `sample_fab` (21 / 32) | `fastest` | `S1>A1>M1>M2` | `24.43` | 基线 | `1.500` | `8.70` | `51.9` | `0.278` |
| `sample_fab` (21 / 32) | `absolute_balance` | `S1>S3>M1>M2` | `27.52` | `+12.6%` | **`0.350`** | **`2.04`** | **`79.6`** | `0.197` |
| `medium_fab` (98 / 143) | `fastest` | `A01>A02>A03>A04>A05>A06>B06>B07>B08>T08BC` | `83.41` | 基线 | `1.500` | `8.70` | `48.0` | `3.433` |
| `medium_fab` (98 / 143) | `absolute_balance` | `A01>A02>A03>A04>A05>A06>A07>A08>T08AB>B08>T08BC` | `87.39` | `+4.8%` | **`0.350`** | **`2.04`** | **`81.2`** | `2.249` |

> *注：表中 `Travel s`、`Peak lateral`、`Peak tilt`、`Score` 均为 100% 确定性数值；纯求解中位耗时为本次在当前工作机实测值（与 [`signature-differentiators.md`](signature-differentiators.md) 中不同 CPU 负载下记录的 `0.483 / 0.360 ms` 及 `6.412 / 4.422 ms` 属同量级正常墙钟波动）。两种模式下，绝对平衡模式通过换路避开连续急弯，将峰值横向加速度与等效倾角压缩约 **76.6%**。

---

## 第 4 章：Layer 3 · Super-Twisting HOSMC 无抖振控制与检滑闭环 | Robust Control & Slip Detection

### 4.1 二自由度耦合托盘动力学与测试场景（`planner/hosmc_controller.py`）

[`planner/hosmc_controller.py`](../../planner/hosmc_controller.py) 建立了平移底盘（质量 `12 kg`）与受控弹簧托盘（质量 `1 kg` + 阶跃载荷 $m_{\text{load}}$）的二自由度小角度耦合动力学模型：

$$M a + b \ddot{\phi} = F, \qquad b a + I \ddot{\phi} = u - D \dot{\phi} - (K - b g)\phi$$

其中：
- $M = 13.0 + m_{\text{load}}\text{ kg}$ 为总质量，$b = 0.12 + 0.20 m_{\text{load}}\text{ kg}\cdot\text{m}$ 为托盘相对枢轴的一阶质量矩，$I = 0.03 + 0.04 m_{\text{load}}\text{ kg}\cdot\text{m}^2$ 为转动惯量；
- 托盘结构阻尼 $D = 0.4\text{ N}\cdot\text{m}\cdot\text{s/rad}$，回复刚度 $K = 7.0\text{ N}\cdot\text{m/rad}$；
- 执行器包含真实一阶电机滞后（时间常数 $\tau_m = 12\text{ ms}$）与力矩硬饱和 $|u| \le u_{\max} = 1.2\text{ N}\cdot\text{m}$；
- 底座横向路径伺服采用 $4\text{ rad/s}$、约 $0.9$ 阻尼的 PD 控制并受地坪最大摩擦力 $|F| \le M \mu g$ 截断；
- **标准复合扰动工况 `TurnScenario`（$5.0\text{ s}$，采样周期 $\Delta t = 5\text{ ms}$，共 `1,000` 帧）**：
  - $t \in [1.00, 1.85)\text{ s}$ 施加 $2.8\text{ m/s}^2$ 横向过弯参考加速度脉冲；
  - $t = 1.20\text{ s}$ 突发共速加载 $m_{\text{load}} = 0.5\text{ kg}$；
  - $t = 1.45\text{ s}$ 地面由干环氧（$\mu = 0.65$）骤切为湿环氧（$\mu = 0.25$），触发超出抓地极限的非计划滑移（$2.8 > 0.25 \times 9.80665 = 2.45\text{ m/s}^2$）；
  - 三种控制器共享完全一致的随机种子（默认 `seed = 41`）与 IMU 传感噪声（倾角 $\sigma_\phi = 0.0002\text{ rad}$，角速度 $\sigma_{\dot{\phi}} = 0.002\text{ rad/s}$）。

### 4.2 PID vs 一阶 SMC vs Super-Twisting 二阶 HOSMC 控制律

1. **抗饱和 PID（`PID`）**：
   $$u_{\text{raw}} = -70\,\phi - 2.6\,\dot{\phi} + u_I, \qquad \Delta u_I = -210\,\phi\,\Delta t \;\text{（仅在未饱和或退饱和方向积分）}$$
2. **一阶边界层滑模控制（`SMC`）**：
   定义滑模面 $s = \dot{\phi} + 20\,\phi$（20/s 极点），施加边界层宽 $0.05\text{ rad/s}$ 的继电控制：
   $$u = -u_{\max} \cdot \mathrm{clip}\!\left(\frac{s}{0.05},\; -1,\; 1\right)$$
   一阶 SMC 抗扰强，但高频切换直接作用在力矩输出 $u$ 上，导致剧烈力矩抖振（Chattering），易引起精密晶圆盒高频微振。
3. **超螺旋二阶高阶滑模控制（`SuperTwisting` / `HOSMC`）**：
   保持同一滑模面 $s = \dot{\phi} + 20\,\phi$，将不连续切换项移至内部积分状态 $v$ 的导数层，并按传感噪声尺度设置 $\epsilon = 0.02\text{ rad/s}$ 线性边界层与条件抗饱和积分（$\lambda = 2.0,\; \alpha = 10.0$）：
   $$\sigma = \mathrm{clip}\!\left(\frac{s}{\epsilon},\; -1,\; 1\right), \qquad u = \mathrm{clip}\!\left(u_{\text{ff}} - \lambda\sqrt{|s|}\,\sigma + v,\; \pm u_{\max}\right), \qquad \dot{v} = -\alpha\,\sigma$$
   连续项 $-\lambda\sqrt{|s|}\,\sigma$ 提供快速有限时间收敛，积分项 $v$ 在线估计并抵消载荷阶跃与湿滑突变引起的未知扰动力矩，从而在**大幅压低抖振的同时保留强鲁棒性**。

### 4.3 三类控制器同条件实测对比表（`benchmarks/signature_metrics.py`）

#### 表 4-1：急弯 + 0.5 kg 加载 + 湿滑突变工况对比（`seed = 41` 及 20 个种子全区间）

| 控制器 | 峰值倾角 (deg) | 末秒稳态 MAE (deg) | 恢复时间至 $\pm 0.03^\circ$ (s) | 力矩总变差 TV ($\text{N}\cdot\text{m}$) | 最大横向偏移 (m) | 20 种子峰值倾角范围 (deg) | 20 种子力矩总变差范围 ($\text{N}\cdot\text{m}$) | 单帧仿真耗时 ($\mu\text{s/frame}$)* |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `PID` | `0.3559` | `0.0029` | `0.960` | `6.46` | `0.0362` | `0.3488–0.3623` | `5.99–6.50` | `3.929` |
| `SMC`（1 阶） | `0.0773` | `0.0025` | `0.075` | `69.14` | `0.0362` | `0.0720–0.0842` | `65.96–71.76` | `4.016` |
| **`HOSMC`**（Super-Twisting） | **`0.0639`** | `0.0032` | **`0.080`** | **`30.21`** | `0.0362` | `0.0599–0.0978` | `28.04–33.97` | `5.239` |

> *注：单帧仿真耗时来自 `test_hardware_closed_loop.TimingTests.test_microbenchmark`（含完整动力学积分、噪声生成、电机滞后与帧记录，5 次全仿真 1,000 帧中位数）。

**客观工程权衡解读（零夸大）**：
- 相对 `PID`，`HOSMC` 将峰值托盘倾角降低 **82.0%**（`0.3559°` → `0.0639°`），扰动恢复时间缩短 **12.0×**（`0.960 s` → `0.080 s`）；
- 相对一阶 `SMC`，`HOSMC` 在保持同等级峰值抗扰与恢复速度的同时，将实际电机力矩总变差（抖振指标）降低 **56.3%**（`69.14` → `30.21 N·m`）；
- **坦诚权衡**：`HOSMC` 的力矩总变差仍是 `PID`（`6.46 N·m`）的 **4.68×**，稳态末秒 MAE（`0.0032°`）与恢复时间（`0.080 s`）略逊于 `SMC`（`0.0025°` / `0.075 s`），且在 20 个随机种子下 `HOSMC` 与 `SMC` 的峰值倾角区间（`0.0599°–0.0978°` vs `0.0720°–0.0842°`）存在重叠。

### 4.4 IMU / 轮速差检滑逻辑与反向降权机制（`SlipDetector`）

[`planner/hardware_dynamics.py`](../../planner/hardware_dynamics.py) 中的 `SlipDetector`（默认轮半径 $r_w = 0.08\text{ m}$、轮距 $B = 0.50\text{ m}$）通过比对编码器差分航向角速度与陀螺仪实测角速度实现在线打滑检测：

$$v_L = \omega_L r_w, \quad v_R = \omega_R r_w, \quad \omega_{\text{enc}} = \frac{v_R - v_L}{B}, \qquad \Delta\omega = \omega_{\text{enc}} - \omega_{\text{gyro}}$$

$$\rho_{\text{slip}} = \frac{|\Delta\omega| \cdot B}{\max(\max(|v_L|, |v_R|),\; v_{\min})}, \qquad v_{\min} = 0.08\text{ m/s}$$

- **双门限与连续帧去抖**：当满足绝对残差 $|\Delta\omega| \ge 0.12\text{ rad/s}$ **或**（高速门控 $\max(|v_L|, |v_R|) \ge 0.08\text{ m/s}$ 且无量纲滑移比 $\rho_{\text{slip}} \ge 0.10$）时标记疑似滑移；必须连续 `confirm_samples = 3` 帧满足才切换报警态（在 100 Hz 闭环中对应 `30 ms` 去抖窗口，兼顾快速性与抗单帧毛刺）。
- **有界降额与保守摩擦先验反馈**：一旦触发报警，计算有界严重度 $s_{\text{slip}} = \min(1.0, \max(0.10, \rho_{\text{slip}}))$ 与降额系数 $f = 1.0 - 0.65\,s_{\text{slip}}$，向下游输出：
  $$v_{\text{rec}} = f \cdot v_{\text{req}}, \qquad \mu_{\text{seg}} = \min\!\left(\mu_{\text{wet}},\; f \cdot \mu_{\text{nom}}\right)$$
  当单帧短暂跌落但报警尚未撤销时保留上一帧严重度，避免车速指令锯齿抖动。
- **诚实可观测性边界**：源码明确声明该残差模型属于差速航向异常检测器——无法识别哪一侧轮打滑，也无法独立观测双轮完全对称的共模空转或纯横向侧滑，需结合外部扫描校准共同兜底。

---

## 第 5 章：Layer 4 · 周期扫描校准与预期线路锁轨硬护栏 | Sensor Fusion & Corridor Guardrail

### 5.1 航位推算漂移与 5 Hz 周期 LiDAR/视觉校准（`planner/sensor_fusion.py`）

仅靠轮速编码器在湿滑地坪行驶时，单侧车轮空转会使编码器“以为车辆沿直线正常行驶”，实际车身却已严重偏航漂移出安全走廊。[`planner/sensor_fusion.py`](../../planner/sensor_fusion.py) 构造了 100 Hz 闭环（$\Delta t = 0.01\text{ s}$，`1,000` 帧）的直巷湿滑工况（`aisle_m = 1.40 m`，巡航 `1.05 m/s`，第 `3.0–4.5 s` 右轮产生 `14%` 接触速度损失，两端各有 `0.1 s` 渐变斜坡），以两状态局部 EKF（`CorridorEstimator`）对比“仅轮速里程计”与“轮速 + 陀螺仪 + 5 Hz 周期壁面扫描校准”：

1. **航位推算预测步（`predict()`）**：
   - 状态向量为 $(y, \psi)$（相对中心线的横向偏移与航向角），初始标准差 $\sigma_y = 0.003\text{ m}$、$\sigma_\psi = 0.002\text{ rad}$；
   - 正常滚动时融合角速度 $\omega = 0.8\,\omega_{\text{gyro}} + 0.2\,\omega_{\text{enc}}$；一旦 `SlipDetector` 报警，**立刻丢弃受污染的编码器航向，纯用 $\omega_{\text{gyro}}$ 递推**；
   - 过程噪声随时间、行驶距离与滑移比 $\rho_{\text{slip}}$ 二次增长：
     $$q_y = 0.0003^2 \Delta t + |\Delta s|\!\left(0.0015^2 + (0.08\,\rho_{\text{slip}})^2\right), \qquad q_\psi = 0.0005^2 \Delta t + |\Delta s|\!\left(0.0015^2 + (0.06\,\rho_{\text{slip}})^2\right)$$
     通过雅可比 $F = \begin{bmatrix} 1 & \Delta s \cos(\psi + \Delta\psi/2) \\ 0 & 1 \end{bmatrix}$ 传播协方差 $P = \begin{bmatrix} P_{yy} & P_{yh} \\ P_{yh} & P_{hh} \end{bmatrix}$。
2. **周期性 LiDAR / 视觉标线校准更新步（`correct()`）**：
   - 每 `scan_every = 20` 帧（5 Hz，1,000 帧共 `50` 次校准）观测巷道两侧墙体/地面标线，获得带独立噪声的横向与航向扫描量测（$\sigma_{y,\text{scan}} = 0.006\text{ m}$，$\sigma_{\psi,\text{scan}} = 0.004\text{ rad}$），通过两步标量卡尔曼更新显式压缩 $P_{yy}$ 与 $P_{hh}$（经单测逐帧断言每次校准均严格满足 $P_{yy}^+ < P_{yy}^-$ 且 $P_{hh}^+ < P_{hh}^-$）。
3. **动态 $3\sigma$ 净距门控与 Super-Twisting 航向锁轨**：
   - 每帧将后验标准差 $\sigma_{\text{loc}} = \sqrt{P_{yy}}$ 实时送入 `effective_clearance(0.20, sigma_loc)` 与 `aisle_feasible()`，同时结合 `corner_limits(0.30, mu_seg, 1.05)` 钳制车速请求；
   - 航向闭环采用带前馈的 Super-Twisting 控制器（滑模面 $s = \psi + 2y$，已知前馈 $-2 v_{\text{enc}}\sin\psi$，参数 $\lambda = 1.6,\; \alpha = 1.8,\; \epsilon = 0.012,\; u_{\max} = 0.85\text{ rad/s}$）抑制未知打滑偏航扰动。

#### 表 5-1：湿滑地坪 1,000 帧直巷闭环融合实测对照（`seed = 23` + 20 种子最差值）

| 观测策略 | 真实在线率（True on route） | 自认在线率（Believed） | 最大真实偏移 (m) | 最大定位 $\sigma_{\text{loc}}$ (m) | $3\sigma$ 动态净距 $c_{\text{eff}}$ 区间 (m) | 校准次数 | 检滑报警延迟 (ms) | 20 种子最差真实在线率 | 20 种子最差真实偏移 (m) |
|---|---:|---:|---:|---:|---|---:|---:|---:|---:|
| 仅轮速里程计（`wheel only`） | `36.9%` | `100.0%` | `2.6112` | `0.0321` | `[0.2090, 0.2964]` | `0` | `—` | `36.8%` | `2.6199` |
| **轮速 + 陀螺仪 + 5 Hz 扫描校准** | **`100.0%`** | `100.0%` | **`0.0060`** | **`0.0064`** | **`[0.2059, 0.2191]`** | `50` | **`70`** | **`100.0%`** | **`0.0110`** |

> **关键闭环细节**：在 `wheel + gyro + scan` 模式下，右轮于 `3.00 s` 出现接触速损后，系统在第 `70 ms` 确认打滑（累计 `141` 帧保持报警），期间路段摩擦先验降额至 $\mu_{\text{seg}} = 0.25$，物理实际车速主动压降至 `0.788 m/s` 以下，驶离湿滑带后自动平稳恢复至 `> 1.0 m/s` 巡航；全 1,000 帧（含双护栏审计与 EKF）仿真总耗时仅 `51.656 ms`（约 **`51.7 μs/帧`**）。相反，仅依赖轮速里程计时，系统自始至终“自信”地报告 `100.0%` 在线，真实车身却已漂移出预期路线 **`2.61 m`**。

### 5.2 前向可视视距与预期线路安全走廊硬护栏（`planner/corridor_guard.py`）

[`planner/corridor_guard.py`](../../planner/corridor_guard.py) 实现逐帧闭环安全审计与限速护栏，所有比率均以**全部输入帧（含非法帧、停滞帧与制动尾段）**为分母，杜绝“过滤失败样本刷高在线率”的统计漏洞：

- **默认安全参数（合成 10 Hz 基线）**：横向偏差硬上限 `e_max = 0.10 m`、盲区限速 `blind_limit_mps = 0.30 m/s`、采样周期 `dt_s = 0.10 s`、指令延时 `reaction_s = 0.15 s`（总延时 $\tau_{\text{delay}} = 0.25\text{ s}$）、硬制动减速度 `brake_mps2 = 0.80 m/s²`、舒适加速度斜率 `slew_mps2 = 0.45 m/s²`、障碍驻停缓冲 `obstacle_buffer_m = 0.30 m`。
- **10 类逐帧硬违规审计**：`invalid_frame`（NaN/越界/类型异常）、`progress`（里程倒退或超速跳变）、`lateral`（$|e_{\text{lat}}| > e_{\max}$）、`aisle`（含偏移后超出直行或转角巷宽）、`keep_out`（禁行标记或实测位置闯入禁行多边形）、`blind`（盲区超速）、`speed`（超路段/车型限速）、`intrusion`（障碍圆侵入车体扫掠包络）、`stopping`（当前速度所需制动距离 $d_{\text{stop}} = v\tau_{\text{delay}} + \frac{v^2}{2b}$ 大于前方已确认自由距离 `free`）、`approach_speed`（临近下游低速段未提前减速）。
- **四态确定性动作机与安全优先原则**：
  1. `ON_TRACK`：零违规且完全满足操作员期望速度；
  2. `SPEED_CLAMP_BALANCE`：按舒适减速度斜率提前降速或受下游限速/盲区/障碍安全反函数 `_speed_for()` 钳制；
  3. `REROUTE_VERIFIED_CORRIDOR`：**仅在路口完全静止、横向偏差为零且前向视距内确认障碍时**，校验并切换至调用方提供的合法备选后缀走廊（经单测验证拒绝 6 类非法备选与行进中切换）；
  4. `BALANCED_SAFE_HOLD`：出现任何违规、进入障碍停靠带（`gap <= v_max * dt`）或目标速度 $\le 0$ 时，**安全压倒舒适**，立即下发 `0.0 m/s` 制动指令。

#### 表 5-2：走廊护栏典型边界与可控/不可控突障实测汇总（[`test_signature_features.py`](../../tests/test_signature_features.py)）

| 验证场景（`sample_fab`, `1x1`） | 帧数 | 观测在线率 `observed_lock_ratio` | 授权运动率 `verified_movement_ratio` | 最大横向偏移 (m) | 护栏干预动作分布与实测边界 |
|---|---:|---:|---:|---:|---|
| 正常巡航（`clear`） | `120` | `100.0%` | `100.0%` | `0.01` | `0` 次干预，全程 `ON_TRACK` |
| 盲区 + 周期横向扰动（`disturbed`） | `120` | `100.0%` | `100.0%` | `0.08` | `40` 次 `SPEED_CLAMP_BALANCE`，`0` 次盲区/禁行违规 |
| 可控突障带 150 ms 延时制动（`simulate_braking`） | `50` | `100.0%` | `68.0%`（34/50） | `0.02` | `0.8 m/s` 于 `2.0 m` 处见障（所需 $d_{\text{stop}} = 0.60\text{ m}$）；`ON_TRACK: 19 / SPEED_CLAMP: 15 / SAFE_HOLD: 16`；停稳后剩余净距 **`0.3415 m`**（`> 0.30 m` 缓冲），全程制动裕度 $\ge$ **`0.2924 m`** |
| 不可控障碍直接闯入包络（`intrusion`，负对照） | `120` | `75.0%`（90/120） | `75.0%` | `0.01` | `30` 次 `BALANCED_SAFE_HOLD`（记 `30` 次 `intrusion` 与 `4` 次 `stopping` 违规），诚实体现物理无法瞬停的边界 |

---

## 第 6 章：验证边界、工程诚实性声明与 2/18 Briefing 后集成路线 | Verification Scope & Honest Boundaries

### 6.1 288 项自动化单元测试分布与一键复验命令

**一键复验命令**（纯标准库，零外部依赖）：
```powershell
py -m unittest discover -s tests -v
```

当前实测结果：**288 / 288 全绿，0 失败，0 跳过**，单进程顺序运行约 1–2 分钟，视机器负载而定（Sprint 3 基线为 195 项、21.787 s）：

| 测试文件 | 用例数 | 核心验证范围 |
|---|---:|---|
| [`test_signature_features.py`](../../tests/test_signature_features.py) | `36` | 编队载重/外悬/矩阵转角（8）、平衡模式权衡/速度剖面（9）、走廊护栏延迟制动/切换/负对照（19） |
| [`test_corridor_alt.py`](../../tests/test_corridor_alt.py) | `22` | `sample_fab` 全节点对与全入边朝向 Oracle 对比、120 轮随机动态增减障/提降速、地标可采纳性与大图加速校验 |
| [`test_hardware_closed_loop.py`](../../tests/test_hardware_closed_loop.py) | `22` | `corner_limits` 与 $3\sigma$ 净距（4）、`SlipDetector` 去抖降额（4）、`HOSMC` 三方对照（4）、EKF 校准与 1,000 帧湿滑闭环（9）、微基准（1） |
| [`test_heading_and_risk.py`](../../tests/test_heading_and_risk.py) | `20` | 航向转向代价 A\* 原型与三角分布清障风险决策 |
| [`test_server.py`](../../tests/test_server.py) | `18` | 本地 HTTP/JSON 桥接服务接口契约、参数校验与异常处理 |
| [`test_algorithms.py`](../../tests/test_algorithms.py) | `16` | Dijkstra / A\* / D\* Lite 全节点对穷举 Oracle 最优性与随机变更增量一致性 |
| [`test_edge_cases.py`](../../tests/test_edge_cases.py) | `16` | 非连通图、零长度查询、极端几何与边界输入健壮性 |
| [`test_constraints.py`](../../tests/test_constraints.py) | `14` | 净宽、多边形禁行区、任意转角扫掠包络与最短路拒因诊断 |
| [`test_decision.py`](../../tests/test_decision.py) | `11` | `Wait-vs-Detour` ETA 对比、临界清障时间 $T_{\text{clear}}^*$ 与 `safe_hold` 逻辑 |
| [`test_cli.py`](../../tests/test_cli.py) | `7` | CLI 中英文本 / 严格 JSON 输出与退出码 `0/1/2` |
| [`test_web_bridge.py`](../../tests/test_web_bridge.py) | `7` | 前端 [`simulation/index.html`](../../simulation/index.html) 与 Python 核心同图同车型一致性校验 |
| [`test_map_loader.py`](../../tests/test_map_loader.py) | `6` | Schema v1 地图/车型/场景强校验与边长下界断言 |
| [`test_hil_protocol.py`](../../tests/test_hil_protocol.py)（Sprint 4） | `49` | 帧编解码、CRC、流式重同步、看门狗与故障注入 |
| [`test_geometry_envelope.py`](../../tests/test_geometry_envelope.py)（Sprint 4） | `31` | 扫掠轮廓、直角弯净宽、抗倾覆包络与现有模型对照 |
| [`test_multi_scenario_e2e.py`](../../tests/test_multi_scenario_e2e.py)（Sprint 4） | `9` | 软件耦合流程的端到端合成场景 |
| [`test_adaptive_planner.py`](../../tests/test_adaptive_planner.py)（Sprint 4） | `4` | `auto` 的后端选择与精确性 |
| **合计** | **`288`** | **100% 通过（0 Failed, 0 Skipped）** |

### 6.2 严格边界对照：已验证能力 vs 尚未完成项

为了确保面向评委的技术陈述 100% 严谨、绝不越界宣称，下表严格区分“**当前代码已验证**”与“**尚未完成事项**”：

| 技术维度 | 当前已由 288 项单测验证的能力（含 Sprint 4） | 尚未完成的耦合与工程演进项 |
|---|---|---|
| **Layer 1 · 核心地图、车型与主求解器** | `PlanningGraph`、`Dijkstra` / `A*` / `D* Lite` / `CorridorAltPlanner` 均已在合成图与占位 `Class A/B/C` 上实现 `< 1e-9 s` 精确最优与零违规；`corridor_alt` 与按地图结构选择后端的 `auto` 已注册至 `make_planner` 与 CLI | 1. 编写非侵入式官方地图适配器（WBS `B4`）替换全部合成占位地图与 3 类正式车型规格；<br>2. 在官方真实规模地图上复测 `astar` / `corridor_alt` / `auto` 的 P50/P95/P100 与冷启动，依据实测结果**校准 `auto` 的阈值并决定默认算法**（WBS `A7` / `B5`）；<br>3. 按官方说明会答复（见 [2/18 提问清单](../briefing-questions-2027-02-18.md)）确认是否增补单向边、转弯时间惩罚或连续坐标起终点投影 |
| **Layer 2 · 编队、平衡规划与 $3\sigma$ 净距** | `select_formation()` 已完成 `1x1 / 1x2 / 2x2` 路线级包络筛选；`BalancePlanner` 在独立 Dijkstra 状态空间上完成 `FASTEST` vs `ABSOLUTE_BALANCE` 精确对比；`corner_limits()` 与 `effective_clearance()` 通过边界单测；`coupled_pipeline.py` 已把实时 $c_{\text{eff}}$ 与横向限速用于重新选路；`geometry_envelope.py` 可计算精确直角弯净宽与抗倾覆限速（占位参数，须与打滑限速取较小值，未接入规划器） | 1. 将 `BalancePlanner` 的平衡代价与可采纳缩放欧氏启发式整合进高速 A\* 路径（消除独立 Dijkstra 在大图上的速度短板），并视官方需求补齐连续 Jerk 上限与 $\phi_{\max}$ 硬剪枝；<br>2. 将 $w_s J_{\text{slip}}$ 写入寻路代价，并把耦合流程接入 CLI 与本地接口；<br>3. 若启用 `2x2` 深入仿真，补充刚性连杆轮速差与转向同步动力学模型 |
| **Layer 3 · HOSMC 与检滑反馈** | `simulate_turn()` 已在同源噪声与电机滞后下完成 `PID` / `SMC` / `HOSMC` 20 种子统计对照；`SlipDetector` 已在 `simulate_corridor()` 中实现 `70 ms` 去抖检滑与实时降速/摩擦先验降额。两者均未接入 `coupled_pipeline.py` | 1. 打通 `SlipDetector` 报警到 Layer 1 `PlanningGraph.set_speed_limit()` / 重规划器的自动事件桥接，使湿滑路段自动触发全局绕行评估；<br>2. 若后续进入实体测试（严格排在 `2027-03-28` 主线 v1.0 冻结之后并受 `2027-05-09` Go/No-Go 门控），须先开展实机惯量、轮径、摩擦曲线与陀螺仪零偏标定 |
| **Layer 4 · 扫描校准与走廊护栏** | `CorridorEstimator` + `CorridorGuard` 已在 1,000 帧直巷湿滑闭环与 50 帧延迟制动中验证 `100%` 真实在线率与 `0.3415 m` 制动净距；单测覆盖合法切换与 6 类非法备选拒绝；`coupled_pipeline.py` 可在路口静止时根据扫描入侵自动调用 `decide()` / `decide_risk()`，并把备选路线交给护栏校验；网页已加入 Phase 2 打滑注入与控制波形演示（浏览器内独立仿真） | 1. 将 `CorridorGuard` 扩展为显式 2D 扇区视场（Scan Cone）射线模型；行驶途中目前只能限速或停车，不能直接换路；<br>2. 补充多障碍、扫描丢包与离群点（Outlier Rejection / Mahalanobis 门限）鲁棒性仿真测试；<br>3. 让 [`simulation/index.html`](../../simulation/index.html) 直接调用 Python 耦合流程（WBS `C4`） |
| **外部接口 · 软件协议层** | [`hil_protocol.py`](../../planner/hil_protocol.py) 已通过软件协议层与故障注入测试：CRC-16 帧、流式解码、超时/急停/超限进入 `SAFE_HOLD` | 只使用合成字节，未连接真实底盘，不代表硬件在环验证或安全认证，也不保证硬实时；阈值为占位值，未与规划器相连 |

> [!WARNING]
> **零越界宣称原则**：本文引用的全部 `100.0%` 在线率、`0.0639°` 峰值倾角与 `7.11×` 加速比均对应**明确标注的合成场景与固定随机种子**，用于证明算法机制与架构正确性，**不构成实机物理安全保证，也不直接等同于 2027-02-18 后官方地图上的最终评测成绩**。

---

## 第 7 章：深度评委技术答辩 Q&A | Judge Defense Playbook (8 High-Stakes Questions)

以下 8 条问答覆盖美光赛道技术评委最可能发起的深度技术追问。每条均提供**可直接用于英文决赛口述的核心答辩口径（English Core Defense）**与**中文深度技术拆解**。

---

### Q1 · 纯软件竞赛赛道为何要建模硬件物理动力学与 HOSMC 控制？是否偏题或拖慢现场测速？
*Why model hardware dynamics and HOSMC control in a pure software pathfinding track? Does this distract from the core problem or hurt live calculation speed?*

- **English Core Defense**:
  > *"It strengthens our software core without touching live speed by a single microsecond. We follow a strict 70/20/10 baseline-first architecture: all mandatory Micron Class A/B/C benchmarks, arbitrary start-goal queries, and live speed checks run 100% on Layer 1 (`PlanningGraph` + `A*` / `Corridor-ALT`) with zero physical-controller code in the call path. Layers 2–4 exist as orthogonal pure-software verification modules showing that our planned paths aren't just geometrically collision-free—they respect cleanroom epoxy traction limits, wafer-tray tilt bounds, and $3\sigma$ localization uncertainty."*
- **中文深度技术拆解**：
  1. **零侵入测速保护**：官方必测主线走 `planner/graph.py` + `planner/algorithms/`，压根不导入 `hosmc_controller.py` 或 `sensor_fusion.py`，因此对现场实测计算速度的额外开销严格为 **`0 ms`**；
  2. **命中工业痛点与 Algorithmic Novelty**：半导体晶圆厂搬运一盒 300 mm 晶圆最忌讳“几何上绕过去了，物理上急弯甩飞或湿滑飘出走廊”。用纯软件动力学仿真量化证明路径的物理可跟踪性，正是高水平工业级 AI 规划器区别于纯教科书栅格寻路的核心含金量；
  3. **资源纪律**：零实体硬件依赖、零 ROS 2 主线绑定，全部 288 项测试可在笔记本上离线跑完，顺序运行约 1–2 分钟。

---

### Q2 · 为什么选择 Super-Twisting HOSMC 而不是工业界最常见的 PID 或标准一阶 SMC？
*Why choose Super-Twisting Second-Order HOSMC over standard industrial PID or first-order SMC?*

- **English Core Defense**:
  > *"Wafer-carrier stabilization faces a dual requirement: rejecting sudden lateral-force and payload steps fast, while avoiding high-frequency actuator chatter that excites micro-vibrations in a FOUP. Under identical 12 ms motor lag, IMU noise, 0.5 kg load step, and wet-epoxy skid, PID is smooth (`6.46 N·m` torque variation) but suffers `5.6×` higher peak roll (`0.3559°`) and `12×` slower recovery (`0.960 s`). First-order SMC suppresses peak roll (`0.0773°`) but triggers severe chattering (`69.14 N·m`). Super-Twisting HOSMC moves switching to the derivative layer—matching fast recovery (`0.080 s`) and low peak roll (`0.0639°`) while cutting torque total variation by 56.3% (`30.21 N·m`)."*
- **中文深度技术拆解**：
  1. **实测三角权衡清晰透明**：引用表 4-1 精确数据——PID 胜在平滑但面对 `2.8 m/s²` 急弯 + 载荷阶跃 + 湿滑突变时峰值倾角飙升至 `0.3559°`、恢复耗时 `0.960 s`；一阶 SMC 虽然把倾角压到 `0.0773°`，但边界层内高频切换把实际力矩总变差推高至 `69.14 N·m`；
  2. **Super-Twisting 的数学优势**：控制律 $u = -\lambda\sqrt{|s|}\,\text{sat}(s/\epsilon) + v$（$\dot{v} = -\alpha\,\text{sat}(s/\epsilon)$）是连续信号，利用积分通道 $v$ 实时抵消持续侧向扰动，在同条件下将力矩变差砍半以上（降至 `30.21 N·m`）；
  3. **工程诚实度**：主动向评委说明 HOSMC 的力矩变化仍是 PID 的 `4.68×`，且 20 种子下与 SMC 的峰值倾角范围略有重叠——体现基于实测数据而非论文口号的选型态度。

---

### Q3 · 陀螺仪/轮速差打滑检测与 $3\sigma$ 定位净距膨胀如何与底层核心寻路解耦？
*How are gyro/wheel-odometry slip detection and $3\sigma$ clearance inflation decoupled from the core pathfinding engine?*

- **English Core Defense**:
  > *"Through clean, immutable data contracts. Core pathfinding only consumes two normalized fields on `PlanningGraph`: per-edge effective speed limits (`set_speed_limit()`) and per-robot safety clearance (`Robot.clearance_m`). `SlipDetector` runs independently on synchronized wheel and gyro rates and outputs a bounded speed factor and conservative `segment_mu`, while `CorridorEstimator` outputs posterior $\sigma_{\text{loc}}$ into `effective_clearance()`. Today the uncertainty path is coupled in software simulation: `coupled_pipeline.py` replans with the inflated clearance at each stopped junction. The slip alarm does not trigger replanning yet. Neither path required changes inside Dijkstra, A\*, or Corridor-ALT."*
- **中文深度技术拆解**：
  1. **接口解耦机制**：底层搜索算法只认“边时间数组 `graph.time[]`”和“有效通道可行性”，完全不需要知道速度下调是因为官方限速、人工封堵还是 `SlipDetector` 触发的摩擦降额；
  2. **现状边界坦诚说明**：当前仓库中，`SlipDetector` 与 `CorridorEstimator` 已在 [`sensor_fusion.py`](../../planner/sensor_fusion.py) 闭环内驱动 `aisle_feasible()` 与 `CorridorGuard` 实时降速。[`coupled_pipeline.py`](../../planner/coupled_pipeline.py) 已能在路口静止时按膨胀后的净距重新选路，但 `SlipDetector` 报警仍不会自动触发全局绕行（列于第 6.2 节）；
  3. **可插拔可回退**：官方必测模式下 $\sigma_{\text{loc}} = 0$、默认干地坪无滑，自动零开销退化回标准静态净距 $c_{\text{safe}}$。

---

### Q4 · Corridor-ALT 既然在 `sample_fab` / `medium_fab` 小图上慢于 A\*，比赛现场万一官方地图较小怎么办？
*Since Corridor-ALT is slower than plain A\* on `sample_fab` and `medium_fab`, what if Micron's official map turns out to be small?*

- **English Core Defense**:
  > *"That is exactly why we benchmarked across five scales—from 21 nodes to 3,638 nodes—and kept `astar` as our default rather than blindly forcing `corridor_alt` everywhere. On 21–98 node maps, plain `astar` already solves in `14–40 μs`, so `corridor_alt`'s fixed `~20 μs` setup overhead isn't amortized yet (`0.46×` and `0.84×` P50). We have since added a deterministic router, `--algo auto`: it picks `astar` for small or dense maps and `corridor_alt` for long-corridor maps. It is not free: large maps pay an index build on first use, and on a dense grid it brings no gain. We will calibrate its thresholds on the official map before changing the default."*
- **中文深度技术拆解**：
  1. **直面实测不遮掩**：承认在 21 节点 `sample_fab`（`0.0311` vs `0.0143 ms`）和 98 节点 `medium_fab`（`0.0473` vs `0.0399 ms`）上，`astar` 已经快到十几微秒，任何额外预处理挂接开销都会显形；
  2. **尾部延迟与大图优势互补**：即便在 `medium_fab` 上，`corridor_alt` 的 P95/P100 尾部耗时（尤其是重规划 P95 `0.0686` vs `0.2491 ms`，快 `3.63×`）已反超 `astar`；到了 `fab_1200` / `fab_3600` 更是达到 `3.75×–7.11×`（P50）与 `9.99×–16.97×`（P95/P100）；
  3. **自适应方案已实现**：`auto` 对每张图按节点数与可收缩走廊比例分类一次，小图与密集图跑 `astar`、长走廊图跑 `corridor_alt`。代价是大图首次查询要构建索引（冷启动 33.274 ms，A\* 为 1.563 ms），密集网格没有收益；阈值待 2/18 后用官方地图校准。

---

### Q5 · 动态加障碍后，ALT 地标距离不会失效吗？如何从数学上保证 100% 可采纳性与最优性？
*After dynamic blockages are added, don't the precomputed ALT landmark distances become invalid? How do you mathematically guarantee 100% admissibility and optimality?*

- **English Core Defense**:
  > *"They stay 100% admissible without recomputation by the triangle inequality and monotonicity of shortest paths. Precomputed potentials satisfy $P_L(x) - P_L(y) \le d_0(x, y)$ on the unblocked map. Blocking or slowing an aisle can only increase real travel times, so $d(x, y) \ge d_0(x, y) \ge P_L(x) - P_L(y)$ always holds—no overestimation is ever possible. Even if a temporary speed limit exceeds the mapped limit, `CorridorIndex.sync()` tracks the minimum speed-up ratio $r = \min(t / t_0) < 1$ and multiplies every landmark bound by $r$, preserving exact optimality across both slowdowns and speed-ups."*
- **中文深度技术拆解**：
  1. **加障单调性证明**：离线表基于无障碍基准边时 `self.base` 构建，正向势 $P_L^{\text{toward}}(x) = d_0(x, L)$ 与反向势 $P_L^{\text{away}}(x) = -d_0(L, x)$ 满足 $P_L(x) - P_L(y) \le d_0(x, y)$。新增封堵（$t(e) = \infty$）或限速下降（$t(e) > t_0(e)$）只会抬高真实最短路 $d(x, y) \ge d_0(x, y)$，下界只会更保守、绝不超估；
  2. **连“提速”边界也已严密闭环**：源码中 `self.ratio` 捕获所有快于默认限速的边，并在线用 $r = \min(t / t_0)$ 缩放地标差值与目标出口剩余时间（`left /= ratio`）；
  3. **穷举与随机测试佐证**：[`test_corridor_alt.py`](../../tests/test_corridor_alt.py) 对 `sample_fab` 全节点对、全入边朝向及 120 轮含封堵/解封/提速/降速的随机动态图逐一断言与 Dijkstra 误差 `< 1e-9 s`，且 `LandmarkTest.test_bounds_stay_admissible_after_blockages` 专门验证封堵前后**全部**地标界均满足 $h \le d_{\text{true}} + 10^{-9}$。

---

### Q6 · 平衡加权代价 $J_{\text{balance}}$ 会不会破坏 A\* 启发式可采纳性？
*Does adding the balance cost term $J_{\text{balance}}$ break A\* heuristic admissibility?*

- **English Core Defense**:
  > *"No—and we distinguish cleanly between our current implementation and our planned A\* upgrade. Today, `BalancePlanner` runs exact Dijkstra over the `(edge, entry_speed, previous_turn)` state space, so it needs no heuristic and is guaranteed globally optimal for its velocity policy. For the planned A\* acceleration, because every balance penalty term (`lateral²`, turn angle², `shock`, `flatness`) is strictly nonnegative and $w_b \ge 0$, the scaled Euclidean lower bound $h(s) = w_t \cdot d_{\text{euclid}}(v, g) / v_{\max} \cdot (1 - 10^{-9})$ remains mathematically admissible and consistent for any $w_t > 0, w_b \ge 0$."*
- **中文深度技术拆解**：
  1. **严格区分现状与规划**：先诚实说明当前 [`planner/balance_planner.py`](../../planner/balance_planner.py) 为了在“巷道 × 入口速度 × 连续转弯历史”扩展状态空间上追求绝对精确最优，采用的是独立 **Dijkstra**（无启发式、天然精确最优），当前实测 `sample_fab` `0.197 ms`、`medium_fab` `2.249 ms`；
  2. **数学可采纳性证明**：由于 $J_{\text{balance}}$ 全部由平方项与非负物理项构成且 $w_b \ge 0$，任意单步复合转移代价满足 $c(s, t) = w_t t_{\text{leg}} + w_b J_{\text{balance,leg}} \ge w_t t_{\text{leg}} \ge w_t \cdot d_{\text{euclid}} / v_{\max}$，故缩放时间下界启发式对任意 $w_b \ge 0$ 严格可采纳且一致，未来迁移至 A\* 或 Corridor-ALT 不会引入次优风险。

---

### Q7 · 纯软件仿真中如何证明激光/视觉周期校准和扫描走廊护栏不是“纸上谈兵”？
*In a pure-software simulation, how can you prove that periodic scan calibration and the corridor guardrail aren't just wishful thinking?*

- **English Core Defense**:
  > *"By enforcing strict truth-versus-belief separation and including failure negative controls. In `simulate_corridor()`, the operating guard and controller never see ground truth—they only consume noisy wheel encoders, biased gyro rates, and 5 Hz noisy wall scans—while an independent evaluation guard audits true physical position on all 1,000 frames. Under identical noise streams and a 14% wet-patch wheel slip, wheel-only odometry reports `100%` believed compliance while drifting `2.6112 m` off-route (`36.9%` true compliance); enabling gyro + 5 Hz scan calibration detects slip in `70 ms` and holds true compliance at `100.0%` (`0.0060 m` max drift). We also explicitly test an unavoidable intrusion case where the guard logs `25%` violation frames, proving we never hide physical braking limits."*
- **中文深度技术拆解**：
  1. **真值与观测严格隔离**：[`test_hardware_closed_loop.py`](../../tests/test_hardware_closed_loop.py) 中的 `test_no_slip_counterfactual_and_no_truth_feedback` 甚至专门做了反事实断言——仅轮速模式下改写物理滑移导致真实轨迹大漂移时，控制器指令与观测审计逐帧完全不变，数学级证明**零真值泄露（Zero Ground-Truth Leakage）**；
  2. **全帧分母 + 负对照审计**：`CorridorGuard` 将非法帧、静止帧、制动尾段和突闯违规帧全部纳入分母；在障碍直接闯入包络的负对照测试中如实输出 `75.0%` 在线率（`30/120` 违规），在 150 ms 延时半步长植物积分测试中精确校验每 `50 ms` 的物理位移与禁行区距离；
  3. **同样诚实声明边界**：当前闭环未模拟扫描丢包、环境遮挡离群点与实机轮胎动力学，这正是 2/18 后仿真加固与实机前标定的重点。

---

### Q8 · 2027-02-18 官方下发真实晶圆厂地图和 3 类固定车型后，当前 4 层闭环需要多大改动量？
*Once Micron releases the official fab map and three fixed robot classes on Feb 18, 2027, how much refactoring does this 4-layer stack require?*

- **English Core Defense**:
  > *"Almost zero refactoring inside the core solvers—just a thin adapter at the ingestion boundary. Our `FabMap` and `Robot` schemas are completely decoupled from file formats. Within one week of Feb 18, we plug in a non-invasive `micron_adapter` to ingest the official map and replace `micron_placeholder.json` with official Class A/B/C dimensions and speeds. All four layers—`PlanningGraph`, `Dijkstra`/`A*`/`D* Lite`/`Corridor-ALT`, `BalancePlanner`, and `CorridorGuard`—immediately inherit the official geometry for re-benchmarking, while our pre-drafted P0/P1 briefing questions lock down edge cases like one-way aisles or turn-time penalties on Day 1."*
- **中文深度技术拆解**：
  1. **非侵入式边界隔离**：[`planner/map_loader.py`](../../planner/map_loader.py) 与 [`planner/models.py`](../../planner/models.py) 将外部格式与内部规划数据结构完全解耦。2/18 获取官方题包后，仅需新增官方格式解析适配器并替换 3 类车型配置，Layer 1 全部算法与现有测试框架可复用；
  2. **高风险规则前置排查**：团队已提前定稿 [2027-02-18 Micron 说明会提问清单](../briefing-questions-2027-02-18.md)（按 P0/P1/P2 分级覆盖单向巷道、最小转弯半径、转弯耗时口径、连续坐标起终点与多车边界）；
  3. **清晰冻结节奏**：2/18 后 1 周内优先 100% 跑通官方必测基线与基准冻结，**2027-03-28 冻结主线可提交软件 v1.0**，随后在官方地图上校准 `auto` 阈值，并验证 Phase 2 耦合流程。

---

## 附录：全文核心数据一键复现命令清单 | Reproducibility Command Reference

以下命令均在仓库根目录使用纯 Python 标准库离线执行（零写入、不修改仓库文件）：

```powershell
# 1. 运行全量 288 项自动化单元测试（含 Layer 1–4 全部模块与微基准）
py -m unittest discover -s tests -v

# 2. 复现 Layer 2–4 编队、托盘平衡、PID/SMC/HOSMC 对照与湿滑融合闭环精确指标
py -m benchmarks.signature_metrics

# 3. 复现 Layer 1 Corridor-ALT vs Dijkstra / A* / D* Lite 五张合成图测速基准（标准输出）
py -m benchmarks.benchmark_speed_ace

# 4. 单点体验 Corridor-ALT 命令行求解（支持 sample_fab / medium_fab 与 JSON 输出）
py -m planner.cli --map configs/maps/sample_fab.json --robots configs/robot_classes/micron_placeholder.json --robot class_c --start S1 --goal G4 --algo corridor_alt

# 5. 复现 auto 自适应选择的热查询、重规划与冷启动数据（约 1–2 分钟）
py -m tests.test_adaptive_planner --benchmark
```
