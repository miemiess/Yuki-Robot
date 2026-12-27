# Yuki · AI-Driven Real-Time AMR Path Planner for Fab-Like Facilities
# Yuki · 面向类晶圆厂环境的 AI 实时 AMR 路径规划系统

> **NAISC 2027 · Local Track 03 (Micron Technology)**<br>
> **简体中文 / English Bilingual Edition** · [English Summary](README.en.md) · [Online Demo / 在线演示](https://miemiess.github.io/Yuki-Robot/?lang=en) · [中文演示](https://miemiess.github.io/Yuki-Robot/?lang=zh)

**Team / 参赛队伍**：`LUCA` · `ZOEY` · `YUCHEN` · `AIKO` *(3–5 members / 角色分工见文末)*<br>
**Status / 当前阶段**：Starter Architecture & Interactive Prototype Ready（起步架构与双语交互原型就绪，等待 2027-02-18 Micron Challenge Briefing 官方题包接入）

---

## 1. Track Positioning & Core Value Proposition | 赛道定位与核心价值

**Yuki** is a real-time, spatially aware Autonomous Mobile Robot (AMR) path planning and replanning system built for **NAISC 2027 Local Track 03 (Micron Technology)**.

In semiconductor fab-like facilities, geometric shortest paths frequently fail due to narrow aisles, keep-out zones, safety clearances, vehicle turning envelopes, and sudden congestion. Yuki addresses all three official judging pillars:

- **Algorithmic Novelty & Soundness（算法新颖性与严谨性）**：Unified multi-class spatial constraint checking (aisle width, keep-out zones, bilateral safety clearance, and swept turning envelope) combined with multi-algorithm benchmarking (**Dijkstra**, **Time-Weighted A\***, **D\* Lite** incremental replanning) and ETA-based **Wait-vs-Detour** decision modeling.
- **Presentation & Visualisation（展示与可视化效果）**：Zero-dependency bilingual interactive 2D web visualiser (runs offline on any standard laptop) paired with optional 3D CAD / physical modular two-wheel-legged robot (`Solo R4.1 DD`) validation, illustrating how abstract fab path planning translates onto real AMR chassis and cooperative `1×2` payload transport.
- **Live Calculation Speed（现场实测计算速度）**：Standalone lightweight planner engine decoupled from UI rendering, designed for sub-10 ms typical initial planning and low-latency live replanning under judge-selected arbitrary `(start, goal)` queries and live obstacle injection.

> **Standalone-First Principle（独立软件优先）**：Core competition software runs natively on a standard laptop with **zero hardware, zero ROS 2, and zero internet dependency**. Physical robot / ROS 2 integration is an optional showcase layer built strictly on top of the same planner core.

<details>
<summary>Preview: Existing Interactive Prototype & Optional Physical Chassis Asset / 现有交互原型与实体底盘视觉参考</summary>

- **Interactive 2D Planner Prototype**：[English Online Demo](https://miemiess.github.io/Yuki-Robot/?lang=en) · [中文在线演示](https://miemiess.github.io/Yuki-Robot/?lang=zh) · [Offline HTML](simulation/index.html)
- **3D Robot Chassis Viewer (Offline)**：[Solo R4.1 DD 3D Viewer](hardware/cad/solo-r41-dd/Solo-R41-DD.html) · [Solo R3 DD 3D Viewer](hardware/cad/solo-r3-dd/Solo-R3-DD.html)

![Solo R4.1 DD Reference Render](hardware/cad/solo-r41-dd/view/overall.png)

</details>

---

## 2. System Architecture & Deliverable Mapping | 系统架构与官方 8 项交付物映射

### 2.1 End-to-End Dataflow Architecture | 端到端数据流架构

```mermaid
flowchart LR
    A["Map & Zone Importer<br/>地图/巷道/禁行区导入"] --> B["Spatial Constraint Builder<br/>3 类车型净距与转弯扫掠建模"]
    P["3 Robot Classes Profiles<br/>Micron 官方三类车型配置"] --> B
    Q["Live Start/Goal Query<br/>评委现场任意起终点"] --> C["Core Path Planner<br/>Dijkstra / A* / D* Lite"]
    B --> C
    C --> D["Route Validator & Explainer<br/>可行性校验 / 最短路拒因记录"]
    O["Dynamic Obstacle & Clearing Time<br/>突发障碍与预计清障时间输入"] --> E["Wait-vs-Detour Decision Engine<br/>等待与绕行 ETA 决策 + 实时重规划"]
    D --> E
    E --> F["Benchmark Profiler<br/>纯求解耗时 Typical / Worst-case"]
    E --> G["Interactive 2D Visualiser<br/>路径/重规划/时间轴可视化"]
    E -. Optional / 可选扩展 .-> H["ROS 2 & Yuki Chassis<br/>实体小车与 1×2 协同闭环验证"]
```

### 2.2 Mapping to the 8 Official Micron Deliverables | 官方 8 项交付物逐一映射表

| # | Official Micron Deliverable / 官方交付物 | Yuki Implementation & Target Path / 对应模块与路径 | Status / 状态 |
|---|---|---|---|
| **1** | Architecture & dataflow presentation (map ingestion → dispatch → live replanning) | Section 2.1 + `docs/presentation/` *(Planned)* | `[Planned]` |
| **2** | Working point-to-point planner for **3 Micron robot classes** with live arbitrary start/goal | `planner/` *(Planned)* + `configs/robot_classes/` *(Planned)* + [Dev Plan](docs/NAISC-2027-Micron-开发计划.md) | `[In Design]` |
| **3** | Algorithm selection & comparative analysis (≥2 alternatives: distance, travel time, feasibility) | Section 3.1 + `benchmarks/algo_compare/` *(Planned)* | `[In Design]` |
| **4** | Visual demonstration of planning & dynamic updates upon obstacle appearance | [simulation/index.html](simulation/index.html) + upgraded live-query UI *(Planned)* | `[Prototype Ready]` |
| **5** | Measured initial planning & replanning compute times (typical & worst-case) | Section 3.4 + `benchmarks/timing/` *(Planned)* | `[Planned]` |
| **6** | Spatial constraint modelling (with concrete "geometric shortest path rejected" cases) | Section 3.2 + `configs/scenarios/rejected_shortest/` *(Planned)* | `[Prototype Ready]` |
| **7** | Obstacle handling analysis (detour vs. wait scenarios & assumed clearing times) | Section 3.3 + `configs/scenarios/wait_vs_detour/` *(Planned)* | `[Prototype Ready]` |
| **8** | System capabilities, constraints, tools, data sources & known limitations | Section 4 & Section 5 (maintained continuously) | `[Drafted]` |

### 2.3 Repository Structure | 仓库目录结构（现状 + 起步规划）

```text
Yuki/
├── README.md                         # Project entry (Bilingual) / 项目主文档
├── README.en.md                      # Concise English summary / 英文简介
├── LICENSE                           # [TODO] Root OSI license (MIT or Apache-2.0)
├── simulation/
│   └── index.html                    # [Existing] Zero-dependency bilingual 2D prototype
├── docs/
│   ├── NAISC-2027-Micron-开发计划.md   # [Existing] Competition roadmap & ROS 2 plan
│   ├── NAISC-2027-Micron-任务拆解与分工清单.md  # [Existing] Task breakdown (WBS) & role claim sheet
│   ├── 方案企划.md                    # [Existing] Original modular chassis proposal
│   ├── protocol/README.md            # [Existing] Draft communication interface
│   └── presentation/                 # [Planned] Architecture slides & judge deck (Deliverable #1)
├── planner/                          # [Planned] Standalone Python core planner (Deliverables #2, #3, #6, #7)
│   ├── map_loader.py                 #   Map / aisle / keep-out zone parser & adapter
│   ├── constraints.py                #   Clearance, footprint & swept-turn feasibility checker
│   ├── algorithms/                   #   dijkstra.py, astar.py, dstar_lite.py
│   └── decision.py                   #   Wait-vs-Detour ETA & clearing-time evaluator
├── configs/                          # [Planned] Official Micron maps, 3 robot classes & test cases
├── benchmarks/                       # [Planned] Reproducible timing & algorithm comparison scripts (Deliverables #3, #5)
├── tests/                            # [Planned] Automated unit & scenario regression tests
├── hardware/                         # [Existing] Reused base chassis CAD (Solo R4.1 DD / R3 DD) & PCB reviews
├── firmware/                         # [Existing] Reused early dual-board PlatformIO reference
└── licenses/
    └── mini-wheel-foot-robot-MIT.txt # [Existing] Upstream third-party MIT license notice
```

---

## 3. Algorithm Roadmap, Constraints & Benchmarking | 算法路线、空间约束与耗时基准

### 3.1 Multi-Algorithm Comparison Plan (≥3 Candidates) | 算法选型与对比规划

All candidate planners operate on the **exact same graph / grid representation, spatial feasibility validator, and travel-time cost model** to ensure fair comparison:

| Candidate Algorithm / 备选算法 | Role / 定位 | Replanning Strategy / 重规划方式 | Expected Strengths & Trade-offs / 预期特点与权衡 |
|---|---|---|---|
| **1. Dijkstra (Time-Cost)** | Baseline 1（确定性最优基线） | Full recomputation（全量重算） | Guarantees exact time-optimal path; verifies constraint correctness; expands more nodes on large fab grids. |
| **2. Time-Weighted A\*** | Baseline 2（高效启发式搜索） | Full recomputation（全量重算） | Admissible lower-bound heuristic $h(n) = \frac{d_{\text{euclid}}(n, g)}{v_{\max}}$; significantly fewer expansions with exact optimality preserved. |
| **3. D\* Lite (Incremental)** | Candidate 3（增量实时重规划） | Incremental local repair（局部增量修复） | Reuses prior search tree when local aisle blockages appear; target winner for fast live replanning on dense maps (validated empirically against full A\*). |
| **4. Heading-Aware / Swept-Turn A\*** *(Extension)* | Extended Candidate（带朝向/转角约束） | State $(x, y, \theta)$ search | Explicitly models non-holonomic or wide-payload corner sweeping when official Micron specs require turning radius constraints. |

**Comparison Matrix Template (to be populated with measured data / 实测后填入)：**

| Scenario / 场景 | Algorithm / 算法 | Path Distance (m) | Travel Time (s) | Feasible? / 可行性 | Initial Plan (ms) | Replan (ms) |
|---|---|---:|---:|---|---:|---:|
| Narrow Aisle Rejection *(Placeholder)* | Dijkstra / A\* / D\* Lite | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` |
| Mid-Route Blockage — Short Wait *(Placeholder)* | Dijkstra / A\* / D\* Lite | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` |
| Mid-Route Blockage — Long Detour *(Placeholder)* | Dijkstra / A\* / D\* Lite | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` |

### 3.2 Spatial Constraint Modelling & "Shortest Path Rejected" Case | 空间约束建模与“最短路被拒绝”案例

#### Supported Robot Classes (Placeholder until 2027-02-18 Micron Briefing)
| Profile / 规格 | Footprint (W × L) | Safety Clearance (per side) | Speed Limit | Source / 来源 |
|---|---|---|---|---|
| **Micron Class A (Compact)** | `[TBD @ Briefing]` | `[TBD]` | `[TBD]` | Official Micron Briefing |
| **Micron Class B (Standard)** | `[TBD @ Briefing]` | `[TBD]` | `[TBD]` | Official Micron Briefing |
| **Micron Class C (Heavy / Wide)** | `[TBD @ Briefing]` | `[TBD]` | `[TBD]` | Official Micron Briefing |
| *Yuki Extension: `1×1` Solo* | `0.70 m × 0.65 m` | `0.20 m` | `1.20 m/s` | Current demo example |
| *Yuki Extension: `1×2` Duo* | `1.90 m × 1.65 m` | `0.20 m` | `1.05 m/s` | Current demo example |

#### Core Feasibility Rules
1. **Aisle Clearance Constraint（巷道净宽约束）**：An edge $e$ is traversable iff $W_{\text{aisle}}(e) \ge W_{\text{robot}} + 2 c_{\text{safe}}$.
2. **Keep-Out Zones（禁行区硬约束）**：Any node or swept segment intersecting static/dynamic keep-out polygons is pruned prior to expansion.
3. **Swept Turning Envelope（转角扫掠包络约束）**：At a junction turn between edges $e_1 \to e_2$, the required swept diameter $D_{\text{turn}} = \sqrt{(W_{\text{robot}} + 2 c_{\text{safe}})^2 + (L_{\text{robot}} + 2 c_{\text{safe}})^2}$ must fit within $\min(W_{\text{aisle}}(e_1), W_{\text{aisle}}(e_2))$ (or pass polygon swept-area check for articulated/large loads).

#### Concrete Example: Geometric Shortest Path Rejected（几何最短路径被拒案例）
- **Prototype Demo Case（已在 `simulation/index.html` 可复现）**：Between the central junction and merge node, the **Narrow Shortcut (`1.35 m`)** is geometrically shortest.
  - **Small Robot (`1×1`)**：Required width $= 0.70 + 2 \times 0.20 = 1.10\text{ m} \le 1.35\text{ m}$ → **Accepted（允许通行）**.
  - **Wide Load (`1×2`)**：Required width $= 1.90 + 2 \times 0.20 = 2.30\text{ m} > 1.35\text{ m}$ → **Rejected (`INSUFFICIENT_AISLE_WIDTH`)**; planner automatically selects the wider Main Corridor (`3.40 m`).
- **Planned Corner-Sweep Case（计划新增转角拒收用例）**：A wide/long vehicle fits straight inside an aisle, yet its diagonal swept envelope exceeds the 90° junction clearance → **Rejected (`SWEPT_TURN_VIOLATION`)** with explicit diagnostic reason.

### 3.3 Dynamic Obstacle Decision: Wait vs. Detour | 障碍处理决策分析（等待 vs 绕行）

When an unexpected obstacle blocks an active segment with an estimated or assumed clearing time $T_{\text{clear}}$, Yuki evaluates both strategies by **Estimated Time of Arrival (ETA)** from the robot's current state:

$$T_{\text{wait}} = T_{\text{direct\_remaining}} + T_{\text{clear}}, \qquad T_{\text{detour}} = T_{\text{replan\_alternate}}$$

- **Break-Even Clearing Threshold（临界清障时间）**：$T_{\text{clear}}^* = T_{\text{detour}} - T_{\text{direct\_remaining}}$
- **Decision Policy（决策规则）**：
  - If $T_{\text{clear}} \le T_{\text{clear}}^*$ (and a safe holding zone exists): **WAIT in place（原地等待）** and resume once cleared.
  - If $T_{\text{clear}} > T_{\text{clear}}^*$ (and a feasible detour exists): **DETOUR immediately（立即绕行重规划）**.
  - If no feasible detour exists and blockage is permanent/unknown: **SAFE HOLD & ESCALATE（安全停靠并上报无可行路线）**.

| Scenario / 场景 | Assumed Clearing Time $T_{\text{clear}}$ | Decision / 决策结果 | Rationale / 决策依据 |
|---|---|---|---|
| Transient congestion / 短时交会拥堵 | Short ($T_{\text{clear}} < T_{\text{clear}}^*$, e.g. `8 s`) | **Wait（等待）** | Detour adds longer distance & lower speed limit; waiting reaches goal sooner. |
| Sustained aisle blockage / 长时间设备维护封堵 | Long ($T_{\text{clear}} > T_{\text{clear}}^*$, e.g. `45 s`) | **Detour（绕行）** | Bypass corridor yields strictly lower ETA despite extra path length. |
| All feasible aisles blocked / 全通道封堵 | Unknown / Persistent | **Infeasible / Safe Hold** | Planner explicitly reports constraint violations instead of unsafe fallback. |

### 3.4 Compute-Time Benchmark Protocol | 计算耗时基准测试规范

To satisfy live speed assessment transparently:
- **Strict Timing Isolation（计时隔离）**：Measure pure solver latency (`time.perf_counter_ns()`) strictly isolated from map rendering / UI frame updates.
- **Reported Metrics（统计口径）**：**Typical = Median (P50)** and **Worst-Case = Observed Max (P100)** over $N \ge 100$ repeated randomized legal `(start, goal)` queries + obstacle injection runs, reporting CPU model, OS, Python/C++ version, and map size (nodes/edges or grid cells).

| Benchmark Suite / 测试集 | Map Scale / 地图规模 | Initial Typical (ms) | Initial Worst (ms) | Replan Typical (ms) | Replan Worst (ms) | Test Rig / 测试环境 |
|---|---|---:|---:|---:|---:|---|
| Prototype Graph (`simulation/index.html`) | 8 nodes / 3 corridors | `< 1 ms` *(est.)* | `< 1 ms` *(est.)* | `< 1 ms` *(est.)* | `< 1 ms` *(est.)* | Browser JS *(to benchmark)* |
| Official Micron Fab Map *(Post-Briefing)* | `[TBD @ Briefing]` | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD: CPU / Python]` |

---

## 4. Original Competition Work vs. Reused Base & Licensing | 原创增量、底座复用边界与许可说明

### 4.1 Clear Provenance Boundary | 原创增量与底座复用边界声明

`Yuki` builds upon selected open design materials from the team lead's personal two-wheel-legged robot project as an optional hardware reference, while **all NAISC 2027 path planning software, constraint models, benchmarks, and fab visualisations are developed originally for this competition**:

| Scope / 范畴 | Included Assets / 包含内容 | Classification / 归属界定 |
|---|---|---|
| **NAISC 2027 Competition Original Work（比赛原创增量）** | Standalone path planner (`planner/`), Micron 3-class profiles & map adapter (`configs/`), multi-algorithm & speed benchmark suite (`benchmarks/`), fab interactive 2D demo (`simulation/index.html`), Wait-vs-Detour & swept-turn logic, competition docs & slides (`docs/NAISC-2027-Micron-开发计划.md`, `docs/presentation/`). | **Original to `Yuki` for NAISC 2027** |
| **Reused Personal Robot Base（个人机器人底座复用）** | Historical mechanical CAD (`hardware/cad/solo-r3-dd/`, `solo-r41-dd/`), PCB review files (`hardware/pcb/`), early firmware evaluation (`firmware/platformio-eval/`), and early modular proposal/protocol notes (`docs/方案企划.md`, `docs/protocol/`). | **Reused reference base (optional hardware demonstration layer only)** |

### 4.2 License & Open-Source Compliance | 开源许可证与合规占位

- **NAISC Compliance Requirement**：All third-party libraries, code, and assets used must be under OSI-approved licenses with no commercial-use restrictions (e.g., **MIT**, **Apache-2.0**, **BSD-3-Clause**).
- **Upstream Attribution**：Retained in [`licenses/mini-wheel-foot-robot-MIT.txt`](licenses/mini-wheel-foot-robot-MIT.txt) (MIT License).
- **Root License `[PENDING OWNER CONFIRMATION]`**：Recommended to add a root `LICENSE` file under **MIT License** (or **Apache-2.0**) covering all original NAISC 2027 code and documentation in this repository.

---

## 5. Capabilities, Tools, Data Sources & Known Limitations | 系统能力、工具栈、数据来源与已知局限

- **Current Capabilities（当前能力）**：Bilingual offline/online 2D interactive simulation demonstrating aisle-width clearance rejection, turning-diameter check, Wait-vs-Detour comparison by clearing time, and `1×1 / 1×2` velocity timeline playback.
- **Planned Core Stack（核心技术栈）**：Python 3.11+ (core planner & benchmarks, OSI-licensed standard/scientific packages only such as `numpy` / `pytest` / `fastapi` if needed), HTML5 Canvas / Vanilla JS (zero-dependency offline visualiser), optional ROS 2 Jazzy (late-stage physical demo extension).
- **Data Sources（数据来源）**：
  - Current prototype uses **synthetic example fab corridors and example robot footprints** explicitly marked as placeholders.
  - Official fab layouts, 3 robot classes, and evaluation cases will be ingested upon release at the **2027-02-18 Micron Challenge Briefing**.
- **Known Limitations（已知局限）**：
  1. Current prototype (`simulation/index.html`) uses fixed start/goal nodes and 2 formation presets; arbitrary judge-selected start/goal queries and official 3-class profiles are in development.
  2. Multi-agent dynamic traffic congestion (fleet-level MAPF) is out of initial scope unless specified at the Micron briefing; current focus is single-query / single-formation real-time planning against dynamic obstacles.
  3. Clearing time $T_{\text{clear}}$ is treated as an explicit scenario parameter / sensitivity input rather than predicted from historical fab telemetry (unless telemetry is provided in the official pack).
  4. Physical dual-robot hardware integration (`1×2`) depends on bench safety validation and will not block software deliverables.

---

## 6. Teammate Quick Start, Roles & Roadmap | 队友快速上手、分工建议与里程碑

### 6.1 Quick Start | 快速上手

```bash
# 1. Clone the repository / 克隆仓库
git clone https://github.com/miemiess/Yuki-Robot.git
cd Yuki-Robot

# 2. Launch the existing zero-dependency 2D demo / 打开现有零依赖 2D 交互演示
# Directly open simulation/index.html in any modern browser (Chrome / Edge / Safari),
# or visit: https://miemiess.github.io/Yuki-Robot/?lang=zh
```

> **Planned Python Planner & Benchmark Commands *(to be enabled in Phase 1)*：**
> ```bash
> # Run arbitrary start/goal query with selected robot class
> python -m planner.cli --map configs/maps/sample_fab.json --robot class_b --start S1 --goal G4
>
> # Run multi-algorithm comparison & Typical/Worst-case timing benchmark
> python -m benchmarks.run_all --runs 100 --export benchmarks/results/latest.csv
> ```

### 6.2 Team Roles (3–5 Members) | 3~5 人角色分工建议

| Role / 角色方向 | Core Ownership / 负责范围 | Suggested Lead / 建议认领 (`LUCA / ZOEY / YUCHEN / AIKO`) |
|---|---|---|
| **1. Core Planner & Algorithms（规划算法与基准）** | Graph/grid engine, Dijkstra / A\* / D\* Lite, swept-turn constraints, Wait-vs-Detour logic, timing benchmarks | `[TBD]` |
| **2. Map Adapter & Interactive Visualiser（地图接入与可视化）** | Micron map & 3-class importer, live start/goal clicking, obstacle injection UI, rejection/decision explainer | `[TBD]` |
| **3. Testing, QA & Documentation（测试验证、文档与答辩）** | Edge-case scenarios, clean-environment judge rehearsal, 8-deliverable checklist, presentation deck & README sync | `[TBD]` |
| **4. ROS 2 & Physical Demo *(Optional / 4th–5th Member)*（实机与 ROS 2 加演）** | ROS 2 planner node wrapper, RViz2 闭环, Solo R4.1 DD single/dual-chassis bench validation | `[TBD]` |

> **Task breakdown & claim sheet / 任务拆解与认领清单**：[`docs/NAISC-2027-Micron-任务拆解与分工清单.md`](docs/NAISC-2027-Micron-任务拆解与分工清单.md)（A–F 类任务、依赖关系、验收口径与“现在可立即做”速查表）

### 6.3 Milestones (Feb – May 2027) | 2 月–5 月关键里程碑

> Detailed internal weekly breakdown: [`docs/NAISC-2027-Micron-开发计划.md`](docs/NAISC-2027-Micron-开发计划.md)

| Timeline / 时间节点 | Milestone / 里程碑目标 | Key Exit Criteria / 验收标准 |
|---|---|---|
| **Now – 2027-02-07** *(Official Reg. Deadline)* | Team registration + standalone Python planner v0.1 + 3-algorithm prototype | Complete official registration before **2027-02-07 12:00 SGT**; CLI & demo support arbitrary queries, Dijkstra/A\*/D\* Lite comparison & timing script on synthetic fab map. |
| **2027-02-18** *(Official Briefing)* | **Meet the Partner / Micron Challenge Briefing** | Ingest official fab map, **3 official robot classes**, constraint specs, clearing-time rules, and confirm live judging & submission rubric. |
| **2027-02-19 – 2027-03-28** | Official-spec full feature freeze & deliverable package v1.0 | All 3 official classes pass live arbitrary queries; documented "shortest path rejected" & Wait-vs-Detour cases; Typical/Worst-case compute benchmarks exported; clean-machine teammate test passed. |
| **2027-03-29 – 2027-05-09** | Optimization, stress testing & optional ROS 2 / chassis showcase | Replanning speed tuned; final go/no-go decision on optional physical `1×1` / `1×2` robot demo (**2027-05-09**). |
| **2027-05-10 – 2027-05-27** | Freeze & live-judging dry runs | Offline demo bundle, backup laptop, slides (`docs/presentation/`), and ≥2 cold-start mock judging rehearsals with consistent numbers across code & slides. |
| **2027-05-28 – 2027-05-29** *(Official Finals)* | **NAISC 2027 Finals Showcase** | Live arbitrary start/goal queries across all 3 Micron classes, live obstacle replanning & speed check, plus modular Yuki transport extension showcase. |

---

## References | 相关链接

- [NAISC 2027 Official Website & Eligibility](https://naisc.aisingapore.org/#eligibility)
- [NAISC 2027 Official Timeline](https://naisc.aisingapore.org/#timeline)
- [Yuki Detailed Development Plan (Chinese)](docs/NAISC-2027-Micron-开发计划.md)
- [Yuki Micron Track Task Breakdown & Role Sheet (Chinese) / 任务拆解与分工清单](docs/NAISC-2027-Micron-任务拆解与分工清单.md)
