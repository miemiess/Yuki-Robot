# Yuki · AI-Driven Real-Time AMR Path Planner for Fab-Like Facilities
# Yuki · 面向类晶圆厂环境的 AI 实时 AMR 路径规划系统

> **NAISC 2027 · Local Track 03 (Micron Technology)**<br>
> **简体中文 / English Bilingual Edition** · [English Summary](README.en.md) · [Online Demo / 在线演示](https://miemiess.github.io/Yuki-Robot/?lang=en) · [中文演示](https://miemiess.github.io/Yuki-Robot/?lang=zh)

**Team / 参赛队伍**：`LUCA` · `ZOEY` · `YUCHEN` · `AIKO` *(3–5 members / 角色分工见文末)*<br>
**Status / 当前阶段**：Phase 1 v0.1 Ready: Python planner core, benchmarks & bilingual interactive demo（Python 规划核心、基准与双语交互演示 v0.1 就绪，等待 2027-02-18 Micron Challenge Briefing 官方题包接入）

---

## 1. Track Positioning & Core Value Proposition | 赛道定位与核心价值

**Yuki** is a real-time, spatially aware Autonomous Mobile Robot (AMR) path planning and replanning system built for **NAISC 2027 Local Track 03 (Micron Technology)**.

In semiconductor fab-like facilities, geometric shortest paths frequently fail due to narrow aisles, keep-out zones, safety clearances, vehicle turning envelopes, and sudden congestion. Yuki addresses all three official judging pillars:

- **Algorithmic Novelty & Soundness（算法新颖性与严谨性）**：Unified multi-class spatial constraint checking (aisle width, keep-out zones, bilateral safety clearance, and swept turning envelope) combined with multi-algorithm benchmarking (**Dijkstra**, **Time-Weighted A\***, **D\* Lite** incremental replanning) and ETA-based **Wait-vs-Detour** decision modeling.
- **Presentation & Visualisation（展示与可视化效果）**：Zero-dependency bilingual interactive 2D web visualiser (runs offline on any standard laptop) paired with optional 3D CAD / physical modular two-wheel-legged robot (`Solo R4.1 DD`) validation, illustrating how abstract fab path planning translates onto real AMR chassis and cooperative `1×2` payload transport.
- **Live Calculation Speed（现场实测计算速度）**：Standalone lightweight planner engine decoupled from UI rendering, measured at P50 0.41 ms initial planning and 0.13 ms replanning (A\*, synthetic 900-node grid, see Section 3.4), built for judge-selected arbitrary `(start, goal)` queries and live obstacle injection.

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
| **2** | Working point-to-point planner for **3 Micron robot classes** with live arbitrary start/goal | [`planner/`](planner/) + [`configs/robot_classes/`](configs/robot_classes/) (placeholder classes) + [Dev Plan](docs/NAISC-2027-Micron-开发计划.md) | `[v0.1 Ready]` |
| **3** | Algorithm selection & comparative analysis (≥2 alternatives: distance, travel time, feasibility) | Section 3.1 + [`benchmarks/run_all.py`](benchmarks/run_all.py) | `[v0.1 Ready]` |
| **4** | Visual demonstration of planning & dynamic updates upon obstacle appearance | [simulation/index.html](simulation/index.html) (live start/goal, obstacle injection, 3 algorithms) | `[v0.1 Ready]` |
| **5** | Measured initial planning & replanning compute times (typical & worst-case) | Section 3.4 + [`benchmarks/results/`](benchmarks/results/latest.md) | `[v0.1 Ready]` |
| **6** | Spatial constraint modelling (with concrete "geometric shortest path rejected" cases) | Section 3.2 + [`rejected_shortest.json`](configs/scenarios/rejected_shortest.json) | `[v0.1 Ready]` |
| **7** | Obstacle handling analysis (detour vs. wait scenarios & assumed clearing times) | Section 3.3 + [`wait_vs_detour.json`](configs/scenarios/wait_vs_detour.json) | `[v0.1 Ready]` |
| **8** | System capabilities, constraints, tools, data sources & known limitations | Section 4 & Section 5 (maintained continuously) | `[Drafted]` |

### 2.3 Repository Structure | 仓库目录结构（现状 + 起步规划）

```text
Yuki/
├── README.md                         # Project entry (Bilingual) / 项目主文档
├── README.en.md                      # Concise English summary / 英文简介
├── LICENSE                           # [TODO] Root OSI license (MIT or Apache-2.0)
├── simulation/
│   └── index.html                    # [Existing] Zero-dependency bilingual 2D demo v0.1
├── docs/
│   ├── NAISC-2027-Micron-开发计划.md   # [Existing] Competition roadmap & ROS 2 plan
│   ├── NAISC-2027-Micron-任务拆解与分工清单.md  # [Existing] Task breakdown (WBS) & role claim sheet
│   ├── 方案企划.md                    # [Existing] Original modular chassis proposal
│   ├── protocol/README.md            # [Existing] Draft communication interface
│   └── presentation/                 # [Planned] Architecture slides & judge deck (Deliverable #1)
├── planner/                          # [Existing] v0.1 standalone Python core planner (Deliverables #2, #3, #6, #7)
│   ├── cli.py                        #   Command-line queries (python -m planner.cli)
│   ├── models.py                     #   Map, robot, result data structures
│   ├── graph.py                      #   Heading-aware search graph shared by all algorithms
│   ├── map_loader.py                 #   Map / aisle / keep-out zone parser & adapter
│   ├── constraints.py                #   Clearance, footprint & swept-turn feasibility checker
│   ├── algorithms/                   #   dijkstra.py, astar.py, dstar_lite.py
│   └── decision.py                   #   Wait-vs-Detour ETA & clearing-time evaluator
├── configs/                          # [Existing] v0.1 synthetic map, placeholder robot classes & scenarios
├── benchmarks/                       # [Existing] v0.1 run_all.py + results/latest.{csv,json,md} (Deliverables #3, #5)
├── tests/                            # [Existing] v0.1 unit & scenario regression tests (standard-library unittest)
├── hardware/                         # [Existing] Reused base chassis CAD (Solo R4.1 DD / R3 DD) & PCB reviews
├── firmware/                         # [Existing] Reused early dual-board PlatformIO reference
└── licenses/
    └── mini-wheel-foot-robot-MIT.txt # [Existing] Upstream third-party MIT license notice
```

---

## 3. Algorithm Roadmap, Constraints & Benchmarking | 算法路线、空间约束与耗时基准

### 3.1 Multi-Algorithm Comparison (3 Implemented) | 算法选型与实测对比

All candidate planners operate on the **exact same graph / grid representation, spatial feasibility validator, and travel-time cost model** to ensure fair comparison:

| Candidate Algorithm / 备选算法 | Role / 定位 | Replanning Strategy / 重规划方式 | Expected Strengths & Trade-offs / 预期特点与权衡 |
|---|---|---|---|
| **1. Dijkstra (Time-Cost)** | Baseline 1（确定性最优基线） | Full recomputation（全量重算） | Guarantees exact time-optimal path; verifies constraint correctness; expands more nodes on large fab grids. |
| **2. Time-Weighted A\*** | Baseline 2（高效启发式搜索） | Full recomputation（全量重算） | Admissible lower-bound heuristic $h(n) = \frac{d_{\text{euclid}}(n, g)}{v_{\max}}$; fewer expansions than Dijkstra with exact optimality preserved; fastest median time in v0.1. |
| **3. D\* Lite (Incremental)** | Candidate 3（增量实时重规划） | Incremental local repair（局部增量修复） | Reuses prior search tree when local aisle blockages appear; fewer replanning expansions on the 900-node grid (P50 42 vs 86), but slower than A\* in wall-clock time in pure Python. |
| **4. Continuous-Heading A\*** *(Extension, not implemented)* | Extended Candidate（带朝向/转角约束） | State $(x, y, \theta)$ search | v0.1 already checks swept turns per aisle-to-aisle move; this extension would add minimum-radius or non-holonomic motion if the official specs require it. |

**What v0.1 measured / v0.1 实测结论**（纯 Python 标准库，合成地图 + 占位车型）：

- **Time-Weighted A\* has the lowest median wall-clock time** for both initial planning and replanning, on the 21-node sample map and on the 900-node grid. It is the current default (`--algo astar`). / A\* 在 21 节点示例图与 900 节点网格上，首次规划与重规划的 P50 墙钟耗时均最低，因此是当前默认算法。
- **D\* Lite expands fewer states when replanning on the 900-node grid** (P50 42 vs 86 for A\*), yet takes longer (0.289 ms vs 0.130 ms) because each repaired state costs more queue and `rhs` bookkeeping in pure Python. On the 21-node map it also expands more states than A\* (16 vs 11). / D\* Lite 仅在 900 节点图上重规划展开更少，墙钟耗时仍高于 A\*；在 21 节点图上展开数也更多。
- These are medians. Dijkstra is sometimes faster than A\*: by a few microseconds of P50 in single scenarios, and in the P100 column, which is noisy. The final solver choice waits for the official map (task `A7`). / 以上为中位数结论；个别场景及 P100 中 Dijkstra 可能更快。最终选型待官方地图实测。

**Comparison Matrix / 对比矩阵** (`sample_fab`, 100 repeats per case, P50 / P100 in ms; synthetic map, placeholder robot classes / 合成地图 + 占位车型)：

| Scenario / 场景 | Algorithm / 算法 | Path Distance (m) | Travel Time (s) | ETA incl. waiting (s) | Feasible? / 可行性 | Initial Plan P50 / P100 (ms) | Replan P50 / P100 (ms) |
|---|---|---:|---:|---:|---|---:|---:|
| Narrow aisle rejection / 窄巷拒收 (Class C, `S3→G2`) | Dijkstra | 56.00 | 70.00 | 70.00 | Yes | 0.022 / 0.063 | — |
| Narrow aisle rejection / 窄巷拒收 (Class C, `S3→G2`) | A\* | 56.00 | 70.00 | 70.00 | Yes | 0.028 / 0.049 | — |
| Narrow aisle rejection / 窄巷拒收 (Class C, `S3→G2`) | D\* Lite | 56.00 | 70.00 | 70.00 | Yes | 0.075 / 0.263 | — |
| Swept-turn rejection / 转角扫掠拒收 (Class C, `S1→G3`) | Dijkstra | 54.00 | 67.50 | 67.50 | Yes | 0.021 / 0.190 | — |
| Swept-turn rejection / 转角扫掠拒收 (Class C, `S1→G3`) | A\* | 54.00 | 67.50 | 67.50 | Yes | 0.027 / 0.120 | — |
| Swept-turn rejection / 转角扫掠拒收 (Class C, `S1→G3`) | D\* Lite | 54.00 | 67.50 | 67.50 | Yes | 0.057 / 0.646 | — |
| Blockage, 8 s → `WAIT` / 短堵等待 (Class B, `A2→G1`) | Dijkstra | 24.00 | 20.00 | 28.00 | Yes | 0.013 / 0.202 | 0.025 / 0.203 |
| Blockage, 8 s → `WAIT` / 短堵等待 (Class B, `A2→G1`) | A\* | 24.00 | 20.00 | 28.00 | Yes | 0.010 / 0.079 | 0.014 / 0.065 |
| Blockage, 8 s → `WAIT` / 短堵等待 (Class B, `A2→G1`) | D\* Lite | 24.00 | 20.00 | 28.00 | Yes | 0.036 / 0.050 | 0.049 / 0.197 |
| Blockage, 45 s → `DETOUR` / 长堵绕行 (Class B, `A2→G1`) | Dijkstra | 32.00 | 40.00 | 40.00 | Yes | 0.013 / 0.049 | 0.024 / 0.147 |
| Blockage, 45 s → `DETOUR` / 长堵绕行 (Class B, `A2→G1`) | A\* | 32.00 | 40.00 | 40.00 | Yes | 0.009 / 0.083 | 0.014 / 0.021 |
| Blockage, 45 s → `DETOUR` / 长堵绕行 (Class B, `A2→G1`) | D\* Lite | 32.00 | 40.00 | 40.00 | Yes | 0.035 / 0.063 | 0.049 / 0.167 |
| All aisles blocked → `SAFE_HOLD` / 全封堵 (Class B, `A2→G1`) | Dijkstra | — | — | — | No | 0.013 / 0.021 | 0.015 / 0.152 |
| All aisles blocked → `SAFE_HOLD` / 全封堵 (Class B, `A2→G1`) | A\* | — | — | — | No | 0.010 / 0.016 | 0.023 / 0.054 |
| All aisles blocked → `SAFE_HOLD` / 全封堵 (Class B, `A2→G1`) | D\* Lite | — | — | — | No | 0.035 / 0.056 | 0.057 / 0.114 |

All three algorithms return the same travel time and decision in every case; the benchmark aborts if they disagree. Full data: [`latest.md`](benchmarks/results/latest.md) · [`latest.csv`](benchmarks/results/latest.csv) · [`latest.json`](benchmarks/results/latest.json).

### 3.2 Spatial Constraint Modelling & "Shortest Path Rejected" Case | 空间约束建模与“最短路被拒绝”案例

#### Supported Robot Classes (Placeholder until 2027-02-18 Micron Briefing)
| Profile / 规格 | Footprint (W × L) | Safety Clearance (per side) | Speed Limit | Source / 来源 |
|---|---|---|---|---|
| **Micron Class A (Compact)** | `0.60 m × 0.80 m` | `0.15 m` | `1.50 m/s` | Team placeholder, not Micron data |
| **Micron Class B (Standard)** | `0.80 m × 1.00 m` | `0.20 m` | `1.20 m/s` | Team placeholder, not Micron data |
| **Micron Class C (Heavy / Wide)** | `1.30 m × 1.70 m` | `0.25 m` | `0.80 m/s` | Team placeholder, not Micron data |
| *Yuki Extension: `1×1` Solo* | `0.70 m × 0.65 m` | `0.20 m` | `1.20 m/s` | Current demo example |
| *Yuki Extension: `1×2` Duo* | `1.90 m × 1.65 m` | `0.20 m` | `1.05 m/s` | Current demo example |

> Values above come from [`micron_placeholder.json`](configs/robot_classes/micron_placeholder.json) and drive the Python planner and benchmarks. The web demo currently uses its own map and larger Class A/B/C placeholders (for example Class B `1.15 m × 1.45 m`), so its routes and numbers differ from the CLI. / 网页演示目前使用另一套地图与占位车型，结果不能与 CLI 逐项对照；统一工作见任务 `C3`。

#### Core Feasibility Rules
1. **Aisle Clearance Constraint（巷道净宽约束）**：An edge $e$ is traversable iff $W_{\text{aisle}}(e) \ge W_{\text{robot}} + 2 c_{\text{safe}}$.
2. **Keep-Out Zones（禁行区硬约束）**：Any node or swept segment intersecting static/dynamic keep-out polygons is pruned prior to expansion.
3. **Swept Turning Envelope（转角扫掠包络约束）**：At a junction turn between edges $e_1 \to e_2$, the required swept diameter $D_{\text{turn}} = \sqrt{(W_{\text{robot}} + 2 c_{\text{safe}})^2 + (L_{\text{robot}} + 2 c_{\text{safe}})^2}$ must fit within $\min(W_{\text{aisle}}(e_1), W_{\text{aisle}}(e_2))$ (or pass polygon swept-area check for articulated/large loads).

#### Concrete Example: Geometric Shortest Path Rejected（几何最短路径被拒案例）
Both cases run on `sample_fab` with the placeholder Class C / 两个案例均可用 CLI 复现：

- **Aisle width / 巷道净宽** — `python -m planner.cli --robot class_c --start S3 --goal G2`
  - Geometric shortest path (40.00 m) uses the `1.35 m` shortcut `M2-M3`. Class C needs $1.30 + 2 \times 0.25 = 1.80\text{ m}$ → **Rejected (`INSUFFICIENT_AISLE_WIDTH`)**. The planner returns a feasible 56.00 m route. Class B needs 1.20 m and is accepted.
- **Swept turn / 转角扫掠** — `python -m planner.cli --robot class_c --start S1 --goal G3`
  - Class C fits the `2.40 m` aisle straight, but the 90° corner `A2>A3>G3` sweeps $\sqrt{1.80^2 + 2.20^2} = 2.84\text{ m}$ → **Rejected (`SWEPT_TURN_VIOLATION`)**. The planner returns a feasible 54.00 m route instead of the 30.00 m shortest one.
- **Web demo / 网页演示**：preset 1 in [`simulation/index.html`](simulation/index.html) shows the width case, and the "Tight Turn" and "Keep-Out" buttons show the other two rejection reasons, using the web demo's own map and placeholders.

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
| All feasible aisles blocked / 全通道封堵 | Unknown / Persistent | **Safe Hold（`SAFE_HOLD`）** | Planner explicitly reports constraint violations instead of unsafe fallback. |

### 3.4 Compute-Time Benchmark Protocol | 计算耗时基准测试规范

To satisfy live speed assessment transparently:
- **Strict Timing Isolation（计时隔离）**：Measure pure solver latency (`time.perf_counter_ns()`) strictly isolated from map rendering / UI frame updates.
- **Reported Metrics（统计口径）**：**Typical = Median (P50)** and **Worst-Case = Observed Max (P100)** over $N \ge 100$ repeated randomized legal `(start, goal)` queries + obstacle injection runs, reporting CPU model, OS, Python/C++ version, and map size (nodes/edges or grid cells).

**Measured v0.1 results / v0.1 实测结果** — synthetic maps and placeholder robot classes, 100 random queries per map with one live blockage each, seed 2027. Test rig: Intel Core i9-14900HX, Windows 11, CPython 3.14.7.

| Benchmark Suite / 测试集 | Map Scale / 地图规模 | Algorithm / 算法 | Initial Typical P50 (ms) | Initial Worst P100 (ms) | Replan Typical P50 (ms) | Replan Worst P100 (ms) | Expanded P50 (initial / replan) |
|---|---|---|---:|---:|---:|---:|---:|
| `sample_fab` (synthetic / 合成) | 21 nodes / 32 edges | Dijkstra | 0.014 | 0.113 | 0.019 | 0.035 | 18 / 30 |
| `sample_fab` (synthetic / 合成) | 21 nodes / 32 edges | A\* | 0.011 | 0.080 | 0.016 | 0.055 | 5 / 11 |
| `sample_fab` (synthetic / 合成) | 21 nodes / 32 edges | D\* Lite | 0.043 | 0.132 | 0.088 | 2.090 | 11 / 16 |
| `synthetic_grid_30x30` (synthetic / 合成) | 900 nodes / 1740 edges | Dijkstra | 1.142 | 4.195 | 0.426 | 2.842 | 1378 / 502 |
| `synthetic_grid_30x30` (synthetic / 合成) | 900 nodes / 1740 edges | A\* | 0.406 | 4.710 | 0.130 | 4.481 | 280 / 86 |
| `synthetic_grid_30x30` (synthetic / 合成) | 900 nodes / 1740 edges | D\* Lite | 1.362 | 8.861 | 0.289 | 5.561 | 428 / 42 |
| Official Micron Fab Map *(Post-Briefing)* | `[TBD @ Briefing]` | — | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` |

- **Not included in solve time / 不计入求解耗时**：building the constraint graph once per map and robot class takes P50 3.2 ms (`sample_fab`) and 38.9 ms (900-node grid). / 每图每车型一次的约束预计算单独统计。
- P100 is a single observed maximum and changes from run to run with system jitter. / P100 为单次最大值，受系统抖动影响，每次运行都会变化。
- The web demo shows its own in-browser solve times; those are separate from this table. / 网页内显示的是浏览器 JS 耗时，与本表无关。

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

- **Current Capabilities（当前能力）**：Python planner with CLI for arbitrary start/goal queries, three algorithms, aisle-width / keep-out / swept-turn checks with rejection reasons, Wait-vs-Detour decisions and P50/P100 benchmarks; bilingual offline/online 2D demo with live start/goal, obstacle injection, algorithm comparison and `1×1 / 1×2` playback.
- **Core Stack（核心技术栈）**：Python 3.11+ (planner, benchmarks and tests use the standard library only; developed and tested on CPython 3.14), HTML5 Canvas / Vanilla JS (zero-dependency offline visualiser), optional ROS 2 Jazzy (late-stage physical demo extension).
- **Data Sources（数据来源）**：
  - The v0.1 planner, benchmarks and web demo use **synthetic fab corridors and example robot footprints** explicitly marked as placeholders.
  - Official fab layouts, 3 robot classes, and evaluation cases will be ingested upon release at the **2027-02-18 Micron Challenge Briefing**.
- **Known Limitations（已知局限）**：
  1. The web demo runs its own JavaScript solvers with a different map, different Class A/B/C placeholders and extra turning time; it does not call the Python planner yet (task `C3`). Official 3-class profiles are pending the briefing. Start and goal must be map nodes, not free coordinates.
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

**Python planner & benchmark (Python 3.11+, no packages to install) / Python 规划器与基准（无需安装任何依赖）**：run from the repository root / 在仓库根目录运行。

```bash
# 3. Plan any start/goal with a selected robot class / 任意起终点 + 指定车型
python -m planner.cli --map configs/maps/sample_fab.json --robot class_b --start S1 --goal G4

# 4. See why the shortest path is rejected (Chinese output) / 查看最短路被拒原因（中文输出）
python -m planner.cli --robot class_c --start S1 --goal G3 --lang zh

# 5. Block an aisle and compare waiting with detouring / 封堵巷道并比较等待与绕行
python -m planner.cli --robot class_b --start A2 --goal G1 --arrived-from A1 --block-edge A2-A3 --clearing-time 45 --algo dstar_lite

# 6. Run all tests / 运行全部测试
python -m unittest discover -s tests -v

# 7. Benchmark into a git-ignored folder / 基准测试，输出到已被 git 忽略的目录
python -m benchmarks.run_all --runs 100 --export benchmark-results/latest.csv
```

- Robots / 车型：`class_a`, `class_b`, `class_c`, `yuki_1x1`, `yuki_1x2`. Algorithms / 算法：`dijkstra`, `astar` (default), `dstar_lite`. Add `--json` for machine-readable output.
- Exit codes / 退出码：`0` route found, `1` no usable route or `SAFE_HOLD`, `2` invalid input.
- Without `--export`, the benchmark overwrites the committed files in `benchmarks/results/`. Do this only when you mean to update the published numbers, then update Sections 3.1 and 3.4 too. / 省略 `--export` 会覆盖仓库内的正式结果，仅在需要更新发布数据时使用，并同步 3.1 与 3.4 节。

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
