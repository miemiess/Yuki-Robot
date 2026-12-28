<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="simulation/assets/yuki-logo-dark.svg">
    <img src="simulation/assets/yuki-logo.svg" width="170" alt="YUKI team logo">
  </picture>
</p>

[简体中文](README.md) | **English** · [English Demo](https://miemiess.github.io/Yuki-Robot/?lang=en) · [中文在线演示](https://miemiess.github.io/Yuki-Robot/?lang=zh) · [Task Breakdown (ZH)](docs/NAISC-2027-Micron-任务拆解与分工清单.md)

# Yuki · AI-Driven Real-Time AMR Path Planner for Fab-Like Facilities

> **NAISC 2027 · Local Track 03 (Micron Technology)**

**Team**: `LUCA` · `ZOEY` · `YUCHEN` · `AIKO` (3–5 members; role split near the end of this document)<br>
**Status**: v0.2 ready. The Python planner core, local API server, benchmarks, bilingual interactive demo and draft deliverable documents are complete; we are waiting to ingest the official case pack at the Micron Challenge Briefing on 2027-02-18. The Corridor-ALT algorithm and the signature feature simulations are tested and merged into `main`. The six Sprint 4 tracks (adaptive `auto`, coupled software pipeline, software protocol layer, geometry envelope, repository guard, and the whitepaper with the demo upgrade) are merged into `main`. Sprint 5 is merged into `main` and adds the collaboration guide [`AGENTS.md`](AGENTS.md), the [development log (Chinese)](docs/DEVLOG.md) and an [optional MuJoCo stage 1 / 1.5 rigid-body comparison and planner closed-loop (Chinese)](simulation/mujoco/README.md). Stage 1.5 is merged into `main` and connects the `auto` planner to a MuJoCo two-wheel closed loop in the `sample_fab` south aisle with a coplanar spatial wet patch and a Blender 5.3.1 OptiX pure-visual 3D replay script (rendered video and keyframes stay outside the repository). Stage 2 (integrated on local branch `miemiess/yuki-stage2-ros2-integration`, fast-forward merged `3ec2be4`) adds an [optional ROS 2 Jazzy topology planning bridge (Chinese)](simulation/ros2_bridge/README.md) reusing `auto` and Wait-vs-Detour with a standard-library adapter runnable without ROS, verified on WSL2 Ubuntu 24.04.5 with ROS 2 Jazzy `rclpy` 7.1.13 + Fast DDS 2.14.7 loopback (fixed topological start node and local loopback only; Nav2 behavior tree and physical robot integration remain pending). The full suite has 318 unit tests: without optional dependencies 304 pass offline and 14 are skipped; with MuJoCo 317 pass and 1 is skipped; with WSL2 ROS 2 Jazzy 305 pass and 13 are skipped (zero failures across all 5 tested environments).

---

## 1. Track Positioning & Core Value Proposition

**Yuki** is a real-time, spatially aware Autonomous Mobile Robot (AMR) path planning and replanning system built for **NAISC 2027 Local Track 03 (Micron Technology)**.

In semiconductor fab-like facilities, geometric shortest paths frequently fail due to narrow aisles, keep-out zones, safety clearances, vehicle turning envelopes, and sudden congestion. Yuki addresses all three official judging pillars:

- **Algorithmic Novelty & Soundness**: Unified multi-class spatial constraint checking (aisle width, keep-out zones, bilateral safety clearance, and swept turning envelope), combined with multi-algorithm benchmarking (**Dijkstra**, **Time-Weighted A\***, **D\* Lite** incremental replanning) and ETA-based **Wait-vs-Detour** decision modelling.
- **Presentation & Visualisation**: A zero-dependency bilingual interactive 2D web visualiser (runs offline on any standard laptop), paired with optional 3D CAD / physical modular two-wheel-legged robot (`Solo R4.1 DD`) validation, showing how abstract fab path planning translates onto a real AMR chassis and cooperative `1×2` payload transport.
- **Live Calculation Speed**: A standalone lightweight planner engine decoupled from UI rendering, measured at P50 0.41 ms initial planning and 0.13 ms replanning (A\*, synthetic 900-node grid, see Section 3.4), built for judge-selected arbitrary `(start, goal)` queries and live obstacle injection. The optional Corridor-ALT A\* is faster on large synthetic maps with long aisles but slower than A\* on small ones; see Section 3.5.

> **Standalone-First Principle**: The core competition software runs natively on a standard laptop with **zero hardware, zero ROS 2, and zero internet dependency**. Physical robot / ROS 2 integration is an optional showcase layer built strictly on top of the same planner core.

<details>
<summary>Preview: existing interactive prototype and optional physical chassis asset</summary>

- **Interactive 2D planner prototype**: [English online demo](https://miemiess.github.io/Yuki-Robot/?lang=en) · [Chinese online demo](https://miemiess.github.io/Yuki-Robot/?lang=zh) · [Offline HTML](simulation/index.html)
- **Team progress board**: [online](https://miemiess.github.io/Yuki-Robot/dashboard.html?lang=en) · [offline HTML](simulation/dashboard.html) (single file, bilingual)
- **3D robot chassis viewer (offline)**: [Solo R4.1 DD 3D viewer](hardware/cad/solo-r41-dd/Solo-R41-DD.html) · [Solo R3 DD 3D viewer](hardware/cad/solo-r3-dd/Solo-R3-DD.html)

![Solo R4.1 DD reference render](hardware/cad/solo-r41-dd/view/overall.png)

</details>

---

## 2. System Architecture & Deliverable Mapping

### 2.1 End-to-End Dataflow Architecture

```mermaid
flowchart LR
    A["Map & Zone Importer<br/>maps, aisles, keep-out zones"] --> B["Spatial Constraint Builder<br/>clearance and swept-turn model for 3 classes"]
    P["3 Robot Class Profiles<br/>Micron's official three classes"] --> B
    Q["Live Start/Goal Query<br/>any pair chosen by judges"] --> C["Core Path Planner<br/>Dijkstra / A* / D* Lite"]
    B --> C
    C --> D["Route Validator & Explainer<br/>feasibility check / shortest-path rejection reasons"]
    O["Dynamic Obstacle & Clearing Time<br/>sudden blockage and estimated clearing time"] --> E["Wait-vs-Detour Decision Engine<br/>ETA decision + live replanning"]
    D --> E
    E --> F["Benchmark Profiler<br/>pure solve time: typical / worst case"]
    E --> G["Interactive 2D Visualiser<br/>route / replanning / timeline"]
    E -. Optional .-> H["ROS 2 & Yuki Chassis<br/>physical robot and 1×2 cooperative closed-loop validation"]
```

### 2.2 Mapping to the 8 Official Micron Deliverables

| # | Official Micron Deliverable | Yuki Implementation & Target Path | Status |
|---|---|---|---|
| **1** | Architecture & dataflow presentation (map ingestion → dispatch → live replanning) | Section 2.1 + [Architecture and dataflow (Chinese)](docs/architecture-and-dataflow.md) + [Presentation outline](docs/presentation/outline.md) | `[Drafted]` |
| **2** | Working point-to-point planner for **3 Micron robot classes** with live arbitrary start/goal | [`planner/`](planner/) + [`configs/robot_classes/`](configs/robot_classes/) (placeholder classes) + [Development Plan (Chinese)](docs/NAISC-2027-Micron-开发计划.md) | `[v0.1 Ready]` |
| **3** | Algorithm selection & comparative analysis (≥2 alternatives: distance, travel time, feasibility) | Section 3.1 + [`benchmarks/run_all.py`](benchmarks/run_all.py) + [Algorithm extensions (Chinese)](docs/design/algorithm-extensions.md) | `[v0.1 Ready]` |
| **4** | Visual demonstration of planning & dynamic updates upon obstacle appearance | [simulation/index.html](simulation/index.html) (live start/goal, obstacle injection, 3 algorithms) + [`planner/server.py`](planner/server.py) (optional Python core API) | `[v0.2 Ready]` |
| **5** | Measured initial planning & replanning compute times (typical & worst case) | Section 3.4 + [`benchmarks/results/`](benchmarks/results/latest.md) + medium-size load-test map [`medium_fab.json`](configs/maps/medium_fab.json) | `[v0.1 Ready]` |
| **6** | Spatial constraint modelling (with concrete "geometric shortest path rejected" cases) | Section 3.2 + [`rejected_shortest.json`](configs/scenarios/rejected_shortest.json) + [Spatial constraint analysis (Chinese)](docs/reports/spatial-constraints-analysis.md) | `[v0.1 Ready]` |
| **7** | Obstacle handling analysis (detour vs. wait scenarios & assumed clearing times) | Section 3.3 + [`wait_vs_detour.json`](configs/scenarios/wait_vs_detour.json) + [Obstacle decision analysis (Chinese)](docs/reports/obstacle-decision-analysis.md) | `[v0.1 Ready]` |
| **8** | System capabilities, constraints, tools, data sources & known limitations | Sections 4 and 5 + [System overview and limitations (Chinese)](docs/reports/system-overview-and-limitations.md) + [License and compliance audit](docs/license-and-compliance-audit.md) + [Briefing questions](docs/briefing-questions-2027-02-18.md) + continuous integration [`ci.yml`](.github/workflows/ci.yml) + repository guard [`repo_guard.py`](scripts/repo_guard.py) + [Contributing guide](CONTRIBUTING.md) | `[Drafted]` |

### 2.3 Repository Structure (Current + Initial Plan)

```text
Yuki/
├── README.md                         # Project entry (Chinese)
├── README.en.md                      # Project entry (English)
├── LICENSE                           # [TODO] Root OSI license (MIT or Apache-2.0)
├── CONTRIBUTING.md                   # [Existing] Contributing guide: directory boundaries, self-checks, offline & license rules
├── AGENTS.md                         # [Existing] Repository-wide working rules for coding tools & teammates
├── .github/workflows/ci.yml          # [Existing] CI: repository guard, tests, CLI and benchmark smoke runs, offline asset check
├── scripts/repo_guard.py             # [Existing] Repository guard: directories, links, privacy, external assets & R4.1 checksums
├── simulation/
│   ├── index.html                    # [Existing] Zero-dependency bilingual 2D demo v0.2, can use the local Python core
│   ├── dashboard.html                # [Existing] Bilingual team progress board
│   ├── mujoco/                       # [Existing] Optional MuJoCo stage 1 / 1.5 comparison, planner closed-loop & Blender replay script (deps & media outside repo)
│   ├── ros2_bridge/                  # [Existing] Optional stage 2 ROS 2 Jazzy topology planning bridge & loopback config (ROS 2 deps outside repo; Nav2 & hardware pending)
│   └── assets/                       # [Existing] Team logo SVGs (light, dark, icon)
├── docs/
│   ├── NAISC-2027-Micron-开发计划.md   # [Existing] Competition roadmap & ROS 2 plan
│   ├── NAISC-2027-Micron-任务拆解与分工清单.md  # [Existing] Task breakdown (WBS) & role claim sheet
│   ├── NAISC-2027-Micron-项目总企划与技术路线.md  # [Existing] Master plan & technical roadmap
│   ├── DEVLOG.md                     # [Existing] Development log (newest entry first)
│   ├── 方案企划.md                    # [Existing] Original modular chassis proposal
│   ├── protocol/README.md            # [Existing] Draft communication interface
│   ├── architecture-and-dataflow.md  # [Existing] Architecture & dataflow (Deliverable #1)
│   ├── presentation/outline.md       # [Existing] Presentation outline (Deliverable #1)
│   ├── design/algorithm-extensions.md  # [Existing] Heading A* & clearing-time risk (Deliverables #3, #6, #7)
│   ├── reports/
│   │   ├── spatial-constraints-analysis.md     # [Existing] Spatial constraints & rejected shortest paths (Deliverable #6)
│   │   ├── obstacle-decision-analysis.md       # [Existing] Wait-vs-Detour analysis (Deliverable #7)
│   │   ├── system-overview-and-limitations.md  # [Existing] Capabilities & limitations (Deliverable #8)
│   │   ├── signature-differentiators.md        # [Existing] Signature features report
│   │   └── hardware-aware-closed-loop.md       # [Existing] Hardware-aware closed-loop whitepaper
│   ├── briefing-questions-2027-02-18.md  # [Existing] Questions for the briefing
│   └── license-and-compliance-audit.md   # [Existing] License & compliance audit
├── planner/                          # [Existing] v0.2 standalone Python core planner (Deliverables #2, #3, #6, #7)
│   ├── cli.py                        #   Command-line queries (python -m planner.cli)
│   ├── server.py                     #   Local JSON API for the web demo (python -m planner.server)
│   ├── models.py                     #   Map, robot, result data structures
│   ├── graph.py                      #   Heading-aware search graph shared by all algorithms
│   ├── map_loader.py                 #   Map / aisle / keep-out zone parser & adapter
│   ├── constraints.py                #   Clearance, footprint & swept-turn feasibility checker
│   ├── algorithms/                   #   dijkstra.py, astar.py, dstar_lite.py, heading_astar.py, corridor_alt.py, adaptive.py (auto)
│   ├── decision.py                   #   Wait-vs-Detour ETA & clearing-time evaluator
│   ├── risk_decision.py              #   Risk-weighted decision for uncertain clearing times
│   ├── formation.py, balance_planner.py, corridor_guard.py              #   [Existing] Signature features
│   ├── hosmc_controller.py, hardware_dynamics.py, sensor_fusion.py      #   [Existing] Physics simulation
│   ├── coupled_pipeline.py           #   [Existing] Software pipeline coupling planning, balance, localisation & guard
│   ├── hil_protocol.py               #   [Existing] Software protocol layer & watchdog (fault-injection tests)
│   └── geometry_envelope.py          #   [Existing] Swept footprint & tip-over envelope (placeholder parameters)
├── configs/                          # [Existing] v0.2 synthetic maps, placeholder robot classes & scenarios
│   ├── maps/                         #   sample_fab.json, medium_fab.json, web_demo.json (web demo map)
│   ├── robot_classes/                #   micron_placeholder.json, web_demo.json (web demo robots)
│   └── scenarios/                    #   Rejected shortest path & Wait-vs-Detour scenarios
├── benchmarks/                       # [Existing] v0.1 run_all.py + results/latest.{csv,json,md} (Deliverables #3, #5)
│   └── benchmark_speed_ace.py, signature_metrics.py  # [Existing] Corridor-ALT speed & feature simulation data
├── tests/                            # [Existing] v0.2 unit & scenario regression tests (standard-library unittest)
├── hardware/                         # [Existing] Reused base chassis CAD (Solo R4.1 DD / R3 DD) & PCB reviews
├── firmware/                         # [Existing] Reused early dual-board PlatformIO reference
└── licenses/
    └── mini-wheel-foot-robot-MIT.txt # [Existing] Upstream third-party MIT license notice
```

---

## 3. Algorithm Roadmap, Constraints & Benchmarking

### 3.1 Multi-Algorithm Comparison (3 Implemented)

All candidate planners operate on the **exact same graph / grid representation, spatial feasibility validator, and travel-time cost model** to ensure a fair comparison:

| Candidate Algorithm | Role | Replanning Strategy | Expected Strengths & Trade-offs |
|---|---|---|---|
| **1. Dijkstra (Time-Cost)** | Baseline 1 (deterministic optimal baseline) | Full recomputation | Guarantees the exact time-optimal path; verifies constraint correctness; expands more nodes on large fab grids. |
| **2. Time-Weighted A\*** | Baseline 2 (efficient heuristic search) | Full recomputation | Admissible lower-bound heuristic $h(n) = \frac{d_{\text{euclid}}(n, g)}{v_{\max}}$; fewer expansions than Dijkstra with exact optimality preserved; fastest median time in v0.1. |
| **3. D\* Lite (Incremental)** | Candidate 3 (incremental real-time replanning) | Incremental local repair | Reuses the prior search tree when local aisle blockages appear; fewer replanning expansions on the 900-node grid (P50 42 vs 86), but slower than A\* in wall-clock time in pure Python. |
| **4. Continuous-Heading A\*** *(extension, prototype)* | Extended candidate (heading / turning-angle constraints) | Full recompute | [`heading_astar.py`](planner/algorithms/heading_astar.py) uses the aisle heading as state and adds in-place turning time to the ETA; continuous headings and minimum turning radius are not implemented. It is available as a module only and is not part of the comparison below; see [Algorithm extensions (Chinese)](docs/design/algorithm-extensions.md). |
| **5. Corridor-ALT A\*** *(extension)* | Speed candidate for large maps | New search on a reused offline index | Exactly optimal; clearly faster than A\* on large maps with long aisles, slower on small ones. Run it with `--algo corridor_alt`; it is not part of the comparison below, see Section 3.5. |
| **6. Adaptive `auto`** *(extension)* | Picks an algorithm from the map structure | Depends on the selected algorithm | [`adaptive.py`](planner/algorithms/adaptive.py) classifies each graph once: A\* for small and dense maps, Corridor-ALT for maps with long corridors. Run it with `--algo auto`; A\* stays the default, see Section 3.5. |

**What v0.1 measured** (pure Python standard library, synthetic maps and placeholder robot classes):

- **Time-Weighted A\* has the lowest median wall-clock time** for both initial planning and replanning, on the 21-node sample map and on the 900-node grid. It is the current default (`--algo astar`).
- **D\* Lite expands fewer states when replanning on the 900-node grid** (P50 42 vs 86 for A\*), yet takes longer (0.289 ms vs 0.130 ms) because each repaired state costs more queue and `rhs` bookkeeping in pure Python. On the 21-node map it also expands more states than A\* (16 vs 11).
- These are medians. Dijkstra is sometimes faster than A\*: by a few microseconds of P50 in single scenarios, and in the P100 column, which is noisy. The final solver choice waits for the official map (task `A7`).

**Comparison matrix** (`sample_fab`, 100 repeats per case, P50 / P100 in ms; synthetic map, placeholder robot classes):

| Scenario | Algorithm | Path Distance (m) | Travel Time (s) | ETA incl. waiting (s) | Feasible? | Initial Plan P50 / P100 (ms) | Replan P50 / P100 (ms) |
|---|---|---:|---:|---:|---|---:|---:|
| Narrow aisle rejection (Class C, `S3→G2`) | Dijkstra | 56.00 | 70.00 | 70.00 | Yes | 0.022 / 0.063 | — |
| Narrow aisle rejection (Class C, `S3→G2`) | A\* | 56.00 | 70.00 | 70.00 | Yes | 0.028 / 0.049 | — |
| Narrow aisle rejection (Class C, `S3→G2`) | D\* Lite | 56.00 | 70.00 | 70.00 | Yes | 0.075 / 0.263 | — |
| Swept-turn rejection (Class C, `S1→G3`) | Dijkstra | 54.00 | 67.50 | 67.50 | Yes | 0.021 / 0.190 | — |
| Swept-turn rejection (Class C, `S1→G3`) | A\* | 54.00 | 67.50 | 67.50 | Yes | 0.027 / 0.120 | — |
| Swept-turn rejection (Class C, `S1→G3`) | D\* Lite | 54.00 | 67.50 | 67.50 | Yes | 0.057 / 0.646 | — |
| Blockage, 8 s → `WAIT` (Class B, `A2→G1`) | Dijkstra | 24.00 | 20.00 | 28.00 | Yes | 0.013 / 0.202 | 0.025 / 0.203 |
| Blockage, 8 s → `WAIT` (Class B, `A2→G1`) | A\* | 24.00 | 20.00 | 28.00 | Yes | 0.010 / 0.079 | 0.014 / 0.065 |
| Blockage, 8 s → `WAIT` (Class B, `A2→G1`) | D\* Lite | 24.00 | 20.00 | 28.00 | Yes | 0.036 / 0.050 | 0.049 / 0.197 |
| Blockage, 45 s → `DETOUR` (Class B, `A2→G1`) | Dijkstra | 32.00 | 40.00 | 40.00 | Yes | 0.013 / 0.049 | 0.024 / 0.147 |
| Blockage, 45 s → `DETOUR` (Class B, `A2→G1`) | A\* | 32.00 | 40.00 | 40.00 | Yes | 0.009 / 0.083 | 0.014 / 0.021 |
| Blockage, 45 s → `DETOUR` (Class B, `A2→G1`) | D\* Lite | 32.00 | 40.00 | 40.00 | Yes | 0.035 / 0.063 | 0.049 / 0.167 |
| All aisles blocked → `SAFE_HOLD` (Class B, `A2→G1`) | Dijkstra | — | — | — | No | 0.013 / 0.021 | 0.015 / 0.152 |
| All aisles blocked → `SAFE_HOLD` (Class B, `A2→G1`) | A\* | — | — | — | No | 0.010 / 0.016 | 0.023 / 0.054 |
| All aisles blocked → `SAFE_HOLD` (Class B, `A2→G1`) | D\* Lite | — | — | — | No | 0.035 / 0.056 | 0.057 / 0.114 |

All three algorithms return the same travel time and decision in every case; the benchmark aborts if they disagree. Full data: [`latest.md`](benchmarks/results/latest.md) · [`latest.csv`](benchmarks/results/latest.csv) · [`latest.json`](benchmarks/results/latest.json).

### 3.2 Spatial Constraint Modelling & "Shortest Path Rejected" Case

#### Supported Robot Classes (Placeholders until the 2027-02-18 Micron Briefing)

| Profile | Footprint (W × L) | Safety Clearance (per side) | Speed Limit | Source |
|---|---|---|---|---|
| **Micron Class A (Compact)** | `0.60 m × 0.80 m` | `0.15 m` | `1.50 m/s` | Team placeholder, not Micron data |
| **Micron Class B (Standard)** | `0.80 m × 1.00 m` | `0.20 m` | `1.20 m/s` | Team placeholder, not Micron data |
| **Micron Class C (Heavy / Wide)** | `1.30 m × 1.70 m` | `0.25 m` | `0.80 m/s` | Team placeholder, not Micron data |
| *Yuki Extension: `1×1` Solo* | `0.70 m × 0.65 m` | `0.20 m` | `1.20 m/s` | Current demo example |
| *Yuki Extension: `1×2` Duo* | `1.90 m × 1.65 m` | `0.20 m` | `1.05 m/s` | Current demo example |

> The values above come from [`micron_placeholder.json`](configs/robot_classes/micron_placeholder.json) and drive the Python planner and benchmarks. The web demo uses its own map and larger Class A/B/C placeholders (for example, Class B is `1.15 m × 1.45 m`), exported as the [`web_demo.json` map](configs/maps/web_demo.json) and [robots](configs/robot_classes/web_demo.json). With these two files, the CLI gives the same results as the web demo's Python core mode.

#### Core Feasibility Rules

1. **Aisle Clearance Constraint**: An edge $e$ is traversable iff $W_{\text{aisle}}(e) \ge W_{\text{robot}} + 2 c_{\text{safe}}$.
2. **Keep-Out Zones (hard constraint)**: Any node or swept segment intersecting static or dynamic keep-out polygons is pruned before expansion.
3. **Swept Turning Envelope**: At a junction turn between edges $e_1 \to e_2$, the required swept diameter $D_{\text{turn}} = \sqrt{(W_{\text{robot}} + 2 c_{\text{safe}})^2 + (L_{\text{robot}} + 2 c_{\text{safe}})^2}$ must fit within $\min(W_{\text{aisle}}(e_1), W_{\text{aisle}}(e_2))$ (or pass a polygon swept-area check for articulated / large loads).

#### Concrete Example: Geometric Shortest Path Rejected

Both cases run on `sample_fab` with the placeholder Class C and can be reproduced from the CLI:

- **Aisle width**: `python -m planner.cli --robot class_c --start S3 --goal G2`
  - The geometric shortest path (40.00 m) uses the `1.35 m` shortcut `M2-M3`. Class C needs $1.30 + 2 \times 0.25 = 1.80\text{ m}$ → **Rejected (`INSUFFICIENT_AISLE_WIDTH`)**. The planner returns a feasible 56.00 m route. Class B needs 1.20 m and is accepted.
- **Swept turn**: `python -m planner.cli --robot class_c --start S1 --goal G3`
  - Class C fits the `2.40 m` aisle when driving straight, but the 90° corner `A2>A3>G3` sweeps $\sqrt{1.80^2 + 2.20^2} = 2.84\text{ m}$ → **Rejected (`SWEPT_TURN_VIOLATION`)**. The planner returns a feasible 54.00 m route instead of the 30.00 m shortest one.
- **Web demo**: Preset 1 in [`simulation/index.html`](simulation/index.html) shows the width case, and the "Tight Turn" and "Keep-Out" buttons show the other two rejection reasons, using the web demo's own map and placeholders.

### 3.3 Dynamic Obstacle Decision: Wait vs. Detour

When an unexpected obstacle blocks an active segment with an estimated or assumed clearing time $T_{\text{clear}}$, Yuki evaluates both strategies by **Estimated Time of Arrival (ETA)** from the robot's current state:

$$T_{\text{wait}} = T_{\text{direct\_remaining}} + T_{\text{clear}}, \qquad T_{\text{detour}} = T_{\text{replan\_alternate}}$$

- **Break-Even Clearing Threshold**: $T_{\text{clear}}^* = T_{\text{detour}} - T_{\text{direct\_remaining}}$
- **Decision Policy**:
  - If $T_{\text{clear}} \le T_{\text{clear}}^*$ (and a safe holding zone exists): **WAIT in place** and resume once cleared.
  - If $T_{\text{clear}} > T_{\text{clear}}^*$ (and a feasible detour exists): **DETOUR immediately** and replan.
  - If no feasible detour exists and the blockage is permanent or of unknown duration: **SAFE HOLD & ESCALATE** (stop safely and report that no feasible route exists).

| Scenario | Assumed Clearing Time $T_{\text{clear}}$ | Decision | Rationale |
|---|---|---|---|
| Transient congestion | Short ($T_{\text{clear}} < T_{\text{clear}}^*$, e.g. `8 s`) | **Wait** | The detour adds distance and a lower speed limit; waiting reaches the goal sooner. |
| Sustained aisle blockage (equipment maintenance) | Long ($T_{\text{clear}} > T_{\text{clear}}^*$, e.g. `45 s`) | **Detour** | The bypass corridor yields a strictly lower ETA despite the extra path length. |
| All feasible aisles blocked | Unknown / persistent | **Safe Hold (`SAFE_HOLD`)** | The planner explicitly reports constraint violations instead of falling back to an unsafe route. |

### 3.4 Compute-Time Benchmark Protocol

To support a transparent live speed assessment:

- **Strict Timing Isolation**: Measure pure solver latency (`time.perf_counter_ns()`), strictly isolated from map rendering and UI frame updates.
- **Reported Metrics**: **Typical = Median (P50)** and **Worst-Case = Observed Max (P100)** over $N \ge 100$ repeated randomised legal `(start, goal)` queries plus obstacle injection runs, reporting CPU model, OS, Python/C++ version, and map size (nodes/edges or grid cells).

**Measured v0.1 results**: synthetic maps and placeholder robot classes, 100 random queries per map with one live blockage each, seed 2027. Test rig: Intel Core i9-14900HX, Windows 11, CPython 3.14.7.

| Benchmark Suite | Map Scale | Algorithm | Initial Typical P50 (ms) | Initial Worst P100 (ms) | Replan Typical P50 (ms) | Replan Worst P100 (ms) | Expanded P50 (initial / replan) |
|---|---|---|---:|---:|---:|---:|---:|
| `sample_fab` (synthetic) | 21 nodes / 32 edges | Dijkstra | 0.014 | 0.113 | 0.019 | 0.035 | 18 / 30 |
| `sample_fab` (synthetic) | 21 nodes / 32 edges | A\* | 0.011 | 0.080 | 0.016 | 0.055 | 5 / 11 |
| `sample_fab` (synthetic) | 21 nodes / 32 edges | D\* Lite | 0.043 | 0.132 | 0.088 | 2.090 | 11 / 16 |
| `synthetic_grid_30x30` (synthetic) | 900 nodes / 1740 edges | Dijkstra | 1.142 | 4.195 | 0.426 | 2.842 | 1378 / 502 |
| `synthetic_grid_30x30` (synthetic) | 900 nodes / 1740 edges | A\* | 0.406 | 4.710 | 0.130 | 4.481 | 280 / 86 |
| `synthetic_grid_30x30` (synthetic) | 900 nodes / 1740 edges | D\* Lite | 1.362 | 8.861 | 0.289 | 5.561 | 428 / 42 |
| Official Micron Fab Map *(post-briefing)* | `[TBD @ Briefing]` | — | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` | `[TBD]` |

- **Not included in solve time**: Building the constraint graph once per map and robot class takes P50 3.2 ms (`sample_fab`) and 38.9 ms (900-node grid); it is reported separately.
- P100 is a single observed maximum and changes from run to run with system jitter.
- The web demo shows single solve times from the browser or the local Python core; those are separate from this table.

### 3.5 Corridor-ALT A\* on Large Maps (merged into main)

[`corridor_alt.py`](planner/algorithms/corridor_alt.py) contracts long aisles without branches into single edges, merges states that have the same legal turns, and guides A\* with ALT landmark bounds. Results stay exactly optimal: every benchmark query is compared with Dijkstra (error < 1e-9 s) and every route passes the constraint check again. A blockage can only increase true travel times, so replanning never recomputes the landmark tables.

| Map (synthetic) | Nodes / edges | Initial P50: A\* / Corridor-ALT (ms) | Initial speedup | Replan P50: A\* / Corridor-ALT (ms) | Replan speedup | Fewer mean expansions (initial / replan) |
|---|---|---:|---:|---:|---:|---:|
| `sample_fab` | 21 / 32 | 0.0143 / 0.0311 | **0.46×** | 0.0163 / 0.0277 | **0.59×** | 51.9% / 58.9% |
| `medium_fab` | 98 / 143 | 0.0399 / 0.0473 | **0.84×** | 0.0374 / 0.0354 | **1.06×** | 68.8% / 83.1% |
| `synthetic_grid_30x30` | 900 / 1740 | 0.3202 / 0.1578 | **2.03×** | 0.1003 / 0.0902 | **1.11×** | 85.5% / 75.6% |
| `fab_1200` | 1174 / 1226 | 0.2893 / 0.0771 | **3.75×** | 0.2233 / 0.0581 | **3.84×** | 97.5% / 96.0% |
| `fab_3600` | 3638 / 3815 | 1.2284 / 0.1729 | **7.11×** | 0.4996 / 0.0924 | **5.41×** | 98.4% / 96.9% |

- **Not faster on small maps**: initial planning on `sample_fab` runs at only 0.46× the speed of A\*, and on `medium_fab` at 0.84×, because every query has a fixed cost. Initial speedups over three consecutive runs on the same machine: `sample_fab` 0.42–0.46×, `medium_fab` 0.81–0.85×, `fab_3600` 7.1–8.0×. Another run recorded when the module was delivered gave 0.42× and 0.76×. A\* therefore stays the default.
- **Map limits**: `fab_1200` and `fab_3600` are synthetic placeholders generated with long aisles, the case corridor contraction suits best; they do not represent Micron's official layout. The 30×30 grid has no corridors and is closer to the general case; its replan P50 is close to A\* (0.99–1.22× over three runs).
- **Not included in solve time**: the corridor index is built offline once per map and robot class (39.2 ms on `fab_3600`), on top of the shared constraint graph (2.2 s on the same map).
- 100 queries per map, 3 repeats each, seed 2027, same test rig as Section 3.4. The timing method differs from the Section 3.4 script, so do not mix numbers from the two tables. Full P50 / P95 / P100: [`speed_ace.md`](benchmarks/results/speed_ace.md).

**Adaptive `auto`** ([`adaptive.py`](planner/algorithms/adaptive.py)): it picks A\* below 128 nodes or when too few corridors can be contracted, and Corridor-ALT otherwise. The table shows P50 values, each cell as `auto` / A\*:

| Map (synthetic) | Nodes / edges | `auto` picks | Warm initial (µs) | Initial speedup | Warm replan (µs) | Cold first plan (ms) |
|---|---|---|---:|---:|---:|---:|
| Small, `sample_fab` | 21 / 32 | A\* | 20.00 / 20.48 | 1.02× | 21.95 / 22.05 | 0.029 / 0.030 |
| Dense 30×30 grid | 900 / 1740 | A\* | 475.73 / 461.65 | **0.97×** | 140.62 / 137.15 | 0.783 / 0.908 |
| Medium, corridors | 263 / 272 | Corridor-ALT | 48.65 / 93.83 | **1.93×** | 54.17 / 154.10 | 1.451 / 0.372 |
| Large, `fab_3600` | 3638 / 3815 | Corridor-ALT | 148.50 / 1538.45 | **10.36×** | 97.35 / 610.00 | 33.274 / 1.563 |

- **No gain on the dense grid**: the warm initial P50 of `auto` is 3.05% above calling A\* directly, with a median paired difference of +0.38 µs per query. Once warmed up, choosing Corridor-ALT explicitly is faster on this map (225.53 µs), but its cold start takes about 114 ms.
- **Slower cold start**: medium and large maps build the corridor index on first use, which takes clearly longer than A\* (last column, excluding graph construction). For a single query, use A\* directly.
- **Run-to-run variation**: a re-run on the same machine after integration gave an initial speedup of 9.26× on the large map and 2.03× on the medium one, and a difference of −1.4% on the dense grid. The ETA error against Dijkstra is 0 on all four maps.
- 120 queries per map, 8 paired rounds, seed 2027, Class A only, so do not mix these numbers with the table above. Reproduce with `python -m tests.test_adaptive_planner --benchmark`.

### 3.6 Signature Features & Physics-Aware Simulation (merged into main)

These modules are software simulations. They are **not connected to the CLI, the local API or the default solvers**, and do not affect Class A/B/C results. Loads, friction, sensor noise and chassis parameters are synthetic assumptions, not calibrated on hardware.

| Module | Simulated scenario | Measured result |
|---|---|---|
| Formation selection [`formation.py`](planner/formation.py) | `sample_fab`, `S1→G1`, loads of 0.3 / 2 / 4 kg | Selects `1×1` / `1×2` / `2×2`; needs 1.10 / 2.30 / 2.40 m straight and 1.521 / 3.081 / 3.538 m for a 90° turn |
| Tray balance planning [`balance_planner.py`](planner/balance_planner.py) | `1×1`, `sample_fab` `S1→M2` | Travel time 24.43 → 27.52 s (+12.6%); peak lateral acceleration 1.50 → 0.35 m/s², equivalent tilt 8.70° → 2.04° |
| Corridor guard [`corridor_guard.py`](planner/corridor_guard.py) | Obstacle appears 2.0 m ahead at 0.8 m/s, with command latency | All 50 frames stay on the expected route, 0.34 m left after stopping; an obstacle placed directly inside the robot envelope cannot be avoided (75% on route in that case) |
| Tray control [`hosmc_controller.py`](planner/hosmc_controller.py) | Sharp turn + load step + wet floor, PID / SMC / HOSMC | Peak tilt 0.356° / 0.077° / 0.064°; total torque variation 6.46 / 69.14 / 30.21 N·m |
| Slip detection & fusion [`sensor_fusion.py`](planner/sensor_fusion.py) | 1000 frames in a straight aisle, right wheel slips midway | Truly on route: 36.9% with wheels only, 100% with gyro and scan fusion; largest true offset 2.611 m / 0.006 m; slip alarm after 70 ms |

- HOSMC varies torque less than SMC but still far more than PID. Over 20 random seeds its peak tilt is 0.060–0.098°, overlapping SMC (0.072–0.084°), so it does not beat SMC in every run.
- The guard does not call the Wait-vs-Detour decision itself: the caller supplies the alternative route, and the switch happens only at a junction while stopped. The coupled pipeline below links the two.
- The fused run stays 100% on route for all 20 random seeds, with a largest offset of 0.011 m. This is one synthetic scenario, not a safety guarantee.
- Reproduce with `python -m benchmarks.signature_metrics`; the guard numbers are asserted in [`test_signature_features.py`](tests/test_signature_features.py). Full discussion: [Signature differentiators report](docs/reports/signature-differentiators.md) and [Hardware-aware closed-loop whitepaper](docs/reports/hardware-aware-closed-loop.md) (the whitepaper's performance data come from the Sprint 3 baseline `c7d4537`; its module status is updated to Sprint 4).

**New in Sprint 4** (also not connected to the CLI, the local API or the web demo):

| Module | What it does | Verification and limits |
|---|---|---|
| Coupled software pipeline [`coupled_pipeline.py`](planner/coupled_pipeline.py) | Runs formation, balance planning, localisation uncertainty, the corridor guard and Wait-vs-Detour as one flow: worse localisation widens the clearance and changes the route, and a scanned intrusion triggers waiting, a detour or `SAFE_HOLD` | [9 end-to-end tests](tests/test_multi_scenario_e2e.py), all on synthetic scenarios; new routes are dispatched only while stopped at a junction |
| Software protocol layer [`hil_protocol.py`](planner/hil_protocol.py) | CRC-16 binary frames for motion commands and chassis telemetry, a stream decoder and a watchdog; a timeout, emergency stop or sensor limit enters `SAFE_HOLD`, which needs an explicit reset | Software protocol layer with fault-injection tests, [49 in total](tests/test_hil_protocol.py). Uses synthetic bytes only: no real chassis was connected, and it is not hardware-in-the-loop validation, a safety certification or a hard real-time guarantee |
| Geometry envelope [`geometry_envelope.py`](planner/geometry_envelope.py) | Aisle width for 90° corners and tip-over speed limits. At the best turning radius, Class A / B / C need 1.055 / 1.389 / 2.110 m; the existing circumscribed-circle model gives 1.421 / 1.844 / 2.843 m | [31 tests](tests/test_geometry_envelope.py). Robot sizes, masses and centres of mass are placeholders; a wide radius needs more room, so this does not justify relaxing the existing check; grip is not checked, so always take the lower of this limit and the slip limit from `corner_limits` |

**New in Sprint 5: optional MuJoCo stage 1 rigid-body comparison** ([details and reproduction, Chinese](simulation/mujoco/README.md)). The core software does not depend on MuJoCo. The table shows means over three evaluation seeds with MuJoCo 4.2.0, a 2 ms step and 100 Hz control:

| Controller | Peak roll (°) | Tail mean error (°) | Tray torque total variation (N·m) |
|---|---:|---:|---:|
| PID | 0.4606 | 0.0395 | 13.350 |
| First-order SMC | 0.2969 | 0.0765 | 412.472 |
| HOSMC | 0.2856 | 0.0468 | 148.698 |
| Lightweight PPO | 0.7100 | 0.0281 | 3.598 |

- HOSMC has the lowest peak roll, and its torque total variation is 63.9% below first-order SMC. Lightweight PPO has the lowest tail error and the smoothest torque, but the highest peak roll.
- Limits: a single 6 s synthetic scenario; the wet phase is switched by time, the load is fixed on a tray that can only roll, collisions serve only as a disturbance, and the physical parameters still need calibration on a real robot. The scenario differs from the pure-Python simulation above, so do not mix the numbers.

**Added in Stage 1.5: planner closed-loop, spatial wet patch, and Blender 5.3.1 OptiX pure-visual replay** ([details and reproduction, Chinese](simulation/mujoco/README.md)). In the `sample_fab.json` south-aisle excerpt (`A1 → A2 → A3 → A4` and `A2 → P1 → P2 → A3`), the repository `auto` planner drives a MuJoCo 4.2.0 two-wheel closed loop over coplanar dry/wet floor patches (`μ = 0.65 → 0.25 → 0.65`, including cross-boundary two-wheel contact tests), covering both a 45 s blockage detour (`A2 → P1 → P2 → A3 → A4`, arrives 46.48 s) and a 2 s short-blockage wait (0.013 m stop drift, arrives 24.19 s). All 9 detour runs and 1 wait run arrive with zero obstacle or wall contact. Three-seed (41 / 73 / 101) detour means:

| Tray controller | Arrival (s) | Goal error (m) | Path RMSE (m) | Peak roll (°) | Roll MAE (°) | Torque TV (N·m) |
|---|---:|---:|---:|---:|---:|---:|
| PID | 46.61 | 0.0181 | 0.1343 | 0.2029 | 0.0441 | 91.08 |
| HOSMC | 46.58 | 0.0169 | 0.1335 | 0.2415 | 0.0483 | 1177.05 |
| PPO | 46.61 | 0.0186 | 0.1333 | 0.3833 | 0.0427 | 19.12 |

- [`render_blender_cleanroom.py`](simulation/mujoco/render_blender_cleanroom.py) consumes the 60 Hz physics trajectory directly (no secondary physics in the renderer) and was used off-repo with Blender 5.3.1 OptiX to render a 13 s snow-white cleanroom 3D showcase video and three 1080p keyframes.
- Limits: covers only the synthetic south-aisle excerpt, one blockage, and two clearing times; the payload stays fixed on a single-axis roll tray, physical parameters await real-robot calibration, and 5 Hz pose corrections and clearing estimates rely on simulated state and known geometry; rendered video and PNG stills stay outside the repository.

**Added in Stage 2: optional ROS 2 Jazzy topology planning bridge** ([details and reproduction, Chinese](simulation/ros2_bridge/README.md)). [`simulation/ros2_bridge/`](simulation/ros2_bridge/README.md) adds a pure standard-library adapter ([`bridge_core.py`](simulation/ros2_bridge/bridge_core.py)) and a lazy-loaded ROS 2 Jazzy node ([`yuki_planner_node.py`](simulation/ros2_bridge/yuki_planner_node.py)) reusing the repository's `auto` planner and Wait-vs-Detour decision engine; core software and standard-library tests run without ROS 2. Verified on WSL2 Ubuntu 24.04.5 (ROS 2 Jazzy `rclpy` 7.1.13 + Fast DDS 2.14.7 over isolated `127.0.0.1` UDP loopback) using the synthetic `sample_fab.json` map and placeholder robots across `/yuki/goal_pose`, `/yuki/blocked_edges`, `/yuki/plan`, `/yuki/decision_status`, and `/yuki/cmd_vel`: passes goal planning (`CONTINUE`), 8 s short-blockage wait (`WAIT`, empty path and zero velocity), 45 s long-blockage detour (`DETOUR`, `A2 → P1 → P2 → A3 → A4 → G1`), empty-snapshot recovery (`CONTINUE`), 3 s preview-timeout zero speed, and invalid JSON rejection (`INVALID_INPUT`). All 318 tests have zero failures across 5 environments (304 offline required / 14 skipped; 317 with MuJoCo / 1 skipped; 305 with WSL2 Jazzy / 13 skipped).

- Limits: uses a fixed topological start node (`start_node` and optional `arrived_from` stay fixed during node execution) and local loopback only, with no dynamic localisation or trajectory tracking; `/yuki/cmd_vel` is a time-bounded open-loop simulation preview with remapping disabled and must never connect to real hardware; **Nav2 behavior tree plugin integration and physical robot testing remain pending**, and tests do not measure control accuracy, planning latency, or production safety metrics.

---

## 4. Original Competition Work vs. Reused Base & Licensing

### 4.1 Clear Provenance Boundary

`Yuki` builds on selected open design materials from the team lead's personal two-wheel-legged robot project as an optional hardware reference, while **all NAISC 2027 path planning software, constraint models, benchmarks, and fab visualisations are developed originally for this competition**:

| Scope | Included Assets | Classification |
|---|---|---|
| **NAISC 2027 Competition Original Work** | Standalone path planner (`planner/`), Micron 3-class profiles and map adapter (`configs/`), multi-algorithm and speed benchmark suite (`benchmarks/`), fab interactive 2D demo (`simulation/index.html`), Wait-vs-Detour and swept-turn logic, competition docs and slides (`docs/NAISC-2027-Micron-开发计划.md`, `docs/presentation/`). | **Original to `Yuki` for NAISC 2027** |
| **Reused Personal Robot Base** | Historical mechanical CAD (`hardware/cad/solo-r3-dd/`, `solo-r41-dd/`), PCB review files (`hardware/pcb/`), early firmware evaluation (`firmware/platformio-eval/`), and early modular proposal / protocol notes (`docs/方案企划.md`, `docs/protocol/`). | **Reused reference base (optional hardware demonstration layer only)** |

### 4.2 License & Open-Source Compliance

- **NAISC Compliance Requirement**: All third-party libraries, code, and assets used must be under OSI-approved licenses with no commercial-use restrictions (e.g. **MIT**, **Apache-2.0**, **BSD-3-Clause**).
- **Upstream Attribution**: Retained in [`licenses/mini-wheel-foot-robot-MIT.txt`](licenses/mini-wheel-foot-robot-MIT.txt) (MIT License).
- **Root License `[PENDING OWNER CONFIRMATION]`**: We recommend adding a root `LICENSE` file under the **MIT License** (or **Apache-2.0**) covering all original NAISC 2027 code and documentation in this repository.

---

## 5. Capabilities, Tools, Data Sources & Known Limitations

- **Current Capabilities**: Python planner with a CLI for arbitrary start/goal queries, three algorithms, aisle-width / keep-out / swept-turn checks with rejection reasons, Wait-vs-Detour decisions and P50/P100 benchmarks; local JSON API for the web demo; heading A\* and risk-weighted decision prototypes; optional Corridor-ALT A\* and adaptive `auto`; software-only simulations of formations, tray balance, the corridor guard, tray control and slip detection with fusion, plus a pipeline that couples them; software protocol layer and geometry envelope modules; bilingual offline/online 2D demo with live start/goal, obstacle injection, algorithm comparison and `1×1 / 1×2 / 2×2` playback.
- **Core Stack**: Python 3.11+ (planner, benchmarks and tests use the standard library only; developed and tested on CPython 3.14), HTML5 Canvas / vanilla JS (zero-dependency offline visualiser), optional ROS 2 Jazzy topology planning bridge (local loopback verified; Nav2 behavior tree and physical robot integration pending).
- **Data Sources**:
  - The planner, benchmarks and web demo use **synthetic fab corridors and example robot footprints**, explicitly marked as placeholders.
  - Official fab layouts, the 3 robot classes, and evaluation cases will be ingested upon release at the **2027-02-18 Micron Challenge Briefing**.
- **Known Limitations**:
  1. The web demo runs its built-in JavaScript solvers by default and counts turning time. In Python core mode the results come from the local server and the ETA has no turning time, so ETAs and routes can differ between the two modes. If the local server runs a different map or robots, the page says so and falls back to the built-in solvers. Official 3-class profiles are pending the briefing. Start and goal must be map nodes, not free coordinates.
  2. Multi-agent dynamic traffic congestion (fleet-level MAPF) is out of initial scope unless specified at the Micron briefing; the current focus is single-query / single-formation real-time planning against dynamic obstacles.
  3. Clearing time $T_{\text{clear}}$ is treated as an explicit scenario parameter / sensitivity input rather than predicted from historical fab telemetry (unless telemetry is provided in the official pack).
  4. Physical dual-robot hardware integration (`1×2`) depends on bench safety validation and will not block software deliverables.
  5. The signature modules in Section 3.6 are verified only in synthetic scenarios, not calibrated on hardware. The coupled pipeline links them to planning decisions in software simulation, but it is not connected to the CLI, the local API or the web demo.
  6. The `2×2` formation in the web demo runs only in the built-in solvers. Its placeholder size (`2.10 m × 2.10 m`, clearance `0.22 m`) differs from the Python module (`2.00 m × 2.20 m`, clearance `0.20 m`), so the numbers are not directly comparable.

---

## 6. Teammate Quick Start, Roles & Roadmap

### 6.1 Quick Start

```bash
# 1. Clone the repository
git clone https://github.com/miemiess/Yuki-Robot.git
cd Yuki-Robot

# 2. Launch the existing zero-dependency 2D demo
# Open simulation/index.html directly in any modern browser (Chrome / Edge / Safari),
# or visit: https://miemiess.github.io/Yuki-Robot/?lang=en
```

**Python planner and benchmarks** (Python 3.11+, no packages to install). Run from the repository root:

```bash
# 3. Plan any start/goal with a selected robot class
python -m planner.cli --map configs/maps/sample_fab.json --robot class_b --start S1 --goal G4

# 4. See why the shortest path is rejected (Chinese output)
python -m planner.cli --robot class_c --start S1 --goal G3 --lang zh

# 5. Block an aisle and compare waiting with detouring
python -m planner.cli --robot class_b --start A2 --goal G1 --arrived-from A1 --block-edge A2-A3 --clearing-time 45 --algo dstar_lite

# 6. Start the local API, then open simulation/index.html and click "Python Core"
python -m planner.server

# 7. Run all tests
python -m unittest discover -s tests -v

# 8. Benchmark into a git-ignored folder
python -m benchmarks.run_all --runs 100 --export benchmark-results/latest.csv

# 9. Corridor-ALT speed and feature simulation data (printed to the terminal)
python -m benchmarks.benchmark_speed_ace
python -m benchmarks.signature_metrics

# 10. Adaptive auto benchmark (about 1–2 minutes) and repository guard
python -m tests.test_adaptive_planner --benchmark
python scripts/repo_guard.py
```

- Robots: `class_a`, `class_b`, `class_c`, `yuki_1x1`, `yuki_1x2`. Algorithms: `dijkstra`, `astar` (default), `dstar_lite`, `corridor_alt`, `auto`, selected with `--algo` or `--algorithm`. Add `--json` for machine-readable output.
- Exit codes: `0` route found, `1` no usable route or `SAFE_HOLD`, `2` invalid input.
- Without `--export`, the benchmark overwrites the committed files in `benchmarks/results/`. Do this only when you mean to update the published numbers, then update Sections 3.1 and 3.4 too.

### 6.2 Team Roles (3–5 Members)

| Role | Core Ownership | Suggested Lead (`LUCA / ZOEY / YUCHEN / AIKO`) |
|---|---|---|
| **1. Core Planner & Algorithms** | Graph/grid engine, Dijkstra / A\* / D\* Lite, swept-turn constraints, Wait-vs-Detour logic, timing benchmarks | `[TBD]` |
| **2. Map Adapter & Interactive Visualiser** | Micron map and 3-class importer, live start/goal clicking, obstacle injection UI, rejection/decision explainer | `[TBD]` |
| **3. Testing, QA & Documentation** | Edge-case scenarios, clean-environment judge rehearsal, 8-deliverable checklist, presentation deck and README sync | `[TBD]` |
| **4. ROS 2 & Physical Demo** *(optional / 4th–5th member)* | ROS 2 planner node wrapper, RViz2 closed loop, Solo R4.1 DD single/dual-chassis bench validation | `[TBD]` |

> **Task breakdown and claim sheet (Chinese)**: [`docs/NAISC-2027-Micron-任务拆解与分工清单.md`](docs/NAISC-2027-Micron-任务拆解与分工清单.md) (task groups A–F, dependencies, acceptance criteria, and a "can start now" quick reference)

### 6.3 Milestones (February – May 2027)

> Detailed internal weekly breakdown (Chinese): [`docs/NAISC-2027-Micron-开发计划.md`](docs/NAISC-2027-Micron-开发计划.md)

| Timeline | Milestone | Key Exit Criteria |
|---|---|---|
| **Now – 2027-02-07** *(official registration deadline)* | Team registration + standalone Python planner v0.1 + 3-algorithm prototype | Complete official registration before **2027-02-07 12:00 SGT**; CLI and demo support arbitrary queries, Dijkstra/A\*/D\* Lite comparison and a timing script on the synthetic fab map. |
| **2027-02-18** *(official briefing)* | **Meet the Partner / Micron Challenge Briefing** | Ingest the official fab map, **3 official robot classes**, constraint specs and clearing-time rules, and confirm the live judging and submission rubric. |
| **2027-02-19 – 2027-03-28** | Full feature freeze to official specs and deliverable package v1.0 | All 3 official classes pass live arbitrary queries; "shortest path rejected" and Wait-vs-Detour cases documented; typical/worst-case compute benchmarks exported; clean-machine teammate test passed. |
| **2027-03-29 – 2027-05-09** | Optimisation, stress testing and optional ROS 2 / chassis showcase | Replanning speed tuned; final go/no-go decision on the optional physical `1×1` / `1×2` robot demo (**2027-05-09**). |
| **2027-05-10 – 2027-05-27** | Freeze and live-judging dry runs | Offline demo bundle, backup laptop, slides (`docs/presentation/`), and ≥2 cold-start mock judging rehearsals with consistent numbers across code and slides. |
| **2027-05-28 – 2027-05-29** *(official finals)* | **NAISC 2027 Finals Showcase** | Live arbitrary start/goal queries across all 3 Micron classes, live obstacle replanning and speed check, plus the modular Yuki transport extension showcase. |

---

## References

- [NAISC 2027 Official Website & Eligibility](https://naisc.aisingapore.org/#eligibility)
- [NAISC 2027 Official Timeline](https://naisc.aisingapore.org/#timeline)
- [Yuki Detailed Development Plan (Chinese)](docs/NAISC-2027-Micron-开发计划.md)
- [Yuki Micron Track Task Breakdown & Role Sheet (Chinese)](docs/NAISC-2027-Micron-任务拆解与分工清单.md)
- [Yuki Development Log (Chinese)](docs/DEVLOG.md)
- [Repository collaboration guide AGENTS.md (Chinese)](AGENTS.md)
- [Optional MuJoCo stage 1 / 1.5 rigid-body comparison & planner closed-loop (Chinese)](simulation/mujoco/README.md)
- [Optional ROS 2 Jazzy stage 2 topology planning bridge (Chinese)](simulation/ros2_bridge/README.md)
