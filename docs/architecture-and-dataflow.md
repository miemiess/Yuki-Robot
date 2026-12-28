# Yuki 系统架构与端到端数据流详解 | System Architecture & End-to-End Dataflow

> **对应官方交付物**：Deliverable `#1`（Architecture & Dataflow Presentation）· **WBS 编号**：`D1`<br>
> **适用赛道**：NAISC 2027 · Local Track 03（Micron Technology 美光赛道）<br>
> **文档基线**：Phase 1 v0.1（纯 Python 标准库规划核心 + 零依赖 2D 交互演示已实测；地图与 Micron 3 类车型当前为 **2027-02-18 Briefing 前合成占位参数**）<br>
> **关联文档**：[项目主页](../README.md) · [决赛 PPT 骨架](presentation/outline.md) · [空间约束分析](reports/spatial-constraints-analysis.md) · [障碍决策分析](reports/obstacle-decision-analysis.md) · [系统能力与局限](reports/system-overview-and-limitations.md)

---

## 1. 系统总体定位与分层边界 | System Positioning & Layer Boundaries

**Yuki** 面向半导体晶圆厂（Fab-like Facility）环境下的实时自主移动机器人（AMR）路径规划与突发障碍重规划问题，采用**独立软件优先（Standalone-First）**的分层解耦架构：

1. **核心求解与决策层（Core Planner & Decision Engine，`planner/`）**：
   - 纯 Python 3.11+ 标准库实现（**零第三方依赖**），包含配置解析与强校验、空间约束校验器、带入边朝向的状态图构建器、三大路径规划算法（`Dijkstra` / `Time-Weighted A*` / `D* Lite`）、基于预计到达时间（ETA）的 `Wait-vs-Detour` 决策引擎及命令行接口（CLI）。
   - 所有求解计时严格限定在纯搜索与路径回溯区间（`time.perf_counter_ns()`），与地图解析、约束预计算、日志打印及 UI 渲染完全隔离，直接服务现场计算速度评测。
2. **评测基准与回归测试层（Benchmark & Verification Layer，`benchmarks/`、`tests/`）**：
   - 统一对比框架 [`benchmarks/run_all.py`](../benchmarks/run_all.py) 在同一张约束状态图、同一时间代价模型上执行三算法一致性强校验（若任一场景或随机查询的旅行时间或决策不一致立即报错中止），输出 P50（Typical）与 P100（Worst-case）纯求解耗时。
   - 288 项标准库 `unittest` 自动化测试覆盖图加载校验、空间约束、各算法最优性、D\* Lite 增量修复一致性、Wait-vs-Detour 决策、CLI 边界条件、特色仿真、软件耦合流程、软件协议层与几何包络。
3. **零依赖 2D 交互可视化层（Offline-Ready 2D Visualiser，`simulation/index.html`）**：
   - 单文件原生 HTML5 Canvas + Vanilla JavaScript，零网络依赖、零框架构建依赖，支持在普通笔记本上离线演示 3 类占位车型 + Yuki 扩展车型切换、任意起终点点选、三算法对比、动态封堵注入与清障时间滑块调节。
   - **现状透明声明**：网页默认使用内置 JS 求解器、独立示例图（18 节点 / 22 巷道）与较大号占位车型参数。启动 [`planner/server.py`](../planner/server.py) 后可切换到 Python 核心，服务默认加载与网页相同的 [`web_demo.json` 地图](../configs/maps/web_demo.json)和[车型](../configs/robot_classes/web_demo.json)，此时网页与 CLI 使用同一套求解代码。内置 JS 计入转弯时间，Python 核心不计入，因此两种模式的 ETA 和路线可能不同。
4. **可选模块化底盘 / ROS 2 扩展演示层（Optional Modular Chassis & ROS 2 Showcase Layer，WBS `F1`–`F4`）**：
   - 严格处于核心竞赛软件之外的松耦合可选加演层，复用历史机器人底盘参考资料（如 [`hardware/cad/solo-r41-dd/`](../hardware/cad/solo-r41-dd/README.md) 3D 装配查看器与后续 ROS 2 Jazzy 封装），仅用于在主线软件冻结后展示抽象路径如何下发到单车（`1×1`）与双车协同（`1×2`）实体或仿真载体，**绝不构成主线运行依赖**。

---

## 2. 端到端系统架构与数据流图 | End-to-End Architecture & Dataflow

下图展示从地图与车型配置导入，到空间约束图构建、首次路径规划与拒因解释、突发障碍注入与 `Wait-vs-Detour` 决策/重规划，再到性能统计与可视化/下发的完整数据流。

```mermaid
flowchart LR
    subgraph IN["1. Ingestion & Validation / 配置导入与校验"]
        M["Map JSON<br/>configs/maps/sample_fab.json<br/>(2/18 后经 Adapter 接官方图)"]
        R["Robot Class JSON<br/>configs/robot_classes/micron_placeholder.json<br/>(3 类占位 + Yuki 扩展)"]
        ML["map_loader.py<br/>Schema v1 校验 / 长度下界校验"]
        M --> ML
        R --> ML
    end

    subgraph GRAPH["2. Spatial Constraint Graph / 空间约束状态图构建"]
        CV["constraints.py<br/>ConstraintValidator<br/>净宽 / 禁行区 / 转角扫掠"]
        PG["graph.py<br/>PlanningGraph<br/>入边朝向状态图 (u -> v)<br/>边耗时 time[e] 可变数组"]
        ML --> CV
        CV --> PG
    end

    subgraph SOLVE["3. Initial Planning & Explainer / 首次规划与拒因解释"]
        Q["Arbitrary Query<br/>(start, goal, arrived_from, algo)"]
        ALG["algorithms/<br/>Dijkstra / A* / D* Lite<br/>同一状态图 + 同一时间代价"]
        EXP["explain_shortest()<br/>几何最短路 vs 约束违规明细"]
        Q --> ALG
        PG --> ALG
        Q --> EXP
        CV --> EXP
    end

    subgraph DYN["4. Dynamic Obstacle & Replanning / 突发障碍决策与重规划"]
        OBS["Obstacle Event<br/>Blockage(u, v, clearing_time_s)"]
        DEC["decision.py<br/>decide() ETA 对比<br/>WAIT / DETOUR / CONTINUE / SAFE_HOLD"]
        OBS --> DEC
        ALG --> DEC
        PG --> DEC
    end

    subgraph OUT["5. Dispatch, Visualisation & Profiling / 下发、可视化与测速"]
        CLI["cli.py<br/>中英文本 / 严格 JSON 输出"]
        BM["benchmarks/run_all.py<br/>perf_counter_ns 隔离计时<br/>P50 / P100 + CSV/JSON/MD"]
        VIS["simulation/index.html<br/>离线 2D 交互可视化<br/>(可经 planner/server.py 调用核心)"]
        OPT["Optional ROS 2 / Chassis Layer<br/>可选模块化底盘 / ROS 2 扩展演示层"]
        DEC --> CLI
        EXP --> CLI
        DEC --> BM
        DEC -. "planner/server.py 本地 JSON 接口" .-> VIS
        DEC -. "可选加演 (WBS F1-F4)" .-> OPT
    end
```

### 关键架构设计要点 | Key Architectural Decisions

- **带入边朝向的状态空间建模（Heading-Aware State Graph）**：在 [`planner/graph.py`](../planner/graph.py) 中，单次转角是否越界取决于“从哪条边进入当前节点”。若直接在原始节点图上搜索，容易出现“误判合法转角”或“遗漏绕到另一方向直入目标的合法路线”。因此，`PlanningGraph` 将每个通过静态边检查的双向巷道拆分为两条有向入边状态 `(u -> v)` 与 `(v -> u)`，并额外为每个节点保留 1 个无初始朝向的起点状态 `0..n-1`。全部静态边检查与转角扫掠剪枝在建图阶段一次性完成，在线求解时只需访问已过滤的邻接表 `succ` / `pred`。
- **静态约束预计算 vs 动态代价增量更新分离**：静态约束（巷道宽、禁行区多边形、转角扫掠）在 `PlanningGraph.__init__` 一次性计算（`sample_fab` 建图 P50 `3.233 ms`，`synthetic_grid_30x30` 建图 P50 `38.888 ms`）；动态障碍封堵（`block`）、临时限速（`set_speed_limit`）与恢复通行（`unblock`）仅原地修改一维浮点数组 `graph.time[edge_index]`，返回变更边索引列表供 `replan()` 消费。
- **启发式可采纳性与一致性保护**：`PlanningGraph.lower_bound(a, b)` 计算欧氏直线距离除以车型最高限速，并乘以 `HEURISTIC_SCALE = 1 - 1e-9`；同时 [`planner/map_loader.py`](../planner/map_loader.py) 在导入地图时强制校验每条边的 `length_m >= straight_line_distance - 1e-3` 并取 `max(length, straight)`，从数据入口杜绝浮点舍入或畸形边长破坏 A\* 与 D\* Lite 的最优性下界。

---

## 3. 仓库模块与真实代码映射表 | Repository Module Mapping

下表将架构中的每一个逻辑环节逐一映射到当前仓库中真实存在的文件路径与职责：

| 架构层次 | 仓库路径 | 核心符号 / 入口 | 实际职责 | 对应官方交付物 |
|---|---|---|---|---|
| 数据模型 | [`planner/models.py`](../planner/models.py) | `Node`, `Edge`, `KeepOutZone`, `FabMap`, `Robot`, `Violation`, `ShortestPathReport`, `PlanResult`, `Blockage` | 定义不可变数据结构、拒收原因常量及车型衍生包络属性（`required_width_m`, `swept_diameter_m`） | `#1`, `#2`, `#6`, `#7` |
| 配置加载与校验 | [`planner/map_loader.py`](../planner/map_loader.py) | `parse_map`, `load_map`, `load_robots`, `parse_blockages`, `load_scenarios`, `ConfigError` | 读取并严格校验 `schema_version == 1` 的地图、车型与场景 JSON，拦截越界/重复/非法边长 | `#1`, `#2`, `#8` |
| 空间约束引擎 | [`planner/constraints.py`](../planner/constraints.py) | `swept_width`, `distance_to_polygon`, `ConstraintValidator`, `explain_shortest` | 巷道净宽、禁行区边/多边形距离、转角扫掠宽度检查，以及无视车体约束的几何最短路拒因诊断 | `#2`, `#6` |
| 朝向感知搜索图 | [`planner/graph.py`](../planner/graph.py) | `PlanningGraph` (`block`, `unblock`, `set_speed_limit`, `start_state`, `lower_bound`, `result`) | 一次性静态剪枝构建有向边状态图，维护可变边耗时数组 `time[]`，提供三算法共享接口 | `#1`, `#2`, `#3`, `#5` |
| 算法工厂与求解器 | [`planner/algorithms/__init__.py`](../planner/algorithms/__init__.py)<br>[`dijkstra.py`](../planner/algorithms/dijkstra.py) · [`astar.py`](../planner/algorithms/astar.py) · [`dstar_lite.py`](../planner/algorithms/dstar_lite.py) | `ALGORITHMS`, `make_planner`, `best_first`, `DijkstraPlanner`, `AStarPlanner`, `DStarLitePlanner` | 统一 `plan()` / `replan(changed_edges, start, arrived_from)` 契约；三算法共享同一图与时间代价 | `#2`, `#3`, `#5` |
| 可选大图加速 | [`corridor_alt.py`](../planner/algorithms/corridor_alt.py) · [`adaptive.py`](../planner/algorithms/adaptive.py) | `CorridorAltPlanner`, `adaptive_planner` | 走廊收缩与 ALT 地标；`auto` 按地图结构选择 A\* 或 Corridor-ALT。默认仍为 A\* | `#2`, `#3`, `#5` |
| 障碍决策引擎 | [`planner/decision.py`](../planner/decision.py) | `Decision`, `decide`, `CONTINUE`, `WAIT`, `DETOUR`, `SAFE_HOLD` | 评估单/多障碍封堵下的等待 ETA 与绕行 ETA，计算临界清障时间 $T_{\text{clear}}^*$ 并输出双语解释 | `#7` |
| 命令行入口 | [`planner/cli.py`](../planner/cli.py) | `build_parser`, `main`（`python -m planner.cli`） | 支持任意起终点、初始朝向、多障碍注入、五种算法选项（三种基线、`corridor_alt`、`auto`）、中英文本与严格 JSON 输出（退出码 `0`/`1`/`2`） | `#2`, `#6`, `#7` |
| 软件耦合流程（仅仿真） | [`planner/coupled_pipeline.py`](../planner/coupled_pipeline.py) | `CoupledPipeline` | 耦合编队、平衡、定位不确定度、护栏与等待/绕行；未接入 CLI、本地接口与网页 | `#3`, `#7` |
| 独立软件模块 | [`planner/hil_protocol.py`](../planner/hil_protocol.py) · [`planner/geometry_envelope.py`](../planner/geometry_envelope.py) | `WatchdogSafetySupervisor`, `corner_width_m`, `corner_speed_limit_mps` | 软件协议层与故障注入测试（未连接真实硬件）；扫掠与抗倾覆包络（占位参数，限速须与打滑限速取较小值）。两者均未接入规划器 | `#6`, `#8` |
| 合成配置与场景库 | [`configs/maps/sample_fab.json`](../configs/maps/sample_fab.json)<br>[`configs/robot_classes/micron_placeholder.json`](../configs/robot_classes/micron_placeholder.json)<br>[`configs/scenarios/rejected_shortest.json`](../configs/scenarios/rejected_shortest.json)<br>[`configs/scenarios/wait_vs_detour.json`](../configs/scenarios/wait_vs_detour.json) | 21 节点 / 32 边合成厂区图、5 组占位/示例车型、5 个最短路拒收用例、3 个等待/绕行用例 | 2/18 官方题包发布前的可复现测试基线（所有 Micron 占位参数均显式标记） | `#2`, `#6`, `#7`, `#8` |
| 基准与实测结果 | [`benchmarks/run_all.py`](../benchmarks/run_all.py)<br>[`benchmarks/results/latest.md`](../benchmarks/results/latest.md) · [`.csv`](../benchmarks/results/latest.csv) · [`.json`](../benchmarks/results/latest.json) | `scenario_rows`, `random_suite`, `grid_map(30, seed)` | 隔离计时并输出场景 + 随机查询（21 节点图 & 900 节点网格）P50/P100 实测报告 | `#3`, `#5` |
| 自动化测试套件 | [`tests/test_map_loader.py`](../tests/test_map_loader.py) · [`test_constraints.py`](../tests/test_constraints.py) · [`test_algorithms.py`](../tests/test_algorithms.py) · [`test_decision.py`](../tests/test_decision.py) · [`test_cli.py`](../tests/test_cli.py) | 全套 288 项标准库 `unittest` 用例（左列为核心部分） | 覆盖全节点对穷举 Oracle 一致性、D\* Lite 随机变更序列、约束边界、决策公式及 CLI 退出码 | `#2`, `#3`, `#6`, `#7`, `#8` |
| 离线 2D 交互演示 | [`simulation/index.html`](../simulation/index.html) | 零依赖单文件 HTML5 Canvas + JS | 3 类占位车型 + Yuki 扩展车型、3 组评委预设、任意起终点点击、动态障碍与清障时间交互 | `#4` |

---

## 4. 关键数据结构与接口契约 | Core Data Schemas & Interface Contracts

所有接口字段均严格对齐 [`planner/models.py`](../planner/models.py)、[`planner/map_loader.py`](../planner/map_loader.py)、[`planner/decision.py`](../planner/decision.py) 与 [`planner/cli.py`](../planner/cli.py) 的真实定义。

### 4.1 地图配置 Schema（`FabMap`，`schema_version: 1`）

| 顶层字段 | 必需 | 嵌套字段与约束 | 说明 |
|---|---|---|---|
| `schema_version` | 是 | 固定整数 `1` | Schema 版本号，不匹配抛出 `ConfigError` |
| `name` | 否 | 字符串（默认文件名） | 地图标识名（如 `sample_fab`） |
| `nodes` | 是 | 非空列表：`id`（唯一非空字符串）、`x`、`y`（有限浮点数）、`safe_hold`（布尔，默认 `true`）、`label`（可选字符串） | 路口/工位节点；`safe_hold=false` 表示不允许原地等待停靠（如 `M2`、`M3` 窄巷口） |
| `edges` | 是 | 非空列表：`from`、`to`（已定义节点，禁止自环和重复无向边）、`length_m`（`> 0` 且 `>= 欧氏距离 - 1e-3`）、`aisle_width_m`（`> 0`）、`speed_limit_mps`（`> 0`）、`keep_out`（布尔，默认 `false`）、`status`（`"open"` 或 `"blocked"`，默认 `"open"`）、`kind`（可选分类） | 双向通道段；边耗时按 $t(e) = L_e / \min(v_{\text{robot,max}}, v_{\text{limit}}(e))$ 计算 |
| `keep_out_zones` | 否 | 列表：`id`（非空字符串）、`polygon`（至少 3 个 `[x, y]` 顶点）、`label`（可选） | 禁行多边形，同时用于直行通道包络与路口转角扫掠圆碰撞检测 |

### 4.2 车型配置 Schema（`Robot`，`schema_version: 1`）

| 字段 | 类型与约束 | 说明与衍生计算 |
|---|---|---|
| `id` / `name` | 非空字符串 / 字符串 | 车型唯一键（如 `class_a`, `class_b`, `class_c`, `yuki_1x1`, `yuki_1x2`）与显示名称 |
| `width_m` / `length_m` | 有限数 `> 0` | 车体/载台物理宽度 $W$ 与长度 $L$（m） |
| `clearance_m` | 有限数 `>= 0` | 单侧安全净距 $c_{\text{safe}}$（m）；直行所需净宽 `required_width_m` $= W + 2c_{\text{safe}}$ |
| `max_speed_mps` | 有限数 `> 0` | 车型最高速度 $v_{\max}$（m/s），用于边耗时上限截断及 A\*/D\* Lite 启发式下界 |
| `turn_diameter_m` | 有限数 `>= 0`（默认 `0.0`） | 声明转弯扫掠直径；实际采用 `swept_diameter_m` $= \max(\sqrt{(W+2c)^2 + (L+2c)^2},\, \text{turn\_diameter\_m})$ |
| `source` | 字符串（可选） | 来源审计字段（当前占位车型标记为 `placeholder_until_2027_02_18_briefing`） |

### 4.3 规划查询输入、路径结果与拒收诊断契约

- **算法统一接口**（[`planner/algorithms/__init__.py`](../planner/algorithms/__init__.py)）：
  - 构造：`make_planner(name, graph, start, goal, arrived_from=None)`，其中 `name in {"dijkstra", "astar", "dstar_lite"}`。
  - 首次规划：`planner.plan() -> PlanResult`。
  - 动态重规划：`planner.replan(changed_edges, start=None, arrived_from=None) -> PlanResult`。
- **`PlanResult` 输出字段**：`algorithm`、`start`、`goal`、`path`（节点元组，无解时为空元组 `()`）、`distance_m`（无解为 `inf`）、`travel_time_s`（无解为 `inf`）、`expanded`（本次求解展开状态数）、`solve_ms`（纯求解毫秒耗时）及属性 `feasible`。
- **`ShortestPathReport` 与 `Violation` 输出字段**：
  - `ShortestPathReport(path, distance_m, violations)`，属性 `rejected = bool(violations)`。
  - `Violation(code, location, message, message_zh, required_m, available_m)`，错误码固定枚举为：
    - `INSUFFICIENT_AISLE_WIDTH`（位置格式 `"U-V"`）
    - `KEEP_OUT_ZONE`（位置格式 `"U-V"` 或 `"U>V>W"`）
    - `SWEPT_TURN_VIOLATION`（位置格式 `"U>V>W"`）
    - `EDGE_BLOCKED`（位置格式 `"U-V"`）

### 4.4 障碍事件与决策输出契约（`Blockage` & `Decision`）

- **障碍事件输入**：`Blockage(u, v, clearing_time_s)`，其中 `clearing_time_s` 为非负浮点数，或 `None` 表示清障时间未知/永久封堵（决策内部记为 `math.inf`）。
- **`Decision` 输出字段**（[`planner/decision.py`](../planner/decision.py)）：
  - `action`：`"CONTINUE"` | `"WAIT"` | `"DETOUR"` | `"SAFE_HOLD"`
  - `original`（封堵前原最优 `PlanResult`）、`route`（决策采纳的后续 `PlanResult`，`SAFE_HOLD` 时为 `None`）、`detour`（绕行重规划 `PlanResult`）
  - `eta_s`、`t_direct_remaining_s`、`t_clear_s`、`t_wait_s`、`t_detour_s`、`critical_clearing_time_s`（$T_{\text{clear}}^*$，无可行绕行时为 `None`）
  - `hold_node`（等待或安全停靠节点 ID）、`explanation`（英文解释）、`explanation_zh`（中文解释）
- **CLI JSON 序列化与退出码契约**（[`planner/cli.py`](../planner/cli.py)）：
  - `--json` 模式下通过 `to_json()` 将所有非有限浮点（`inf`）严格转为 `null`（`allow_nan=False`），保证任何下游脚本或前端均能标准解析。
  - 进程退出码：`0` = 找到可行路线或决策为 `CONTINUE`/`WAIT`/`DETOUR`；`1` = 无可行路径或 `SAFE_HOLD`；`2` = 参数/配置文件/未知节点等输入非法（输出结构化错误至 `stderr`，不打印未捕获 traceback）。

---

## 5. 首次规划与动态重规划时序图 | Sequence Diagrams

### 5.1 首次规划与几何最短路拒因诊断时序

```mermaid
sequenceDiagram
    actor User as Judge / CLI Caller
    participant CLI as planner.cli
    participant Loader as map_loader
    participant Graph as PlanningGraph
    participant Solver as AStar / Dijkstra / DStarLite
    participant Exp as explain_shortest()

    User->>CLI: --map, --robot, --start, --goal, [--arrived-from], [--algo]
    CLI->>Loader: load_map() + load_robots()
    Loader-->>CLI: FabMap, Robot (校验 schema 与几何边长)
    CLI->>Graph: PlanningGraph(fab_map, robot)
    Note over Graph: 一次性静态检查所有边与路口转角<br/>构建入边朝向状态图 succ/pred 与 time[]
    CLI->>Solver: make_planner(algo, graph, start, goal, arrived_from).plan()
    Note over Solver: perf_counter_ns() 开始计时<br/>仅统计搜索与路径提取
    Solver-->>CLI: PlanResult(path, distance_m, travel_time_s, expanded, solve_ms)
    CLI->>Exp: explain_shortest(fab_map, robot, start, goal, arrived_from, blocked)
    Exp-->>CLI: ShortestPathReport(geometric_path, violations[])
    CLI-->>User: 输出可行路线、纯求解耗时与几何最短路校验结论
```

### 5.2 突发障碍注入与 Wait-vs-Detour 动态重规划时序

```mermaid
sequenceDiagram
    actor Event as Obstacle Event / Judge
    participant Dec as decision.decide()
    participant Graph as PlanningGraph
    participant Solver as Planner Instance (A* / Dijkstra / D* Lite)

    Event->>Dec: decide(graph, start, goal, blockages[], arrived_from, algo)
    Dec->>Solver: plan() 获取封堵前基准路线 original
    Solver-->>Dec: original (PlanResult)
    alt 封堵不在 original 路线上
        Dec-->>Event: Decision(CONTINUE, route=original)
    else 封堵命中 original 路线
        Dec->>Graph: 临时将全部封堵边置 time[i] = inf
        Dec->>Solver: replan(clearing_edges) 求解全避让绕行路线 detour
        Note over Solver: A*/Dijkstra 全量重算;<br/>D* Lite 沿 pred[] 局部增量修复
        Solver-->>Dec: detour (PlanResult, T_detour)
        loop 按已知清障时间 t 升序尝试等待方案
            Dec->>Graph: 恢复该时刻已清障边的原耗时 mapped[i]
            Dec->>Solver: replan(cleared_edges)
            Solver-->>Dec: option (记录最优等待总耗时 T_wait = t + T_direct)
        end
        Dec->>Graph: finally 恢复原始 graph.time[]（无副作用）
        Note over Dec: 判定: can_hold 且 T_wait <= T_detour -> WAIT<br/>否则若 detour.feasible -> DETOUR<br/>否则 -> SAFE_HOLD（寻找最近 safe_hold 节点）
        Dec-->>Event: Decision(action, eta_s, T_clear*, route, explanation)
    end
```

---

## 6. 面向 2027-02-18 Micron Briefing 的官方地图适配器扩展点 | Post-Briefing Official Adapter Extension Point

为保证 **2027-02-18 Micron Challenge Briefing** 发布官方厂区地图、3 类正式车型规格和附加约束后能够在一周内零破坏接入（WBS `B4` / `A6`），系统在入口层预留了**非侵入式 Adapter 扩展边界**：

```mermaid
flowchart LR
    subgraph EXT["Official Micron Pack (Post-2027-02-18)"]
        OF1["Official Map File<br/>(Grid CSV / PNG / JSON / YAML / CAD)"]
        OF2["Official 3 Robot Profiles<br/>(Class A / B / C 正式规格)"]
        OF3["Official Scenario / Rules<br/>(单向巷道 / 最小转弯半径等)"]
    end

    subgraph ADP["Non-Invasive Adapter Layer (WBS B4)"]
        AD["planner/adapters/micron_adapter.py (Planned)<br/>无损转换为内部标准 FabMap / Robot 对象"]
    end

    subgraph CORE["Frozen Core Engine (Unchanged Contract)"]
        CV2["ConstraintValidator<br/>(扩展可选规则插件位)"]
        PG2["PlanningGraph"]
        SLV["Dijkstra / A* / D* Lite + decide()"]
    end

    OF1 --> AD
    OF2 --> AD
    OF3 --> AD
    AD --> CV2
    CV2 --> PG2
    PG2 --> SLV
```

具体扩展原则如下：

1. **格式转换完全隔离在 Adapter 层**：无论官方地图是离散占用栅格（CSV / PNG）、拓扑图（JSON / YAML）还是坐标清单，均由新增的 `planner/adapters/` 转换为现有 [`parse_map()`](../planner/map_loader.py) 或直接构造 `FabMap` / `Robot` 实例，**无需修改三大搜索算法核心代码**。
2. **规则增量向 `ConstraintValidator` 与 `PlanningGraph` 集中**：
   - 若官方规定**单向巷道（One-way Aisles）**：只需在 `Edge` 增加 `directed: bool` 字段并在 `PlanningGraph.__init__` 仅生成单向状态 `(u -> v)`，下游三算法天然基于有向邻接表 `succ` / `pred` 运行，零逻辑破坏。
   - 若官方规定**最小转弯半径 / 离散朝向代价**：可直接在 `ConstraintValidator.check_turn()` 补充半径/曲率判据，或按 WBS `A5` 在 `PlanningGraph` 之上引入带转弯时间惩罚的边权模型。
   - 若官方下发**动态区域障碍（多边形临时封堵）**：可在适配器中将受影响边映射为 `Blockage` 列表，直接复用现有 `decide()` 与多障碍等待排序机制。
3. **CLI 与 Web 前端同源统一（WBS `C3`）**：轻量本地服务（[`planner/server.py`](../planner/server.py)，纯 Python 标准库 `http.server`）直接调用 `PlanningGraph`、`explain_shortest()` 与 `decide()`，其中 `decision` 与 `geometric_shortest` 沿用 CLI `--json` 的字段。接入官方地图时，需同时更新网页内置地图与 `web_demo.json`，[`tests/test_web_bridge.py`](../tests/test_web_bridge.py) 会检查两者一致。
