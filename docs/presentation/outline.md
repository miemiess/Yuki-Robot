# Yuki NAISC 2027 决赛英文 Pitch Deck 逐页骨架 | Finals Presentation Outline

> **对应官方交付物**：Deliverable `#1`（Architecture & Dataflow Presentation，并串联 `#2`–`#8` 全部评审证据）· **WBS 编号**：`D1`<br>
> **演示语言**：英文主讲与英文幻灯片（本骨架提供每页英文 Slide Title + 中文要点说明，便于队内协同与 2/18 Briefing 后快速定稿）<br>
> **基准时长编排**：按常见 **10 分钟展示（含 Live Demo）+ 5 分钟评委 Q&A** 编排，文末附 **7 分钟压缩版** 与 **12 分钟扩展版** 弹性调整方案（2/18 Briefing 确认官方时长后按需套用）<br>
> **数据时效声明**：本骨架当前引用的所有地图、3 类车型与实测耗时均来自仓库 Phase 1 v0.1 合成基线（[`benchmarks/results/latest.md`](../../benchmarks/results/latest.md)），**2027-02-18 Micron Briefing 后须统一替换为官方题包正式实测数据（WBS `B5` / `D5`）**

---

## 1. 演示总览与时间分配 | Presentation Timing Overview

| 模块阶段 | 涵盖页码 | 标准版（10 min） | 7 min 压缩版 | 12 min 扩展版 | 重点命中的官方评分项 |
|---|---|---:|---:|---:|---|
| 开场与问题定义 | Slide 1–2 | 1.0 min | 0.8 min | 1.2 min | Presentation & Visualisation |
| 架构与端到端数据流 | Slide 3 | 1.0 min | 0.8 min | 1.2 min | Algorithmic Soundness / Deliverable `#1` |
| 空间约束与最短路被拒案例 | Slide 4 | 1.2 min | 0.9 min | 1.5 min | Algorithmic Novelty & Soundness / Deliverable `#6` |
| 多算法对比与实测计算速度 | Slide 5 | 1.3 min | 1.0 min | 1.6 min | Live Calculation Speed / Deliverables `#3`, `#5` |
| 动态障碍 Wait-vs-Detour 分析 | Slide 6 | 1.0 min | 0.8 min | 1.3 min | Algorithmic Novelty & Soundness / Deliverable `#7` |
| **现场 Live Demo（核心高潮）** | Slide 7 | **2.8 min** | **1.8 min** | **3.2 min** | **全部三项评分标准** / Deliverables `#2`, `#4`, `#5` |
| 系统能力、局限与合规声明 | Slide 8 | 0.7 min | 0.4 min | 0.8 min | Soundness & Compliance / Deliverable `#8` |
| 可选模块化底盘与 3D 亮点加演 | Slide 9 | 0.6 min | 0.3 min | 0.8 min | Presentation & Visualisation（加分项） |
| 总结与评委 Q&A 过渡 | Slide 10 | 0.4 min | 0.2 min | 0.4 min | 全部三项标准 |
| **合计（不含 Q&A）** | **10 Slides** | **10.0 min** | **7.0 min** | **12.0 min** | — |
| 评委 Q&A 环节 | 备选 Q&A 卡 | 5.0 min | 3.0–5.0 min | 5.0 min | 技术追问与现场随机点选响应 |

---

## 2. 逐页幻灯片骨架 | Slide-by-Slide Blueprint

### Slide 1 · `Yuki: Spatially Aware Real-Time AMR Path Planning for Fab-Like Facilities`
- **分配时间**：`0:00 – 0:30`（30 s）
- **对应交付物**：`#1`（封面与总览）
- **中文核心要点**：
  - 点明赛道：NAISC 2027 Local Track 03 — Micron Technology，参赛队伍 `Yuki`（`LUCA` · `ZOEY` · `YUCHEN` · `AIKO`）。
  - 一句话核心价值：面向晶圆厂多车型 AMR 的**空间可解释、实时重规划、零外部依赖**独立规划与可视化系统。
  - 右侧放 3 枚“硬指标速览徽章”（v0.1 合成基线，2/18 后换官方数据）：**3 类车型统一约束引擎** · **A\* 900 节点图 P50 `0.406 ms` 首算 / `0.130 ms` 重算** · **纯离线零依赖运行**。
- **建议视觉元素 / 图表来源**：[`simulation/index.html`](../../simulation/index.html) 高清界面截图（展示双路线对比与禁行区高亮）+ 极简指标卡片。

### Slide 2 · `Why Geometric Shortest Paths Fail in Semiconductor Fabs`
- **分配时间**：`0:30 – 1:00`（30 s）
- **对应交付物**：`#6`、`#7`（问题定义与痛点引入）
- **中文核心要点**：
  - 晶圆厂 AMR 路径规划与普通导航的 3 大差异：
    1. **多车型异构包络**：同一条捷径小车可过、宽车被净宽或 90° 转角扫掠直接卡死；
    2. **刚性禁行区与安全净距**：工艺机台缓冲带不可侵入，单凭中心线碰撞检测会漏检车体扫掠越界；
    3. **突发封堵并非一律绕行**：短时拥堵盲目绕行低速旁路反而比原地等待到达更晚，亟需量化 ETA 决策。
  - 明确我们的工程原则：**Standalone-First（普通笔记本离线运行，不依赖硬件与网络）** + 严格隔离纯求解耗时。
- **建议视觉元素 / 图表来源**：左/右对比示意图（几何最短路撞窄巷/禁行区 vs Yuki 空间可行路线），素材取自 [`spatial-constraints-analysis.md`](../reports/spatial-constraints-analysis.md)。

### Slide 3 · `End-to-End System Architecture & Dataflow`
- **分配时间**：`1:00 – 2:00`（60 s）
- **对应交付物**：`#1`（架构与端到端数据流核心页）
- **中文核心要点**：
  - 顺着数据流讲清 5 个模块：`Map & Robot Ingestion (map_loader.py)` → `Heading-Aware Spatial Constraint Graph (constraints.py + graph.py)` → `Multi-Algorithm Solver (Dijkstra / A* / D* Lite)` → `Wait-vs-Detour ETA Engine (decision.py)` → `Isolated Profiler + Offline 2D Visualiser`。
  - 突出两大架构亮点：
    1. **入边朝向状态图 `(u -> v)`**：静态边与转角扫掠约束在建图期一次性剪枝，在线搜索只需遍历合法转移；
    2. **非侵入式 Adapter 层**：2/18 后官方地图与 3 类正式规格通过独立转换层接入，不改核心求解器。
- **建议视觉元素 / 图表来源**：直接由 [`docs/architecture-and-dataflow.md`](../architecture-and-dataflow.md) 第 2 节 Mermaid 架构图精修导出的矢量流程图，标注各环节对应的真实模块文件。

### Slide 4 · `Multi-Class Spatial Constraints & "Shortest Path Rejected" Cases`
- **分配时间**：`2:00 – 3:12`（72 s）
- **对应交付物**：`#2`、`#6`（3 类车型建模与最短路拒收实测案例）
- **中文核心要点**：
  - 展示 3 条核心约束公式：巷道有效通宽 $W_{\text{aisle}} \ge W + 2c_{\text{safe}}$、多边形禁行区距离检查、以及转角扫掠公式 $W_{\text{swept}}(\theta)$（90° 转角为 $D_{\text{turn}} = \sqrt{(W+2c)^2 + (L+2c)^2}$）。
  - 展示 3 类占位车型参数简表（**显著标注：2/18 前合成占位，赛前替换官方规格**），并聚焦展示两个经典“几何最短路被拒”实测对比：
    - **Case A（窄巷宽度拒收，`S3 → G2`）**：`class_b`（需 `1.20 m`）直接走 `40.00 m` 捷径；`class_c`（需 `1.80 m`）在 `1.35 m` 的 `M2-M3` 被拒（`INSUFFICIENT_AISLE_WIDTH`），改走 `56.00 m`（`70.00 s`）安全绕路。
    - **Case B（直行可进但转角扫掠拒收，`S1 → G3`）**：`class_c` 可直行通过 `2.40 m` 通道，但 90° 转角 `A2>A3>G3` 扫掠达 `2.84 m > 2.40 m` 被拒（`SWEPT_TURN_VIOLATION`），规划器从北侧 `N3→M3→G3` 直线驶入，总长 `54.00 m`（`67.50 s`），避免转弯剐蹭。
    - 补充提及禁行区斜穿拒收（`S2 → G2`，`N3-M4` 触发 `KEEP_OUT_ZONE`）。
- **建议视觉元素 / 图表来源**：左右双案例路线叠加图（红虚线 = 被拒几何最短路 + 冲突数值气泡；绿实线 = 采纳可行路线），数据全部核自 [`spatial-constraints-analysis.md`](../reports/spatial-constraints-analysis.md) 与 [`rejected_shortest.json`](../../configs/scenarios/rejected_shortest.json)。

### Slide 5 · `Algorithm Selection & Measured Compute Speed (Typical & Worst-Case)`
- **分配时间**：`3:12 – 4:30`（78 s）
- **对应交付物**：`#3`、`#5`（多算法横向对比与纯求解耗时实测）
- **中文核心要点**：
  - 公平对比声明：Dijkstra、Time-Weighted A\*（可采纳启发式 $h(n) = d(n,g)/v_{\max}$）、D\* Lite 全部运行在同一 `PlanningGraph` 与同一旅行时间代价下，测试脚本在每次运行中自动校验三者输出最优解完全一致。
  - **展示真实 v0.1 实测基准**（Intel Core i9-14900HX, Windows 11, CPython 3.14.7，`N=100` 随机查询 + 单次实时封堵，`seed=2027`）：
    - `sample_fab`（21 节点 / 32 边）：A\* 首算 P50 `0.011 ms` / P100 `0.080 ms`，重算 P50 `0.016 ms` / P100 `0.055 ms`；
    - `synthetic_grid_30x30`（900 节点 / 1740 边）：A\* 首算 P50 `0.406 ms` / P100 `4.710 ms`，重算 P50 `0.130 ms` / P100 `4.481 ms`（较 Dijkstra 首算 `1.142 ms` 提速 **2.8×**，重算 `0.426 ms` 提速 **3.3×**）；
    - **关键工程洞察（体现严谨性）**：在 900 节点网格重规划中，D\* Lite 的展开状态数确实最低（P50 **42** vs A\* **86** vs Dijkstra **502**），但在纯 Python 下因优先队列键值刷新、`rhs` 字典维护与惰性删堆开销，其墙钟耗时（P50 `0.289 ms`）仍高于 A\*（`0.130 ms`）。因此 v0.1 默认选用 **A\***，并保留 D\* Lite 待 2/18 官方更大规模地图实测后再做决赛定型（WBS `A7`）。
  - 明确计时隔离口径：纯 `perf_counter_ns()` 求解计时不含建图预计算（`3.233 ms` / `38.888 ms` 每图每车型一次）与画面渲染。
- **建议视觉元素 / 图表来源**：双柱状图（左：900 节点图三算法 Initial / Replan P50 耗时对比；右：900 节点图重规划展开状态数对比），数据源 [`benchmarks/results/latest.csv`](../../benchmarks/results/latest.csv) 与 [`latest.md`](../../benchmarks/results/latest.md)。

### Slide 6 · `Dynamic Obstacle Handling: ETA-Based Wait vs. Detour`
- **分配时间**：`4:30 – 5:30`（60 s）
- **对应交付物**：`#7`（障碍处理决策与清障时间敏感性分析）
- **中文核心要点**：
  - 给出简洁决策模型：$T_{\text{wait}} = T_{\text{direct\_remaining}} + T_{\text{clear}}$，$T_{\text{detour}} = T_{\text{replan\_alternate}}$，临界清障时间 $T_{\text{clear}}^* = T_{\text{detour}} - T_{\text{direct\_remaining}}$；当且仅当当前节点允许安全停靠（`safe_hold=true`）且 $T_{\text{clear}} \le T_{\text{clear}}^*$ 时选择 `WAIT`，否则选择 `DETOUR`；全通道封堵且清障时间未知时触发 `SAFE_HOLD` 并上报最近安全停靠点。
  - 展示 `sample_fab` 实测案例（`class_b`，`A2 → G1`，封堵主干道 `A2-A3`，$T_{\text{direct}} = 20.00\text{ s}$，$T_{\text{detour}} = 40.00\text{ s}$，$T_{\text{clear}}^* = 20.00\text{ s}$）：
    - 短堵 `8 s` → **`WAIT`**（ETA `28.00 s` < 绕行 `40.00 s`）；
    - 长堵 `45 s` → **`DETOUR`**（经低速服务旁路 `A2→P1→P2→A3→A4→G1`，ETA `40.00 s` < 等待 `65.00 s`）；
    - 全封堵未知清障 → **`SAFE_HOLD`**（停靠 `A2` 并安全上报）。
  - 强调假设透明度：$T_{\text{clear}}$ 作为显式场景输入，并展示了从 `0 s` 到 `60 s` 及 `unknown` 的完整敏感性切换区间，以及不同车型（如 `class_c` 临界阈值高达 `65.00 s`）对绕行意愿的显著影响。
- **建议视觉元素 / 图表来源**：ETA vs $T_{\text{clear}}$ 折线交叉图（清楚标出 $T_{\text{clear}}^* = 20.00\text{ s}$ 交叉反转点）+ 三场景对比小表，数据源 [`obstacle-decision-analysis.md`](../reports/obstacle-decision-analysis.md)。

### Slide 7 · `Live Interactive Demo: Arbitrary Queries, Obstacles & Real-Time Timing`
- **分配时间**：`5:30 – 8:18`（2 min 48 s，切换至真实运行界面）
- **对应交付物**：`#2`、`#4`、`#5`、`#6`、`#7`
- **中文现场操作脚本（严格编排节奏，避免冷场）**：
  1. **Step 1（30 s）— 离线冷启动与 3 类车型约束对比**：展示本地离线浏览器界面 [`simulation/index.html`](../../simulation/index.html)（以及终端 CLI 备查窗口），一键演示窄巷道与紧转角拒收，直观指出虚线被拒最短路与精确数值气泡。
  2. **Step 2（45 s）— 邀请评委现场指定任意起终点**：当场按评委口头要求点击任意合法 `(start, goal)` 并切换 `Class A / B / C`，当场朗读并指认界面显示的纯求解耗时（ms）。
  3. **Step 3（55 s）— 现场突发障碍注入与清障时间滑块反转**：在规划好的主干道点击封堵，拖动清障时间滑块跨过临界值 $T_{\text{clear}}^*$，实时展示决策在 `WAIT` 与 `DETOUR` 间平滑切换，同时切换对比 `Dijkstra / A* / D* Lite` 展开节点数与重算耗时。
  4. **Step 4（38 s）— CLI 实测核验（可选快速切窗）**：运行一条预设命令行（如 `python -m planner.cli --robot class_b --start A2 --goal G1 --arrived-from A1 --block-edge A2-A3 --clearing-time 45`）证明前端与纯 Python 核心逻辑可复现、无硬编码脚本欺骗。
- **建议视觉元素 / 图表来源**：全屏 Live Demo；幻灯片背景保留极简“Live Demo Guide”提示卡（含高清录屏作为设备故障秒切兜底，对应 WBS `C6`）。

### Slide 8 · `System Capabilities, Tools, Data Sources & Known Limitations`
- **分配时间**：`8:18 – 9:00`（42 s）
- **对应交付物**：`#8`（能力、约束、工具、数据源、局限与 OSI 合规）
- **中文核心要点**：
  - **零第三方限制的纯轻量工具链**：核心求解器与 53 项单元测试仅依赖 Python 3.11+ 标准库，前端为原生 HTML5 Canvas + JS，完全满足 NAISC OSI 无商用限制合规要求（根目录正式 `LICENSE` 与合规审计文档按 WBS `E2` 落盘）。
  - **数据透明与边界清晰**：明确区分合成占位参数与 2/18 后官方题包；所有规划算法、约束引擎与基准均为 NAISC 2027 原创增量。
  - **诚实列出 4 项已知局限及缓解方案**：单车视角不含多车 MAPF（待 2/18 确认是否扩展）、$T_{\text{clear}}$ 为显式输入参数（后续可结合概率期望 ETA 扩展）、当前起终点绑定拓扑节点（可按需加最近边投影）、D\* Lite 纯 Python 常数开销高于 A\*（大规模图可通过紧凑结构或 Cython/C++ 扩展优化）。
- **建议视觉元素 / 图表来源**：4 象限精简卡片（Capabilities / Zero-Dependency Stack / Data Provenance / Limitations & Roadmap），数据源 [`system-overview-and-limitations.md`](../reports/system-overview-and-limitations.md)。

### Slide 9 · `Optional Showcase: Modular AMR Chassis & 1x2 Cooperative Transport Extension`
- **分配时间**：`9:00 – 9:36`（36 s）
- **对应交付物**：展示加分项（WBS `F1`–`F4`，不阻塞主线）
- **中文核心要点**：
  - 展示同一套空间约束规划器如何无缝扩展到模块化双轮足搬运概念：小件采用 `1×1` 单车（`0.70 m × 0.65 m`）走窄巷，大件采用 `1×2` 双车协同载台（`1.90 m × 1.65 m`，扫掠直径 `3.081 m`）自动规避窄巷与紧转角。
  - **三档现场加演降级预案（严格按 2027-05-09 Go/No-Go 门控执行）**：
    - **Tier 1（实机验收全通过且场地允许）**：现场短时低速实体演示 + 急停安全联锁；
    - **Tier 2（仅仿真通过或场地限制）**：播放 RViz2 + 可选模块化底盘实拍/仿真联调短片；
    - **Tier 3（纯软件最稳妥兜底）**：直接用离线 3D CAD 查看器（[`Solo-R41-DD.html`](../../hardware/cad/solo-r41-dd/Solo-R41-DD.html)）与网页内置 `1×1 / 1×2` 动画完成收尾，确保零风险不冷场。
- **建议视觉元素 / 图表来源**：[`overall.png`](../../hardware/cad/solo-r41-dd/view/overall.png) 装配渲染图 + `1×1` vs `1×2` 路径对比截图。

### Slide 10 · `Summary & Judge Q&A`
- **分配时间**：`9:36 – 10:00`（24 s）
- **对应交付物**：总结收束与 Q&A 引导
- **中文核心要点**：
  - 3 条 Takeaway 精准呼应美光三大评审维度：
    1. **Sound & Explainable**：入边朝向状态图 + 精确转角扫掠与拒收解释 + 量化 ETA Wait-vs-Detour；
    2. **Fast & Verified**：纯求解毫秒级响应，三算法同图一致性 53 项测试全绿，计时严格隔离；
    3. **Ready & Extensible**：零外部依赖离线即跑，非侵入式适配器就绪迎接官方地图，支持向可选模块化底盘/ROS 2 平滑延展。
  - 屏幕底部保留“随时欢迎评委现场指定新起终点或注入新障碍”的互动邀请。
- **建议视觉元素 / 图表来源**：核心交付物 `#1`–`#8` 全绿勾选总览条 + 仓库二维码/离线演示快捷入口提示。

---

## 3. 时长弹性适配方案 | Duration Adaptation Guide

若 **2027-02-18 Micron Briefing** 公布不同于 10 分钟的正式演讲时长，按以下规则无损缩放，**核心原则是绝不删减 Live Demo、最短路拒收证据与实测耗时表**：

- **压缩至 7 分钟**：
  - 合并 Slide 1 与 Slide 2（开场 45 s 直入痛点）；
  - Slide 8 与 Slide 9 合并为 1 页（45 s 快速带过合规/局限与底盘加分图）；
  - Live Demo 保留“评委任意起终点 + 突发封堵 Wait/Detour 切换 + 测速读数”三连击（1 min 48 s），CLI 演示改作 Q&A 备查。
- **扩展至 12 分钟**：
  - Slide 5 增加 30 s 深入拆解 D\* Lite 在 900 节点图上“展开状态更少（42 vs 86）但纯 Python 常数开销更高”的实测剖析与优化路线；
  - Live Demo 增加 25 s 展示 `SAFE_HOLD` 全通道封堵与多障碍不同清障时间自动择优等待；
  - Slide 9 完整展示 `1×1` vs `1×2` 协同搬运可视化回放或 RViz2 录屏。

---

## 4. 高频评委 Q&A 预案表 | Anticipated Judge Q&A Playbook

| # | 评委高频英文追问 | 考察意图 | 核心回答要点（中英关键词对齐） | 数据 / 代码支撑 |
|---|---|---|---|---|
| **Q1** | *Why did you choose classic graph search (A\* / D\* Lite) instead of RL or deep learning?* | 考察算法严谨性与工业落地意识 | 晶圆厂 AMR 要求**确定性最优、硬约束零违规、毫秒级可解释输出与零重训即时换图**；启发式图搜索提供可证明的安全性与可复现耗时，而 RL 难以保证硬净宽/禁行区零违反。 | [`planner/constraints.py`](../../planner/constraints.py)、[`test_algorithms.py`](../../tests/test_algorithms.py) |
| **Q2** | *D\* Lite expanded fewer states than A\* on the 900-node grid, so why was A\* still faster in wall-clock time?* | 考察对实测数据的真实理解而非死背教科书 | 我们如实暴露了这一现象：在 900 节点图上 D\* Lite 重规划 P50 仅展开 **42** 状态（A\* 为 **86**），但纯 Python 中 D\* Lite 每状态需维护 `rhs`、双元组键值与惰性删堆字典，单状态常数开销更高（`0.289 ms` vs `0.130 ms`）。后续在更大官方地图或采用紧凑结构/原生扩展时，D\* Lite 优势会进一步放大。 | [`benchmarks/results/latest.md`](../../benchmarks/results/latest.md)、[`dstar_lite.py`](../../planner/algorithms/dstar_lite.py) |
| **Q3** | *What happens if the estimated clearing time $T_{\text{clear}}$ is inaccurate or unknown?* | 考察动态决策边界与鲁棒性 | 首先若 $T_{\text{clear}}$ 未知（`null`），决策器直接把等待 ETA 设为 $\infty$，优先 `DETOUR` 或在无绕路时触发 `SAFE_HOLD`；其次我们已给出临界阈值 $T_{\text{clear}}^*$ 与完整敏感性区间，决策层可扩展为基于期望 ETA / 风险保守上界的随机清障模型（WBS `A5`）。 | [`planner/decision.py`](../../planner/decision.py)、[`obstacle-decision-analysis.md`](../reports/obstacle-decision-analysis.md) |
| **Q4** | *How do you guarantee the reported solve time doesn't hide rendering or precomputation overhead?* | 考察测速口径透明度 | `benchmarks/run_all.py` 使用 `time.perf_counter_ns()` 严格包裹纯搜索与路径提取，与文件加载、渲染完全隔离；每图每车型一次的约束状态图构建耗时（`3.233 ms` / `38.888 ms`）亦单独透明列出，不藏匿成本。 | [`benchmarks/run_all.py`](../../benchmarks/run_all.py) |
| **Q5** | *How does your planner handle a 10× larger fab map or multi-robot traffic?* | 考察可扩展性与局限认知 | 单车图搜索受益于预剪枝整数索引与紧致启发式，A\* 900 节点图仅 `0.406 ms`；面对万级节点可叠加分层路网（Hierarchical A\*）与局部增量修复。多车冲突消解（MAPF，如 CBS / 时空 A\*）当前明确列为范围外局限，若 2/18 规则要求可在现有时间边图上扩展时间维状态。 | [`system-overview-and-limitations.md`](../reports/system-overview-and-limitations.md) |
| **Q6** | *Why does a straight-feasible corridor still get rejected at corners, and how did you avoid missing legal routes?* | 考察空间约束建模深度 | 矩形车体转弯时扫掠包络大于直行宽度（90° 时达对角线 $D_{\text{turn}}$）；我们采用**入边朝向状态图 `(u -> v)`**，因此规划器能拒绝 `A2>A3>G3` 紧转角，同时自动发现从北侧 `N3→M3→G3` 直线进入 `G3` 的合法路线，既安全又不漏解。 | [`planner/graph.py`](../../planner/graph.py)、[`spatial-constraints-analysis.md`](../reports/spatial-constraints-analysis.md) |
| **Q7** | *Are your Python planner and web visualiser currently using the exact same parameters?* | 考察诚实度与工程管理 | 坦诚说明：当前 v0.1 中 Python 核心与离线网页原型各自独立运行以便并行开发与无服务演示，两者在合成图与占位尺寸上存在差异；团队已立项 WBS `C3`（纯标准库本地 HTTP/JSON 桥接），在接入 2/18 官方地图前实现 100% 同源统一。 | [`README.md`](../../README.md)、[`system-overview-and-limitations.md`](../reports/system-overview-and-limitations.md) |
