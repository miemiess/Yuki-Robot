# Yuki NAISC 2027 决赛英文 Pitch Deck 逐页骨架 | Finals Presentation Outline

> **对应官方交付物**：Deliverable `#1`（Architecture & Dataflow Presentation，并串联 `#2`–`#8` 全部评审证据与三大核心差异化特色）· **WBS 编号**：`D1`<br>
> **演示语言**：英文主讲与英文幻灯片（本骨架提供每页英文 Slide Title + 中文要点说明，便于队内协同与 2/18 Briefing 后快速定稿）<br>
> **基准时长编排**：按常见 **10 分钟展示（含 Live Demo）+ 5 分钟评委 Q&A** 编排，文末附 **7 分钟压缩版** 与 **12 分钟扩展版** 弹性调整方案（2/18 Briefing 确认官方时长后按需套用）<br>
> **核心差异化支撑**：三大核心特色完整数学建模、正交架构证明与评委 Q&A 详见 [`docs/reports/signature-differentiators.md`](../reports/signature-differentiators.md)<br>
> **数据时效声明**：本骨架当前引用的所有地图、3 类车型与实测耗时均来自仓库 Phase 1 v0.1 合成基线（[`benchmarks/results/latest.md`](../../benchmarks/results/latest.md)），**2027-02-18 Micron Briefing 后须统一替换为官方题包正式实测数据（WBS `B5` / `D5`）**；三大特色与 Corridor-ALT 已实测并合入 `main`；数据来自合成地图与软件仿真，见 [`speed_ace.md`](../../benchmarks/results/speed_ace.md) 与 `python -m benchmarks.signature_metrics`。

---

## 1. 演示总览与时间分配 | Presentation Timing Overview

| 模块阶段 | 涵盖页码 | 标准版（10 min） | 7 min 压缩版 | 12 min 扩展版 | 重点命中的官方评分项 |
|---|---|---:|---:|---:|---|
| 开场、痛点与三大差异化护城河 | Slide 1–2 | 1.0 min | 0.8 min | 1.2 min | Presentation & Visualisation |
| 基线优先正交架构与端到端数据流 | Slide 3 | 1.0 min | 0.8 min | 1.2 min | Algorithmic Soundness / Deliverable `#1` |
| 空间约束、最短路被拒与编队扩展 | Slide 4 | 1.2 min | 0.9 min | 1.5 min | Algorithmic Novelty & Soundness / Deliverable `#6` |
| 算法对比、测速实测与托盘绝对平衡加权 | Slide 5 | 1.3 min | 1.0 min | 1.6 min | Live Calculation Speed & Novelty / Deliverables `#3`, `#5` |
| 动态障碍 Wait-vs-Detour 与扫描走廊护航 | Slide 6 | 1.0 min | 0.8 min | 1.3 min | Algorithmic Novelty & Soundness / Deliverable `#7` |
| **现场 Live Demo（先必测基线 → 再三大特色）** | Slide 7 | **2.8 min** | **1.8 min** | **3.2 min** | **全部三项评分标准** / Deliverables `#2`, `#4`, `#5` |
| 系统能力、局限与合规声明 | Slide 8 | 0.7 min | 0.4 min | 0.8 min | Soundness & Compliance / Deliverable `#8` |
| 模块化多车编队（`1×1/1×2/2×2`）与可选加演 | Slide 9 | 0.6 min | 0.3 min | 0.8 min | Presentation & Visualisation（差异化加分项） |
| 总结与评委 Q&A 过渡 | Slide 10 | 0.4 min | 0.2 min | 0.4 min | 全部三项标准 |
| **合计（不含 Q&A）** | **10 Slides** | **10.0 min** | **7.0 min** | **12.0 min** | — |
| 评委 Q&A 环节 | 备选 Q&A 卡 | 5.0 min | 3.0–5.0 min | 5.0 min | 技术追问与现场随机点选响应 |

---

## 2. 逐页幻灯片骨架 | Slide-by-Slide Blueprint

### Slide 1 · `Yuki: Spatially Aware, Balance-Weighted & Corridor-Guarded AMR Planning for Fabs`
- **分配时间**：`0:00 – 0:30`（30 s）
- **对应交付物**：`#1`（封面与总览）
- **中文核心要点**：
  - 点明赛道：NAISC 2027 Local Track 03 — Micron Technology，参赛队伍 `Yuki`（`LUCA` · `ZOEY` · `YUCHEN` · `AIKO`）。
  - 一句话核心价值：**100% 优先满足 Micron 官方 3 类固定车型必测基线**，并叠加三大晶圆厂级差异化护城河——**模块化多车联动（`1×1/1×2/2×2`）**、**算法加权「托盘绝对平衡」**、**扫描视距预期走廊硬护栏**。
  - 右侧放 3 枚“硬指标速览徽章”（v0.1 合成基线，2/18 后换官方数据）：**3 类官方车型统一约束引擎** · **A\* 900 节点图 P50 `0.406 ms` 首算 / `0.130 ms` 重算** · **纯离线零依赖 + 三大可插拔特色**。
- **建议视觉元素 / 图表来源**：[`simulation/index.html`](../../simulation/index.html) 高清界面截图（展示双路线对比、禁行区高亮与特色徽章）+ 极简指标卡片。

### Slide 2 · `Why Geometric Shortest Paths Fail in Semiconductor Fabs`
- **分配时间**：`0:30 – 1:00`（30 s）
- **对应交付物**：`#6`、`#7`（问题定义与痛点引入）
- **中文核心要点**：
  - 晶圆厂 AMR 路径规划与普通导航的 4 大现实痛点（自然引出主线 + 三大特色）：
    1. **多车型异构包络与多尺码载荷**：同一条捷径小车可过、宽车或联体载具被净宽/90° 转角扫掠直接卡死；
    2. **刚性禁行区与安全净距**：工艺机台缓冲带不可侵入，单凭中心线碰撞检测会漏检车体扫掠越界；
    3. **晶圆载具对微振与倾角极度敏感**：只追求最短时间的急弯、急刹会引起 FOUP 滑移，需要算法级托盘平衡权衡；
    4. **突发封堵与在线安全脱节**：短时拥堵盲目绕行反而更慢，且执行期需要前向扫描视距与预期走廊形成闭环硬护栏。
  - 明确我们的工程原则：**Baseline-First & Standalone-First**（普通笔记本离线运行，不依赖硬件与网络，严格隔离纯求解耗时）。
- **建议视觉元素 / 图表来源**：左/右对比示意图（几何最短路撞窄巷/急弯晃动 vs Yuki 空间可行且走廊护航路线），素材取自 [`spatial-constraints-analysis.md`](../reports/spatial-constraints-analysis.md) 与 [`signature-differentiators.md`](../reports/signature-differentiators.md)。

### Slide 3 · `Baseline-First Orthogonal Architecture & End-to-End Dataflow`
- **分配时间**：`1:00 – 2:00`（60 s）
- **对应交付物**：`#1`（架构与端到端数据流核心页）
- **中文核心要点**：
  - 顺着数据流讲清 5 个核心主线模块：`Map & Robot Ingestion (map_loader.py)` → `Heading-Aware Spatial Constraint Graph (constraints.py + graph.py)` → `Multi-Algorithm Solver (Dijkstra / A* / D* Lite)` → `Wait-vs-Detour ETA Engine (decision.py)` → `Isolated Profiler + Offline 2D Visualiser`。
  - **突出“基线优先、特色正交”的双层架构设计**：
    1. **主线 100% 零侵入**：官方 3 类固定车型（`Class A / B / C`）在 Speed Mode（$w_b = 0$）下直接运行纯求解内核，零额外耦合负担、零实时测速回退；
    2. **三大特色可插拔挂接**：模块化编队经同一 `Robot` Schema 注入、托盘平衡由独立规划器计算、走廊护栏在执行仿真中逐帧监测并限速或停车（Sprint 4 的 `coupled_pipeline.py` 已在软件仿真中实现路口静止时自动触发 `decide()`，未接入 CLI 与网页）；
    3. **非侵入式 Adapter 层**：2/18 后官方地图与 3 类正式规格通过独立转换层接入，不改核心求解器。
- **建议视觉元素 / 图表来源**：整合 [`docs/architecture-and-dataflow.md`](../architecture-and-dataflow.md) 第 2 节端到端架构图与 [`signature-differentiators.md`](../reports/signature-differentiators.md) 第 2 节“基线优先 × 可插拔三大特色”正交分层图。

### Slide 4 · `Multi-Class Spatial Constraints, Rejected Shortest Paths & Formation Generalization`
- **分配时间**：`2:00 – 3:12`（72 s）
- **对应交付物**：`#2`、`#6`（3 类车型建模、最短路拒收实测案例与特色一衔接）
- **中文核心要点**：
  - 展示 3 条核心约束公式：巷道有效通宽 $W_{\text{aisle}} \ge W + 2c_{\text{safe}}$、多边形禁行区距离检查、以及转角扫掠公式 $W_{\text{swept}}(\theta)$（90° 转角为 $D_{\text{turn}} = \sqrt{(W+2c)^2 + (L+2c)^2}$）。
  - 展示 Micron 3 类占位车型参数简表（**显著标注：2/18 前合成占位，赛前替换官方规格**），并聚焦两个经典“几何最短路被拒”实测对比：
    - **Case A（窄巷宽度拒收，`S3 → G2`）**：`class_b`（需 `1.20 m`）直接走 `40.00 m` 捷径；`class_c`（需 `1.80 m`）在 `1.35 m` 的 `M2-M3` 被拒（`INSUFFICIENT_AISLE_WIDTH`），改走 `56.00 m`（`70.00 s`）安全绕路。
    - **Case B（直行可进但转角扫掠拒收，`S1 → G3`）**：`class_c` 可直行通过 `2.40 m` 通道，但 90° 转角 `A2>A3>G3` 扫掠达 `2.843 m > 2.40 m` 被拒（`SWEPT_TURN_VIOLATION`），规划器经入边朝向状态图从北侧 `N3→M3→G3` 直线驶入，总长 `54.00 m`（`67.50 s`）。
    - 补充提及禁行区斜穿拒收（`S2 → G2`，`N3-M4` 触发 `KEEP_OUT_ZONE`）。
  - **自然衔接特色一（正交参数化泛化）**：同一套约束引擎零改动即可支撑模块化编队参数（如 `yuki_1x1` 需 `1.10 m` 走窄巷、`yuki_1x2` 需 `2.30 m` / 扫掠 `3.081 m` 自动绕行外环，`2×2` 矩阵先仿真验证转向约束），证明空间约束模型高度通用。
- **建议视觉元素 / 图表来源**：左右双案例路线叠加图（红虚线 = 被拒几何最短路 + 冲突数值气泡；绿实线 = 采纳可行路线）+ 右下角 `Class A/B/C` vs `1×1/1×2` 正交参数胶囊条，数据核自 [`spatial-constraints-analysis.md`](../reports/spatial-constraints-analysis.md) 与 [`rejected_shortest.json`](../../configs/scenarios/rejected_shortest.json)。

### Slide 5 · `Algorithm Selection, Measured Speed & "Absolute Tray Balance" Weighting`
- **分配时间**：`3:12 – 4:30`（78 s）
- **对应交付物**：`#3`、`#5`（多算法横向对比、纯求解耗时实测与特色二数学建模）
- **中文核心要点**：
  - **公平对比与真实 v0.1 测速基准**（Intel Core i9-14900HX, Windows 11, CPython 3.14.7，`N=100` 随机查询 + 单次实时封堵，`seed=2027`，纯 `perf_counter_ns()` 求解计时，不含建图 `3.233 ms` / `38.888 ms` 与渲染）：
    - `sample_fab`（21 节点 / 32 边）：A\* 首算 P50 `0.011 ms` / P100 `0.080 ms`，重算 P50 `0.016 ms` / P100 `0.055 ms`；
    - `synthetic_grid_30x30`（900 节点 / 1740 边）：A\* 首算 P50 `0.406 ms` / P100 `4.710 ms`，重算 P50 `0.130 ms` / P100 `4.481 ms`（较 Dijkstra 首算 `1.142 ms` 提速 **2.8×**，重算 `0.426 ms` 提速 **3.3×**）；
    - **严谨工程洞察**：900 节点图重规划中 D\* Lite 展开状态数最少（P50 **42** vs A\* **86** vs Dijkstra **502**），但纯 Python 下队列/字典常数开销使墙钟（`0.289 ms`）仍高于 A\*（`0.130 ms`）；故 v0.1 默认 **A\***，待 2/18 官方大图实测再定型（WBS `A7`）。
    - **Corridor-ALT A\***（可选算法）：结果与 Dijkstra 一致；长巷道合成大图 `fab_3600` 上首算 / 重算 P50 为 A\* 的 **7.1× / 5.4×**。**必须同时说明**：小图不领先，首算 P50 在 `sample_fab` 仅 0.42–0.46×，在 `medium_fab` 为 0.76–0.85×；大图为适合该算法的合成占位图，不代表官方布局。可选的 `--algo auto` 按地图结构自动选择两者之一；密集网格无收益，大图冷启动更慢。
  - **特色二：算法加权「小车托盘绝对平衡」（Absolute Tray Balance）**：
    - 给出统一目标函数 $J = w_t T_{\text{travel}} + w_b J_{\text{balance}}$，拆解 $J_{\text{balance}}$ 四大物理项：横向加速度 $a_{\text{lat}}$、等效托盘倾角 $\phi_{\text{tilt}} = \arctan(a_{\text{lat}}/g)$、纵向 Accel/Jerk 冲击、以及多车联体同步平整度；
    - **显式 Pareto 双模式**：**极速模式（$w_b = 0$，时间最优，含加减速）** vs **绝对平衡模式（$w_b > 0$，晶圆防滑移优先）**；
    - **实测权衡**（`1×1`，`sample_fab` `S1→M2`）：行驶时间 `24.43 s → 27.52 s`（+12.6%），峰值横向加速度 `1.50 → 0.35 m/s²`，等效倾角 `8.70° → 2.04°`。平衡规划器是独立的 Dijkstra 搜索，不影响默认 A\*；加减速冲击代价已建模，Jerk 尚未建模。
- **建议视觉元素 / 图表来源**：左图 = 900 节点图三算法 Initial / Replan P50 耗时与展开状态双图（数据源 [`benchmarks/results/latest.csv`](../../benchmarks/results/latest.csv)）；右图 = Speed Mode（$w_b=0$）vs Absolute Balance Mode（$w_b>0$）Pareto 权衡与倾角示意卡（数据源 [`signature-differentiators.md`](../reports/signature-differentiators.md)）。

### Slide 6 · `Dynamic Obstacle Wait-vs-Detour & Active Scan-Cone Corridor Guardrail`
- **分配时间**：`4:30 – 5:30`（60 s）
- **对应交付物**：`#7`（障碍处理决策、清障时间敏感性分析与特色三闭环护栏）
- **中文核心要点**：
  - **上半部分 — 量化 ETA `Wait-vs-Detour` 决策模型**：
    - $T_{\text{wait}} = T_{\text{direct\_remaining}} + T_{\text{clear}}$，$T_{\text{detour}} = T_{\text{replan\_alternate}}$，临界值 $T_{\text{clear}}^* = T_{\text{detour}} - T_{\text{direct\_remaining}}$；满足 `safe_hold=true` 且 $T_{\text{clear}} \le T_{\text{clear}}^*$ 选 `WAIT`，否则 `DETOUR`，全封堵未知清障触发 `SAFE_HOLD`。
    - `sample_fab` 实测（`class_b`，`A2 → G1`，封堵 `A2-A3`，$T_{\text{direct}} = 20.00\text{ s}$，$T_{\text{detour}} = 40.00\text{ s}$，$T_{\text{clear}}^* = 20.00\text{ s}$）：短堵 `8 s` → **`WAIT`**（`28.00 s`）；长堵 `45 s` → **`DETOUR`**（`40.00 s`）；宽车 `class_c` 无法进窄旁路，$T_{\text{clear}}^*$ 升至 `65.00 s`（`yuki_1x2` 为 `49.52 s`）。
  - **下半部分 — 特色三：Active Scan-Cone & Expected-Route Corridor Guardrail**：
    - 前方实时扫描视距（$R_{\text{scan}}, \theta_{\text{fov}}$）× 预期线路安全走廊包络形成执行期三大硬不变式：
      1. 横向跟踪偏差受控于安全净距内（$|e_{\text{lat}}| \le e_{\text{lat,max}}$）；
      2. 禁行区与未扫描盲区零越界；
      3. 扫描视距满足托盘平衡平稳制动下界（$R_{\text{scan}} \ge d_{\text{brake}}(v, a_{\text{dec,balance}}) + d_{\text{margin}}$），遇障触发平衡平稳制动，并可在路口静止时切换到调用方提供的合法备选路线。仿真实测：`0.8 m/s` 行驶、障碍在 `2.0 m` 外出现，停车后剩余 `0.34 m`，50 帧全部在线；障碍直接闯入车体包络时在线率为 75%，护栏无法让载荷瞬间停下。
- **建议视觉元素 / 图表来源**：左图 = ETA vs $T_{\text{clear}}$ 折线交叉图（标出 $T_{\text{clear}}^* = 20.00\text{ s}$ 反转点，数据源 [`obstacle-decision-analysis.md`](../reports/obstacle-decision-analysis.md)）；右图 = Scan Cone 扇区 + 预期安全走廊双侧包络 + 平稳制动距离与 `WAIT/DETOUR` 切换示意图（数据源 [`signature-differentiators.md`](../reports/signature-differentiators.md)）。

### Slide 7 · `Live Interactive Demo: Official Baseline First, Then Three Signature Differentiators`
- **分配时间**：`5:30 – 8:18`（2 min 48 s = 168 s，切换至真实运行界面）
- **对应交付物**：`#2`、`#4`、`#5`、`#6`、`#7`
- **中文现场操作脚本（严格遵循“先过官方必测基线 → 再一键展示三大核心特色”顺序，节奏紧凑零冷场）**：
  - **Part A · Micron 官方 3 类必测基线验收（103 s）**：
    1. **Step A1（28 s）— 离线冷启动与 3 类车型空间拒收**：打开本地离线界面 [`simulation/index.html`](../../simulation/index.html)（含本地 Python 核心接口备查），演示 `Class A / B / C` 窄巷道与 90° 紧转角拒收，指认被拒红虚线与数值气泡。
    2. **Step A2（35 s）— 评委现场任意指定起终点 + 实时测速**：当场按评委要求点击任意合法 `(start, goal)` 并切换 `Class A / B / C`，朗读纯求解耗时（ms），验证任意查询秒级响应。
    3. **Step A3（40 s）— 突发障碍注入、`Wait-vs-Detour` 反转与 CLI 核验**：在规划主干道点击封堵，拖动清障时间滑块跨过 $T_{\text{clear}}^*$ 展示 `WAIT ↔ DETOUR` 平滑切换并对比三算法展开节点数；快速展示终端 CLI（如 `python -m planner.cli --robot class_b --start A2 --goal G1 --arrived-from A1 --block-edge A2-A3 --clearing-time 45`）证明纯 Python 核心可复现、无硬编码脚本。
  - **Part B · 三大核心特色一键加演（65 s）**：
    4. **Step B1（35 s）— 绝对平衡模式切换 + 扫描走廊硬护栏**：一键对比 **Speed Mode（$w_b=0$）** 与 **Absolute Balance Mode（$w_b>0$）** 路线平滑度差异，并开启前方 **Scan-Cone 扫描视距与预期走廊包络**覆盖层，演示行进中扫描命中突发障碍后的平稳制动与备选走廊无缝切换。
    5. **Step B2（30 s）— 模块化编队 `1×1` vs `1×2` 多场景搬运对比**：在同一张厂区图上切换 `yuki_1x1`（窄巷敏捷穿行）与 `yuki_1x2`（联体托盘自动避让窄旁路走安全外环），收束“同核多态”价值主张。
- **建议视觉元素 / 图表来源**：全屏 Live Demo；幻灯片背景保留极简“Two-Phase Live Demo Checklist”提示卡（含高清离线录屏作为设备故障秒切兜底，对应 WBS `C6`）。

### Slide 8 · `System Capabilities, Tools, Data Sources & Known Limitations`
- **分配时间**：`8:18 – 9:00`（42 s）
- **对应交付物**：`#8`（能力、约束、工具、数据源、局限与 OSI 合规）
- **中文核心要点**：
  - **零第三方限制的纯轻量工具链**：核心求解器与 288 项单元测试仅依赖 Python 3.11+ 标准库，前端为原生 HTML5 Canvas + JS，完全满足 NAISC OSI 无商用限制合规要求（根目录正式 `LICENSE` 与合规审计文档按 WBS `E2` 落盘）。
  - **数据透明与边界清晰**：明确区分合成占位参数与 2/18 后官方题包；明确区分求解耗时实测与三大特色的软件仿真结果（合成参数，未经实机标定；模块联动只存在于软件耦合流程，检滑报警与 HOSMC 尚未接入）；所有规划算法、约束引擎与基准均为 NAISC 2027 原创增量。
  - **诚实列出已知局限及缓解方案**：单车/单编队视角暂不含车队级 MAPF（待 2/18 `Q-P0-03` 确认）、$T_{\text{clear}}$ 默认显式输入（已备概率风险原型 [`risk_decision.py`](../../planner/risk_decision.py)）、网页内置 JS 与 Python 核心转弯耗时口径待官方统一（`Q-P1-03`）、`2×2` 编队明确先仿真验证转向与同步约束。
- **建议视觉元素 / 图表来源**：4 象限精简卡片（Capabilities / Zero-Dependency Stack / Data Provenance / Limitations & Roadmap），数据源 [`system-overview-and-limitations.md`](../reports/system-overview-and-limitations.md)。

### Slide 9 · `Signature Extension: Modular 1x1 / 1x2 / 2x2 Formations & Optional Showcase`
- **分配时间**：`9:00 – 9:36`（36 s）
- **对应交付物**：特色一工程延展与可选展示加分项（WBS `F1`–`F4`，不阻塞主线）
- **中文核心要点**：
  - 完整呈现特色一的“多场景动态编队”范式：`1×1`（`0.70 m × 0.65 m`，窄巷敏捷小件）、`1×2`（`1.90 m × 1.65 m`，扫掠 `3.081 m`，中大件联体托盘）、`2×2`（四车重载矩阵，**明确先仿真验证刚性转向与同步约束，不夸大未验证实机**）。
  - **三档现场加演降级预案（严格按 2027-05-09 Go/No-Go 门控执行，与主线零耦合）**：
    - **Tier 1（实机验收全通过且场地允许）**：现场短时低速实体演示 + 急停安全联锁；
    - **Tier 2（仅仿真通过或场地限制）**：播放 RViz2 + 可选模块化底盘 / ROS 2 扩展演示层仿真联调短片；
    - **Tier 3（纯软件最稳妥兜底）**：直接用离线 3D CAD 查看器（[`Solo-R41-DD.html`](../../hardware/cad/solo-r41-dd/Solo-R41-DD.html)）与网页内置 `1×1 / 1×2` 动画完成收尾，确保零风险不冷场。
- **建议视觉元素 / 图表来源**：[`overall.png`](../../hardware/cad/solo-r41-dd/view/overall.png) 历史参考底盘装配渲染图 + `1×1` / `1×2` / `2×2`（仿真概念）场景对比卡。

### Slide 10 · `Summary & Judge Q&A`
- **分配时间**：`9:36 – 10:00`（24 s）
- **对应交付物**：总结收束与 Q&A 引导
- **中文核心要点**：
  - 3 条 Takeaway 精准呼应美光三大评审维度 + 三大差异化特色：
    1. **Baseline-First & Sound**：100% 合规覆盖 Micron `Class A / B / C`，入边朝向状态图 + 精确转角扫掠与拒收解释 + 量化 ETA `Wait-vs-Detour`；
    2. **Fast & Verified**：纯求解毫秒级响应（900 节点图 A\* `0.406 ms` / `0.130 ms`），288 项测试全绿，三算法同图一致性与计时严格隔离；
    3. **Distinctive & Fab-Ready**：三大正交特色——**多车联动编队**、**托盘绝对平衡加权**、**扫描视距预期走廊硬护栏**——零外部依赖离线即跑，2/18 后经适配器一周内无损切换官方题包。
  - 屏幕底部保留“随时欢迎评委现场指定新起终点、注入新障碍或切换平衡/走廊模式”的互动邀请。
- **建议视觉元素 / 图表来源**：核心交付物 `#1`–`#8` 全绿勾选总览条 + 三大特色图标条 + 离线演示快捷入口提示。

---

## 3. 时长弹性适配方案 | Duration Adaptation Guide

若 **2027-02-18 Micron Briefing** 公布不同于 10 分钟的正式演讲时长，按以下规则无损缩放（各档严格校验总时长等于 **7.0 min** 与 **12.0 min**），**核心原则是绝不删减官方 3 类车型 Live Demo、最短路拒收证据与实测耗时表**：

- **压缩至 7.0 分钟（总计 420 s）**：
  - 合并 Slide 1 与 Slide 2（`0.8 min` = 48 s，开场直入痛点并点出“基线优先 + 三大特色”）；
  - Slide 3–6 按压缩列精简口述（`0.8 + 0.9 + 1.0 + 0.8 = 3.5 min`），Slide 5/6 每页用 15 s 凝练带出托盘平衡公式与扫描走廊三条硬不变式；
  - Live Demo 压缩至 `1.8 min`（108 s）：**70 s** 完成 Micron 官方 3 类必测三连击（任意起终点 + 障碍 `WAIT/DETOUR` 反转 + 测速读数）+ **38 s** 快速一键切换平衡模式、扫描走廊与 `1×2` 编队，CLI 核验改作 Q&A 备查；
  - 合并 Slide 8 与 Slide 9（`0.4 + 0.3 = 0.7 min` = 42 s），Slide 10 收束（`0.2 min` = 12 s）。
  - **加总核验**：`0.8 + 0.8 + 0.9 + 1.0 + 0.8 + 1.8 + 0.4 + 0.3 + 0.2 = 7.0 min`。
- **扩展至 12.0 分钟（总计 720 s）**：
  - Slide 5 扩至 `1.6 min`，深入拆解 D\* Lite 在 900 节点图上“展开状态更少（42 vs 86）但纯 Python 常数开销更高”的实测剖析，以及托盘平衡模式的时间与倾角权衡；
  - Slide 6 扩至 `1.3 min`，完整演示 Scan-Cone 弯道视距降速护栏如何保证 $R_{\text{scan}} \ge d_{\text{brake}} + d_{\text{margin}}$；
  - Live Demo 扩至 `3.2 min`（192 s）：在官方基线中增加 `SAFE_HOLD` 全封堵演示，在特色环节完整走通“选 `1×2` → 开绝对平衡 → 扫描遇障平稳制动与走廊切换”四步闭环故事线；
  - Slide 9 扩至 `0.8 min`，完整展示 `1×1` / `1×2` / `2×2`（仿真约束）对比与可选模块化底盘 / ROS 2 扩展演示层回放。
  - **加总核验**：`1.2 + 1.2 + 1.5 + 1.6 + 1.3 + 3.2 + 0.8 + 0.8 + 0.4 = 12.0 min`。

---

## 4. 高频评委 Q&A 预案表 | Anticipated Judge Q&A Playbook

> 下表为决赛台前速查索引；关于三大核心特色的 8 条完整英文回答主干与防御细则，请直接参阅 [`docs/reports/signature-differentiators.md`](../reports/signature-differentiators.md) 第 5 节。

| # | 评委高频英文追问 | 考察意图 | 核心回答要点（中英关键词对齐） | 数据 / 代码 / 文档支撑 |
|---|---|---|---|---|
| **Q1** | *Why did you choose classic graph search (A\* / D\* Lite) instead of RL or deep learning?* | 考察算法严谨性与工业落地意识 | 晶圆厂 AMR 要求**确定性最优、硬约束零违规、毫秒级可解释输出与零重训即时换图**；启发式图搜索提供可证明的安全性与可复现耗时，而 RL 难以保证硬净宽/禁行区零违反。 | [`planner/constraints.py`](../../planner/constraints.py)、[`test_algorithms.py`](../../tests/test_algorithms.py) |
| **Q2** | *D\* Lite expanded fewer states than A\* on the 900-node grid, so why was A\* still faster in wall-clock time?* | 考察对实测数据的真实理解而非死背教科书 | 我们如实暴露了这一现象：在 900 节点图上 D\* Lite 重规划 P50 仅展开 **42** 状态（A\* 为 **86**），但纯 Python 中 D\* Lite 每状态需维护 `rhs`、双元组键值与惰性删堆字典，单状态常数开销更高（`0.289 ms` vs `0.130 ms`）。后续在更大官方地图或采用紧凑结构优化时，D\* Lite 优势会进一步放大。 | [`benchmarks/results/latest.md`](../../benchmarks/results/latest.md)、[`dstar_lite.py`](../../planner/algorithms/dstar_lite.py) |
| **Q3** | *What happens if the estimated clearing time $T_{\text{clear}}$ is inaccurate or unknown?* | 考察动态决策边界与鲁棒性 | 若 $T_{\text{clear}}$ 未知（`null`），决策器直接将等待 ETA 设为 $\infty$，优先 `DETOUR` 或触发 `SAFE_HOLD`；针对不确定清障时间，仓库已实现基于三角分布均值与 P90 风险加权的 [`risk_decision.py`](../../planner/risk_decision.py) 原型（WBS `A5`）。 | [`planner/decision.py`](../../planner/decision.py)、[`obstacle-decision-analysis.md`](../reports/obstacle-decision-analysis.md) |
| **Q4** | *How do you guarantee the reported solve time doesn't hide rendering or precomputation overhead?* | 考察测速口径透明度 | `benchmarks/run_all.py` 使用 `time.perf_counter_ns()` 严格包裹纯搜索与路径提取，与文件加载、渲染完全隔离；每图每车型一次的约束状态图构建耗时（`3.233 ms` / `38.888 ms`）亦单独透明列出，不藏匿成本。 | [`benchmarks/run_all.py`](../../benchmarks/run_all.py) |
| **Q5** | *How does your planner handle a 10× larger fab map or multi-robot traffic?* | 考察可扩展性与局限认知 | 单车图搜索受益于预剪枝整数索引与紧致启发式，A\* 900 节点图仅 `0.406 ms`；万级节点可叠加分层路网与局部增量修复。车队级 MAPF 当前明确列为范围外局限，待 2/18 `Q-P0-03` 确认后决定是否在时间边图上扩展时空状态。 | [`system-overview-and-limitations.md`](../reports/system-overview-and-limitations.md) |
| **Q6** | *Why does a straight-feasible corridor still get rejected at corners, and how did you avoid missing legal routes?* | 考察空间约束建模深度 | 矩形车体转弯扫掠包络大于直行宽度（90° 达对角线 $D_{\text{turn}}$）；采用**入边朝向状态图 `(u -> v)`** 后，规划器能精准拒绝 `A2>A3>G3` 紧转角，同时自动发现从北侧 `N3→M3→G3` 直线进入 `G3` 的合法路线。 | [`planner/graph.py`](../../planner/graph.py)、[`spatial-constraints-analysis.md`](../reports/spatial-constraints-analysis.md) |
| **Q7** | *Are your Python planner and web visualiser currently using the exact same parameters?* | 考察诚实度与工程管理 | 坦诚说明：网页可通过本地 JSON 服务（[`planner/server.py`](../../planner/server.py)）直接调用 Python 核心，地图与车型参数一致并由自动化测试核验；离线未启服务时使用内置 JS 求解器（计入转弯时间，与 Python 核心口径差异将在 2/18 后统一）。 | [`README.md`](../../README.md)、[`system-overview-and-limitations.md`](../reports/system-overview-and-limitations.md) |
| **Q8** | *Doesn't your modular `1×1 / 1×2 / 2×2` formation deviate from Micron's three fixed robot classes?* | 考察特色一与赛题合规边界（**Baseline-First**） | **严格正交、基线优先**：官方 `Class A / B / C` 100% 独立运行且零额外开销；模块化编队只是复用了同一 `Robot` Schema 与 `ConstraintValidator` 的参数化扩展展示，且 `2×2` 明确先仿真验证转向与同步约束，不夸大未验证实机。 | [`signature-differentiators.md`](../reports/signature-differentiators.md)（第 2、3.1、5 节） |
| **Q9** | *Does Absolute Tray Balance weighting ($w_b J_{\text{balance}}$) break A\* optimality or slow down live speed?* | 考察特色二算法严谨性与实时性 | **基线不受影响**：默认 A\* 不调用平衡代码。平衡模式是独立的 Dijkstra 搜索，对给定速度策略精确最优，但更慢（中位 `0.36 ms` / 21 节点，`4.42 ms` / 98 节点）。带可采纳下界的 A\* 版本只有设计，尚未实现。 | [`signature-differentiators.md`](../reports/signature-differentiators.md)（第 3.2、5 节）、[`algorithm-extensions.md`](../design/algorithm-extensions.md) |
| **Q10** | *How do you validate the Scan-Cone corridor guardrail without a physical LiDAR, and what if an obstacle appears closer than $d_{\text{brake}}$?* | 考察特色三安全护栏可信度与极端边界 | 无真机时采用确定性几何仿真并逐帧检查，没有模拟真实激光束与噪声。视野缩短时按可视距离**事前降速**；障碍突然出现在制动距离内时立即下发零速并记录违规，但无法瞬间停下（该用例 25% 的帧违规）。 | [`signature-differentiators.md`](../reports/signature-differentiators.md)（第 3.3、5 节）、[`planner/decision.py`](../../planner/decision.py) |
