# 2027-02-18 Micron Challenge Briefing 现场必问清单 | Briefing Questions Checklist

> **对应 WBS 任务**：`D4`（支撑交付物 `#8` 及 2/18 后 `A6`/`B4`/`C4`/`D5`/`E5` 精准对齐）<br>
> **使用场景**：2027-02-18 NAISC 2027 Meet the Partner / Micron Challenge Briefing 英文现场提问与会后纪要核对<br>
> **目标审阅截止**：2027-02-15 前全队审阅定稿，现场按 `P0 → P1 → P2` 顺序优先抢答与记录，会后 48 小时内按官方答案重排排期（WBS `E5`）<br>
> **配套参考**：[开发计划](NAISC-2027-Micron-开发计划.md) · [任务拆解与分工清单](NAISC-2027-Micron-任务拆解与分工清单.md) · [系统能力与局限](reports/system-overview-and-limitations.md)

---

## 使用说明与优先级定义 | Priority Rubric

| 优先级 | 定义 | 现场策略 |
|---|---|---|
| **`P0`（架构与合规红线）** | 直接决定地图适配器结构、求解状态空间定义、提交日期、评测硬件或开源许可合规红线 | **现场必问**；若 Q&A 时间不足，会后第一时间向主办方邮件/官方通道书面确认 |
| **`P1`（算法建模与测速口径）** | 直接决定约束公式细化、动态障碍决策假设、计时统计口径与现场交互界面设计 | **重点追问**；直接关系算法对比、测速得分与 Live Demo 体验 |
| **`P2`（演示编排与加分项）** | 决定决赛时长分配、可选模块化底盘 / 3D 可视化加演策略与备用方案 | **视时间确认**；不影响主线软件交付，但有助于拉高展示分 |

---

## 一、`P0` 级：架构、范围与合规红线（现场必问）

### `Q-P0-01` · 官方地图文件格式、坐标系与拓扑规模
- **英文现场提问原句**：
  > *"What exact file format and scale will the official fab map be provided in—for example, a 2D occupancy grid, a node-edge graph JSON/CSV, or CAD coordinates—and roughly how many nodes, cells, or aisles should we design for?"*
- **中文意图说明**：确认官方厂区地图的文件格式、坐标单位与规模量级（例如数十节点拓扑图 vs 数千/数万格栅格图），决定转换层形态与性能预算。
- **直接影响模块 / WBS**：`B4`（`planner/adapters/micron_adapter.py` 格式解析）、`A7`（大规模地图内存与速度优化）、`C4`（前端画布缩放/渲染性能）。

### `Q-P0-02` · 3 类官方机器人精确规格与特殊运动学/交通约束
- **英文现场提问原句**：
  > *"Beyond footprint width, length, speed, and safety clearance for the three official robot classes, are there additional hard constraints we must model—such as one-way aisles, minimum turning radius, non-holonomic heading restrictions, or payload-dependent speed limits?"*
- **中文意图说明**：确认官方 3 类车型是否仅包含矩形尺寸+净距+限速+扫掠直径，还是额外存在**单向巷道、最小转弯半径、禁止原地掉头、洁净室分区限速**等硬规则。
- **直接影响模块 / WBS**：`A6`（`planner/constraints.py`、`planner/graph.py` 有向边与转向约束）、`A5`（是否必须引入连续/离散朝向运动学模型）、`D2`（交付物 `#6` 数学模型定稿）。

### `Q-P0-03` · 是否要求多车协同与冲突消解（Single-Robot vs. Multi-Agent MAPF）
- **英文现场提问原句**：
  > *"Is the evaluation strictly focused on single-robot point-to-point planning and dynamic replanning for each of the three robot classes, or do we also need to handle simultaneous multi-robot fleet routing and collision avoidance (MAPF)?"*
- **中文意图说明**：确认赛题核心边界究竟是“按 3 类车型做单车实时规划与障碍重规划”，还是要求多车时空协同避碰（如 CBS / Time-Expanded A\*）；这是工作量相差一个数量级的关键分水岭。
- **直接影响模块 / WBS**：`A6`（核心求解器是否增加时间维度）、`D4`/`D5`（交付物 `#8` 范围与局限声明）、整体排期重排 `E5`。

### `Q-P0-04` · 初审与终审正式提交日期、交付清单与格式要求
- **英文现场提问原句**：
  > *"Could you confirm the exact submission deadlines and required deliverable formats for both preliminary screening and the finals—such as report PDF, slide deck, video recording, or runnable source repository?"*
- **中文意图说明**：锁定官方初审筛选节点与终审冻结时间，明确必须提交的格式（报告页数/格式、PPT、录屏、代码打包要求），避免内部 3/28 里程碑晚于官方初审。
- **直接影响模块 / WBS**：`E5`（全周期节点倒排与 Release 冻结）、`D5`（交付物 `#1`–`#8` 终版报告打包）、`D6`（决赛 PPT 截止日）。

### `Q-P0-05` · 现场实测计算速度的硬件环境与计时口径
- **英文现场提问原句**：
  > *"For the live calculation speed assessment, will teams run the planner on their own laptops or on an organiser-provided machine? Also, should reported initial and replanning times measure pure solver execution only, or include map loading and UI rendering?"*
- **中文意图说明**：确认现场测速是在队伍自备笔记本上跑还是统一考场机器上跑，以及官方认可的计时范围（纯求解器耗时 vs 端到端含 UI 刷新）和 Typical/Worst-case 统计定义（P50/P95/P100）。
- **直接影响模块 / WBS**：`B2`/`B5`（[`benchmarks/run_all.py`](../benchmarks/run_all.py) 计时口径与硬件复测）、`A7`（是否需要针对低配机器或跨平台做深度优化）、`C5`（主/备机离线部署包）。

### `Q-P0-06` · 开源许可合规与第三方库/历史参考资料使用边界
- **英文现场提问原句**：
  > *"For open-source compliance, is an MIT or Apache-2.0 license for our repository sufficient, and are there any restrictions on reusing our own prior non-competition mechanical CAD or reference drawings as an optional hardware visualization layer when all planning software is written freshly for NAISC 2027?"*
- **中文意图说明**：确认根目录采用 MIT 或 Apache-2.0 许可证完全合规，同时书面确认“所有竞赛软件均为本次原创，仅复用历史机器人底盘参考资料作可选视觉/加演层”完全符合赛事原创性与许可红线。
- **直接影响模块 / WBS**：`E2`（根目录 `LICENSE` 与合规审计文档定稿）、`D4`/`D5`（交付物 `#8` 原创边界声明）、`F4`（决赛加演范围）。

---

## 二、`P1` 级：算法建模、障碍语义与现场交互细节（重点追问）

### `Q-P1-01` · 动态障碍的类型、数量、触发方式与清障时间给定口径
- **英文现场提问原句**：
  > *"In the dynamic obstacle scenarios, how will obstacles be defined and injected—single blocked aisle segments, multi-edge blockages, or polygonal zones—and will assumed clearing times be explicitly given as scenario inputs, or should we also handle unknown or stochastic clearing times?"*
- **中文意图说明**：确认动态障碍是单边封堵、多边同时封堵还是区域多边形封堵，以及清障时间 $T_{\text{clear}}$ 是直接给定的标量参数、区间范围还是未知值，验证我们现有 `WAIT / DETOUR / SAFE_HOLD` 模型是否需要扩展概率期望 ETA。
- **直接影响模块 / WBS**：`A4`/`A5`（[`planner/decision.py`](../planner/decision.py) 与风险加权决策扩展）、`D3`（交付物 `#7` 敏感性分析定稿）、`C2`/`C4`（障碍注入交互形态）。

### `Q-P1-02` · 评委现场指定任意起终点的交互格式（节点 ID vs 自由连续坐标）
- **英文现场提问原句**：
  > *"During live judging, when judges specify arbitrary start and goal locations, will they select from predefined map nodes/stations, or provide arbitrary continuous `(x, y)` coordinates anywhere on the floor plan?"*
- **中文意图说明**：当前 v0.1 的起终点为地图节点 ID；如果评委可能输入或点击任意连续 `(x, y)` 坐标，我们需要提前在适配器/前端增加“自由坐标校验 + 最近可行通行边投影接入”逻辑。
- **直接影响模块 / WBS**：`A6`/`B4`（起终点坐标投影与合法性校验）、`C4`（地图画布点击选点模式）、`D4`（局限清单更新）。

### `Q-P1-03` · 路径评价目标权重（最短时间 vs 最短距离 vs 转弯惩罚）
- **英文现场提问原句**：
  > *"Should our primary optimization objective be minimum travel time (accounting for aisle speed limits and robot class max speed), minimum geometric distance, or a composite cost that also penalizes turns, acceleration, or congestion?"*
- **中文意图说明**：确认官方对“最优路径”的主评价指标：当前 Python 核心以纯路段行驶时间为主，而网页原型包含了转弯耗时；明确官方口径后可将 Python 与前端的代价函数 100% 统一。
- **直接影响模块 / WBS**：`A3`/`A6`（边权与转弯时间代价模型）、`C3`（消除 Python 核心与网页原型差异）、`B5`（交付物 `#3` 对比指标对齐）。

### `Q-P1-04` · “原地等待”的安全停靠区与重规划触发时机规则
- **英文现场提问原句**：
  > *"When a robot chooses to wait for an obstacle to clear, does the official map designate specific safe holding points or lay-bys, and can obstacles appear mid-edge while the robot is moving rather than only at junctions?"*
- **中文意图说明**：确认官方地图是否标注 `safe_hold` 停靠位（如我们当前在 `sample_fab.json` 中对 `M2`/`M3` 设置 `safe_hold: false`），以及是否需要支持“机器人在通道中段行驶时突发障碍导致折返/退让”。
- **直接影响模块 / WBS**：`A4`/`A6`（[`planner/decision.py`](../planner/decision.py) 停靠与折返逻辑）、`B4`（官方地图节点属性映射）、`D3`（交付物 `#7` 假设边界说明）。

### `Q-P1-05` · 算法对比的基准数量与指标要求（交付物 `#3` 细则）
- **英文现场提问原句**：
  > *"For the comparative algorithm analysis, we currently benchmark Dijkstra, Time-Weighted A\*, and D\* Lite on identical constraints and cost models. Are there specific additional baseline algorithms or metrics—such as memory footprint or suboptimality ratio—that Micron judges particularly value?"*
- **中文意图说明**：核实当前 3 算法矩阵（Dijkstra / A\* / D\* Lite）及对比维度（距离、旅行时间、ETA、可行性、P50/P100 耗时、展开状态数）是否已完全覆盖交付物 `#3` 与 `#5` 期望，是否需要增补峰值内存或更多地图规模测试。
- **直接影响模块 / WBS**：`B2`/`B5`（[`benchmarks/run_all.py`](../benchmarks/run_all.py) 扩展指标与中/大规模地图测试）、`D5`（终版对比报告）。

---

## 三、`P2` 级：决赛展示安排与加分项确认（视时间确认）

### `Q-P2-01` · 决赛现场展示与 Q&A 精确时长及投屏环境
- **英文现场提问原句**：
  > *"How many minutes will each finalist team have for the presentation, live software demonstration, and judge Q&A, and what display interface (HDMI/USB-C, resolution) and Wi-Fi conditions should we expect on stage?"*
- **中文意图说明**：锁定决赛台前时长以便套用 [决赛 PPT 骨架](presentation/outline.md) 的标准版/压缩版/扩展版，并提前准备转接头与离线演示环境（确认即使无网络也能 100% 离线运行）。
- **直接影响模块 / WBS**：`D6`（PPT 最终时长与彩排脚本）、`C5`/`C6`（离线单机包与录屏兜底）。

### `Q-P2-02` · 可选模块化底盘 / 3D 可视化或 ROS 2 闭环加演的接受度与场地限制
- **英文现场提问原句**：
  > *"While our core competition planner is a standalone zero-dependency laptop application, would judges welcome a brief optional showcase at the end—such as a 3D chassis visualization, ROS 2 simulation playback, or a compact low-speed physical AMR bench demo if venue space permits?"*
- **中文意图说明**：确认评委对“软件主线 80% + 可选模块化底盘/ROS 2 扩展演示层 20%”展示结构的态度及现场桌面/安全供电限制，帮助团队在 5/09 Go/No-Go 门控前合理分配精力。
- **直接影响模块 / WBS**：`F1`–`F4`（可选加演投入级别与降级策略）、`D6`（Slide 9 内容取舍）。

### `Q-P2-03` · 是否提供官方参考校验用例或历史晶圆厂拥堵统计数据
- **英文现场提问原句**：
  > *"Will Micron provide a set of reference validation cases (with expected feasible/infeasible outcomes) or anonymized historical blockage duration distributions so teams can validate correctness and calibrate clearing-time sensitivity?"*
- **中文意图说明**：如果官方提供参考校验案例，可直接纳入回归测试套件；如果提供脱敏清障时长分布，即可把 `Wait-vs-Detour` 从纯确定性假设升级为基于真实分布的期望 ETA 决策，大幅提升算法新颖性得分。
- **直接影响模块 / WBS**：`B3`/`B4`（官方用例自动回归测试）、`A5`（概率期望 ETA / CVaR 决策升级）、`D3`/`D5`（数据来源标注）。

---

## 四、2/18 现场记录模板（会后 48 小时内填毕并转入 WBS `E5`）

| 题号 | 官方现场答复摘要 | 是否触发架构/排期变更 | 对应负责轨道 | 落地截止日 |
|---|---|---|---|---|
| `Q-P0-01` ~ `Q-P0-06` | `[Briefing 当天填写]` | `[是 / 否]` | 轨道 1 / 2 / 4 | `2027-02-20` 前确认方案 |
| `Q-P1-01` ~ `Q-P1-05` | `[Briefing 当天填写]` | `[是 / 否]` | 轨道 1 / 2 / 3 | `2027-02-25` 前完成适配设计 |
| `Q-P2-01` ~ `Q-P2-03` | `[Briefing 当天填写]` | `[是 / 否]` | 轨道 3 / 4 / 5 | 纳入 3 月–5 月演示计划 |
