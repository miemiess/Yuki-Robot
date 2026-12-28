# NAISC 2027 Micron 赛道 · Yuki 项目总企划与技术路线（最高纲领）

> **适用项目**：Yuki（NAISC 2027 Local Track 03 — Micron Technology 美光赛道）<br>
> **文档定位**：面向马总、核心队友与后续接手成员的权威顶层指南（赛道定位、精力铁律、核心算法与物理闭环技术路线、合规边界与协作总纲）<br>
> **初始基线（历史）**：`main @ 9bef141`（Phase 1 v0.1 + v0.2 已合入，113 项单测全绿、前后端联调 735/735 一致、CI 与 GitHub Pages 双绿）<br>
> **后续合入**：`A8` Corridor-ALT 与 `A9` 三大特色及 Phase 2 仿真已合入 `main`（Sprint 3，当时 195 项单测）<br>
> **当前最新**：Sprint 4 六条工作线已完成整合，288 项单测全部通过；新增模块与边界见第 3.5 节<br>
> **配套导航**：[`README.md`](../README.md) · [`README.en.md`](../README.en.md) · [`NAISC-2027-Micron-任务拆解与分工清单.md`](NAISC-2027-Micron-任务拆解与分工清单.md) · [`architecture-and-dataflow.md`](architecture-and-dataflow.md)

---

## 一、赛事定位与「70 / 20 / 10」金奖精力配比铁律

### 1.1 竞赛本质：纯软件 AI 实时路径规划与动态重规划竞赛

**NAISC 2027 Local Track 03（Micron Technology 美光赛道）** 的核心命题是面向半导体类晶圆厂（fab-like facility）自主移动机器人（AMR）的**纯软件 AI 实时路径规划与动态障碍重规划竞赛**：

- **明确考什么**：面对复杂厂区拓扑、窄巷道净宽、禁行区、转角扫掠包络与突发动态封堵，为 **3 类官方固定机器人规格**提供数学严谨、可解释且在现场实测中极速响应的任意起终点路径规划与实时重规划软件。
- **明确不考什么**：**不考轮数或轮足机械构型，不考 PCB 设计、下位机固件或实体小车搭建**。核心参赛软件必须在普通比赛笔记本上离线、零硬件、零 ROS 2 依赖地原生运行。

### 1.2 官方 3 大评分标准与 8 项交付物对齐

| 官方评分标准 | 评委核心关注点 | 对应官方交付物 | Yuki 冲金锚点 |
|---|---|---|---|
| **1. Algorithmic Novelty & Soundness**<br>（算法新颖性与严谨性） | 约束建模无漏洞、算法选择有充分理论与实测依据、障碍决策逻辑清晰且无盲目硬编码 | `#1` `#2` `#3` `#6` `#7` `#8` | 统一入边朝向约束图 + **Corridor-ALT A\*** 冠军级寻路改造 + **4 层硬件物理感知闭环算法** + 确定性/风险加权 `Wait-vs-Detour` |
| **2. Presentation & Visualisation**<br>（展示与可视化效果） | 无需冗长解释即可一眼看清约束拒收原因、动态重规划过程、决策权衡与工程落地面貌 | `#1` `#4` `#6` `#7` | 零依赖离线中英双语 2D 交互演示（10 秒看懂拒因、新旧路对比、ETA 条形图与纯求解耗时徽章）+ 紧凑英文现场答辩 |
| **3. Speed of Calculation Assessed Live**<br>（现场实测计算速度） | 现场任意指定 `(start, goal)` 与突发封堵时的首次规划与重规划纯计算耗时（Typical P50 / Worst-case P100） | `#2` `#4` `#5` | `time.perf_counter_ns()` 严格隔离纯求解耗时 + 预剪枝子图 + 走廊收缩与动态安全 ALT 地标启发式 |

**8 项官方交付物（`#1`–`#8`）全景映射**：

1. **`#1` 架构与数据流演示文稿**：地图导入 → 约束建模 → 路径下发 → 突发障碍实时重规划（见 [`architecture-and-dataflow.md`](architecture-and-dataflow.md)、[`presentation/outline.md`](presentation/outline.md)）。
2. **`#2` 支持 Micron 3 类机器人规格的可运行点对点规划器**：现场支持任意合法起终点查询（见 `planner/`、`configs/`）。
3. **`#3` 算法选型与对比分析**：同图同代价下横向对比 ≥2 种备选算法的距离、行驶时间与可行性（已含 Dijkstra / Time-Weighted A\* / D\* Lite，另有 Heading-Aware A\* 原型与 Corridor-ALT A\*）。
4. **`#4` 路径规划与障碍动态更新可视化演示**：零依赖单机离线交互演示与本地 Python 核心桥接（见 [`simulation/index.html`](../simulation/index.html)、`planner/server.py`）。
5. **`#5` 首次规划与重规划的实测计算耗时**：明确隔离纯求解耗时并统计 Typical（P50）与 Worst-case（P100）（见 [`benchmarks/results/latest.md`](../benchmarks/results/latest.md)）。
6. **`#6` 空间约束建模说明**：含具体可复现的“几何最短路径被拒绝”案例与数值依据（见 [`reports/spatial-constraints-analysis.md`](reports/spatial-constraints-analysis.md)）。
7. **`#7` 障碍处理决策分析**：绕行 vs 等待场景分析、临界清障时间 $T_{\text{clear}}^*$ 与清障时间假设（见 [`reports/obstacle-decision-analysis.md`](reports/obstacle-decision-analysis.md)）。
8. **`#8` 系统能力、约束、工具、数据来源、已知局限与 OSI 合规**：透明区分合成占位与官方数据，遵守 OSI 无商用限制红线（见 [`reports/system-overview-and-limitations.md`](reports/system-overview-and-limitations.md)、[`license-and-compliance-audit.md`](license-and-compliance-audit.md)）。

### 1.3 不可动摇的「70 / 20 / 10」金奖精力配比铁律

为了把有限的团队研发周期精准打在评委最看重的得分点上，全队从即日起严格执行 **「70 / 20 / 10」金奖精力配比铁律**：

- **70% 核心主角（Core Pathfinding & Live Replanning）**：
  - 全力打磨真正新颖、数学严谨、且在现场实测中具备压倒性速度优势的寻路与实时重规划算法本体；
  - **100% 优先满足 2027-02-18 下发的 Micron 3 类官方固定车型必测基线、现场任意起终点查询与现场测速**，确保基础盘零失误、速度盘拿高分。
- **20% 独家护城河（Hardware Physics-Aware Integrated Algorithm）**：
  - 将实体晶圆搬运的真实物理约束（托盘绝对平衡、洁净室地坪防滑、定位不确定度动态净距膨胀、激光/视觉扫描走廊锁轨、多车模块化编队参数化扩展）直接写入规划代价与纯软件闭环仿真护栏；
  - **核心定位**：**绝不是脱离寻路去堆砌实体硬件，而是让寻路算法本身懂物理、有动力学闭环仿真数据佐证**，形成竞品难以复制的工程深度与学术亮点。
- **10% 临门一脚（Visualisation & English Pitch）**：
  - 打磨评委 10 秒看懂的零依赖交互可视化，配合指标零打架的双语文档与紧凑有力的英文现场答辩及 Q&A 演练。

> **资源红线**：任何可选模块化底盘或 ROS 2 扩展演示（WBS F 类）均属于**极低优先级纯可选彩蛋**，严格排在 **2027-03-28 主线软件 v1.0 冻结**之后，并在 **2027-05-09** 执行一票否决式 Go/No-Go 门控，**绝对不允许以实体小车/硬件搭建挤占 70/20/10 主线精力**。

---

## 二、吸收世界寻路大赛冠军精华的「70% 极速核心寻路路线」

### 2.1 当前起跑锚点（`main @ 9bef141` 真实实测基线）

在提出冠军级寻路跃迁前，先锁定仓库 `main @ 9bef141` 已落地的真实实测基线（数据源：[`benchmarks/results/latest.md`](../benchmarks/results/latest.md)，测试环境：Intel Core i9-14900HX / Windows 11 / CPython 3.14.7，`N = 100` 次随机合法查询 + 实时封堵，`seed = 2027`，纯求解耗时经 `time.perf_counter_ns()` 隔离）：

| 合成基线地图 | 规模 | 算法 | 首次规划 P50 / P100 (ms) | 重规划 P50 / P100 (ms) | 展开节点 P50（首次 / 重规划） | 约束预计算 P50 / P100 (ms) |
|---|---|---|---:|---:|---:|---:|
| `sample_fab` | 21 节点 / 32 边 | Dijkstra | 0.014 / 0.113 | 0.019 / 0.035 | 18 / 30 | 3.233 / 5.956 |
| `sample_fab` | 21 节点 / 32 边 | **A\*** *(默认)* | **0.011** / 0.080 | **0.016** / 0.055 | 5 / 11 | 3.233 / 5.956 |
| `sample_fab` | 21 节点 / 32 边 | D\* Lite | 0.043 / 0.132 | 0.088 / 2.090 | 11 / 16 | 3.233 / 5.956 |
| `synthetic_grid_30x30` | 900 节点 / 1740 边 | Dijkstra | 1.142 / 4.195 | 0.426 / 2.842 | 1378 / 502 | 38.888 / 43.918 |
| `synthetic_grid_30x30` | 900 节点 / 1740 边 | **A\*** *(默认)* | **0.406** / 4.710 | **0.130** / 4.481 | 280 / 86 | 38.888 / 43.918 |
| `synthetic_grid_30x30` | 900 节点 / 1740 边 | D\* Lite | 1.362 / 8.861 | 0.289 / 5.561 | 428 / **42** | 38.888 / 43.918 |

**基线洞察**：在 900 节点图上，Time-Weighted A\* 已将典型求解压缩到半毫秒级；D\* Lite 虽在重规划展开节点数上占优（`42` vs `86`），但受纯 Python 优先队列与 `rhs` 维护开销拖累，墙钟耗时仍慢于 A\*。若 2/18 Micron 官方地图规模达到 1,200–3,600 节点乃至更大栅格，仅靠欧氏距离下界的普通 A\* 会在大绕行、禁行区凹陷与多弯道厂区中展开大量无效状态——必须进行**结构级算法跃迁**。

### 2.2 客观复盘：为何不能直接照搬两大世界寻路大赛冠军方案？

| 国际顶级寻路赛事 | 经典冠军路线 | 在美光晶圆厂赛道上的不适配根因 | Yuki 的扬弃策略 |
|---|---|---|---|
| **GPPC**<br>（Grid-Based Path Planning Competition） | **JPS+BB**（Jump Point Search + Bounding Boxes）、**Contraction Hierarchies (CH)**、**Subgoal Graphs** | 1. JPS 强依赖**均匀无权八连通栅格**，一旦存在不同巷道限速、非均匀净宽、转角扫掠约束或物理平衡代价，对称性剪枝前提立即失效；<br>2. CH 与静态 BB 的重预处理结构在**突发动态封堵实时重规划**时会破坏捷径合法性，在线重建代价高昂。 | **放弃对称栅格假设与全域重捷径**；只吸收其“**图拓扑压缩 + 离线强启发预计算**”思想，改造成适配非均匀加权有向边图与动态加障的轻量结构。 |
| **League of Robot Runners**<br>（Amazon Robotics 仓储多机竞赛） | **PIBT**、**WPPL**（Windowed Parallel LNS）、**LaCAM\*** | 核心目标是解决**上千台同构机器人**的时空冲突消解（MAPF）与车队吞吐量调度；而美光赛道聚焦的是**3 类异构车型硬空间约束（净宽/扫掠/禁行区）下的单车精确最优路径 + Wait-vs-Detour 动态决策**，强套 MAPF 架构既偏题又引入不必要的时间维搜索负担。 | **不盲目堆叠多车 MAPF 调度器**（待 2/18 Briefing 通过 `Q-P0-03` 确认官方边界）；集中全部算力把单查询最优性与动态重规划速度做到极致。 |

### 2.3 Yuki 专属冠军级改造路线：Corridor-Contracted ALT A\* 架构

综合晶圆厂“**长直无分叉洁净室巷道 + 密集枢纽交叉口 + 3 类异构车型 + 局部突发动态封堵**”的典型物理结构，Yuki 在既有 `PlanningGraph` 基础上确立 **Corridor-Contracted ALT A\***（[`corridor_alt.py`](../planner/algorithms/corridor_alt.py)，已合入 `main`，对应 WBS `A8`）四大核心机制：

1. **按 3 类车型离线/启动期预剪枝（Per-Class Feasibility Pre-Pruning）**：
   - 在地图加载或服务启动阶段，针对 Micron Class A / B / C 分别执行一次性静态可行性剪枝（巷道净宽、禁行区多边形、转角扫掠包络），缓存各车型专属的紧凑可行子图；
   - 在线响应评委任意 `(start, goal)` 查询时，**零重复约束过滤开销**，搜索只在 100% 满足该车型硬约束的可通行子图上进行。
2. **晶圆厂走廊拓扑收缩与动态局部解包（Corridor Contraction + Local Unpacking）**：
   - 识别厂区拓扑中内部无分叉（入度/出度恒为 2 且非枢纽）的长直洁净室巷道链 $v_0 - v_1 - \dots - v_k$，将其压缩为连接两端枢纽的**宏边（Macro-Edge）**，预汇总该走廊的精确总长度、行驶耗时与物理平衡代价摘要；
   - 搜索阶段跨越整条长廊只需 1 次状态扩展，大幅压缩搜索图规模；
   - **动态敏捷机制**：当突发障碍落入某条走廊，或评委指定的 `start` / `goal` 恰好位于走廊内部节点时，**仅局部解包该条受影响走廊**恢复细粒度边，其余未受影响的数十条走廊仍保持收缩态——同时兼得“静态图大幅缩点”与“动态故障毫秒级局部修复”。
3. **动态安全 ALT 地标强启发式（Farthest-Point Landmarks + Triangle Inequality）**：
   - 在每类车型的静态可通行子图上，采用**最远点采样（Farthest-Point Sampling）**选取少量高覆盖地标集合 $L$（如 8–16 个分布在厂区外围与关键隔断两侧的地标），启动期为每个地标 $l \in L$ 预计算单源正/反向最短路表 $d(l, \cdot)$ 与 $d(\cdot, l)$；
   - 在线搜索时，由三角不等式给出远强于欧氏直线距离的紧致下界启发式：
     $$h_{\text{ALT}}(n, g) = \max\left(\frac{d_{\text{euclid}}(n, g)}{v_{\max}},\;\max_{l \in L}\max\big(d(l, g) - d(l, n),\; d(n, l) - d(g, l),\; 0\big)\right)$$
   - **核心数学性质（动态加障安全定理）**：晶圆厂突发障碍或临时降速只会**增大边权或删除边（绝不减小边权）**，因此变化后任意两点的新真实最短路满足 $d'(u, v) \ge d(u, v)$。原无障碍基线下计算的 $h_{\text{ALT}}(n, g)$ 对任意新增封堵**100% 保持可采纳性（Admissibility）与一致性（Consistency）**——不仅保证精确最优解不被破坏，而且**突发障碍出现时完全无需重算地标表！**
4. **2/18 Briefing 后按官方规模择机底层加速**：
   - 坚持“**先算法复杂度降维，后工程常数压榨**”顺序；
   - 2/18 获知官方真实地图规模后，若图规模达数千至数万节点，在验证 Corridor-ALT 展开节点数显著领先后，可进一步引入紧凑整数索引、`array` 连续内存布局或其他符合 OSI 规范的底层加速手段；
   - 官方地图上的耗时须在 2/18 之后实测，不得由下表的合成图外推。

### 2.4 Corridor-ALT 本地实测结果

命令 `python -m benchmarks.benchmark_speed_ace`，每图 100 次查询、每次重复 3 遍，`seed = 2027`，Intel Core i9-14900HX / Windows 11 / CPython 3.14.7。完整数据见 [`speed_ace.md`](../benchmarks/results/speed_ace.md)。加速比均相对 A\*：

| 地图（合成） | 节点 / 边 | 首次 P50：A\* / Corridor-ALT (ms) | 首次加速比 | 重规划 P50：A\* / Corridor-ALT (ms) | 重规划加速比 | 平均展开减少（首次 / 重规划） |
|---|---|---:|---:|---:|---:|---:|
| `sample_fab` | 21 / 32 | 0.0143 / 0.0311 | **0.46×** | 0.0163 / 0.0277 | **0.59×** | 51.9% / 58.9% |
| `medium_fab` | 98 / 143 | 0.0399 / 0.0473 | **0.84×** | 0.0374 / 0.0354 | **1.06×** | 68.8% / 83.1% |
| `synthetic_grid_30x30` | 900 / 1740 | 0.3202 / 0.1578 | **2.03×** | 0.1003 / 0.0902 | **1.11×** | 85.5% / 75.6% |
| `fab_1200` | 1174 / 1226 | 0.2893 / 0.0771 | **3.75×** | 0.2233 / 0.0581 | **3.84×** | 97.5% / 96.0% |
| `fab_3600` | 3638 / 3815 | 1.2284 / 0.1729 | **7.11×** | 0.4996 / 0.0924 | **5.41×** | 98.4% / 96.9% |

- **最优性**：每次查询的行驶时间与 Dijkstra 相差 < 1e-9 s，全部路线通过约束复检；封堵后无需重算地标表。
- **小图不领先**：同机连续三次运行，首次规划 P50 加速比在 `sample_fab` 为 0.42–0.46×，在 `medium_fab` 为 0.81–0.85×（模块交付时的另一次记录为 0.42× 与 0.76×），`fab_3600` 为 7.1–8.0×。默认算法仍为 A\*，最终选型待 `A7`。
- **合成图边界**：`fab_1200` / `fab_3600` 专为长巷道结构生成，是该算法的有利情形，不代表 Micron 官方布局；无走廊的 30×30 网格上重规划 P50 与 A\* 接近。
- **离线开销**：每图每车型构建一次走廊索引（`fab_3600` 为 39.2 ms），另需共享约束图（同图 2.2 s），均不计入求解耗时。
- **与设计的差异**：起终点或障碍位于走廊内部时，代码按位置计算剩余路段，并只重新汇总受影响的走廊，不需要真正解包；临时限速高于地图值时，地标下界会按比例缩小以保持可采纳。

---

## 三、「20% 硬件物理感知 4 层综合算法」架构全景

为了将实体晶圆搬运的真实工程痛点（精密晶圆盒防倾覆、防静电地坪打滑、定位漂移撞机台、扫描盲区突发碰撞）有机融合进纯软件寻路内核，Yuki 构建 **4 层硬件物理感知综合算法与闭环验证架构**（对应 WBS `A9`）：

```mermaid
flowchart TB
    subgraph L1["Layer 1: 高速图搜索与动态重规划底座 (Micron 3 类官方车型优先)"]
        G1["Per-Class 可通行子图与入边朝向状态图"]
        G2["Dijkstra / Time-Weighted A* / D* Lite / Heading-Aware A* / Corridor-ALT"]
        G3["风险感知 Wait-vs-Detour 实时决策器"]
        G1 --> G2 --> G3
    end

    subgraph L2["Layer 2: 硬件物理感知规划层 (Physics-Aware Planning Layer)"]
        P1["多车模块化编队参数化内核 (1x1 / 1x2 / 2x2 仿真扩展)"]
        P2["托盘绝对平衡与防滑综合代价 J = wt*T + wb*J_balance + ws*J_slip"]
        P3["地坪摩擦上界无滑速度约束 sqrt(a_lon^2 + a_lat^2) <= mu_eff * g"]
        P4["定位不确定度动态净距膨胀 c_eff = c_safe + 3*sigma_loc"]
    end

    subgraph L3["Layer 3: HOSMC 平衡控制与陀螺仪/轮速差检滑闭环 (纯软件仿真验证)"]
        C1["Super-Twisting 二阶高阶滑模平衡控制器 (对比 PID / 1阶 SMC)"]
        C2["编码器与陀螺仪角速度差检滑 delta_omega = omega_enc - omega_gyro"]
        C1 --> C2
    end

    subgraph L4["Layer 4: 激光/视觉扫描校准与预期线路 100% 锁轨护栏"]
        S1["轮速+IMU 航位推算 + 周期性 LiDAR/视觉标线校准 (压缩 sigma_loc)"]
        S2["前方扫描扇区 Scan Cone + 预期线路安全走廊硬护栏"]
        S1 --> S2
    end

    L1 -->|"下发候选时间/平衡最优走廊"| L2
    L2 -->|"物理可行速度剖面与参考轨迹"| L3
    L3 -->|"检滑触发: 降额 mu_eff 与高滑移惩罚反馈"| L2
    L3 -->|"动力学状态与跟踪响应"| L4
    L4 -->|"校准更新后的 sigma_loc 实时回传"| P4
    L4 -->|"前向扫描发现突发障碍: 平衡优先制动 / 触发重规划"| G3
```

### 3.1 Layer 1 · 高速图搜索与动态重规划底座

- **定位**：竞赛 70% 核心得分主阵地，100% 优先保障 Micron 3 类官方固定车型与现场任意起终点查询。
- **能力矩阵**：
  - 既有已合入模块：[`planner/graph.py`](../planner/graph.py) 入边朝向状态图、[`dijkstra.py`](../planner/algorithms/dijkstra.py)、[`astar.py`](../planner/algorithms/astar.py)、[`dstar_lite.py`](../planner/algorithms/dstar_lite.py)、[`heading_astar.py`](../planner/algorithms/heading_astar.py)、确定性 [`decision.py`](../planner/decision.py) 与三角分布风险决策 [`risk_decision.py`](../planner/risk_decision.py)；
  - 已合入 `main`：[`corridor_alt.py`](../planner/algorithms/corridor_alt.py)（走廊收缩 + 动态安全 ALT 地标启发式），可用 `--algo corridor_alt` 调用；
  - Sprint 4 新增：[`adaptive.py`](../planner/algorithms/adaptive.py) 按地图结构在 A\* 与 Corridor-ALT 之间选择，用 `--algo auto` 调用，默认算法仍为 A\*。

### 3.2 Layer 2 · 硬件物理感知规划层（Physics-Aware Planning Layer）

将真实 AMR 动力学与洁净室作业物理规律转化为**可计算、可切换、可解释**的规划约束与边权代价：

1. **多车模块化联动多场景搬运扩展**：
   - 同一参数化规划内核无缝兼容 `1×1`（单车窄道敏捷搬运）、`1×2`（双车联体托盘中大件搬运）与 `2×2`（四车重载矩阵纯仿真演示），证明约束引擎不仅适用于 Micron 3 类固定车型，还能泛化到可变编队整体包络与转角扫掠场景。
2. **托盘绝对平衡与防滑综合代价**：
   $$J = w_t T_{\text{travel}} + w_b J_{\text{balance}} + w_s J_{\text{slip}}$$
   - 其中 $T_{\text{travel}}$ 为行驶时间；$J_{\text{balance}}$ 惩罚弯道横向加速度 $a_{\text{lat}} = v^2 / R$、等效托盘倾角 $\phi_{\text{tilt}} = \arctan(a_{\text{lat}} / g)$ 与加减速冲击（Jerk）；$J_{\text{slip}}$ 惩罚接近地坪摩擦极限或已检出低摩擦异常的路段；
   - **双模式无损兼容**：当设置 $w_b = w_s = 0$ 时，规划目标严格退化为**极速官方基线模式**（与纯 ETA 口径 100% 等价）；开启 $w_b, w_s > 0$ 时进入**绝对平衡防滑模式**，评委可直观对比“省几秒但急弯大倾角”与“平稳护晶圆”的量化权衡。
3. **地坪摩擦系数 $\mu$ 无滑安全车速约束**：
   - 依据洁净室地坪有效摩擦系数上界 $\mu_{\text{eff}}$，强制切向加速度 $a_{\text{lon}}$ 与向心加速度 $a_{\text{lat}}$ 满足摩擦圆包络：
     $$\sqrt{a_{\text{lon}}^2 + a_{\text{lat}}^2} \le \mu_{\text{eff}} g$$
   - 由此推导出弯道与低摩擦区物理安全限速，并直接叠加至边有效速度上限 $v_{\text{eff}}(e)$，防止规划器输出“几何可行但物理必滑”的伪最优路线。
4. **定位不确定度动态净距膨胀**：
   $$c_{\text{eff}} = c_{\text{safe}} + 3\sigma_{\text{loc}}, \qquad W_{\text{req,eff}} = W_{\text{robot}} + 2 c_{\text{eff}}$$
   - 将当前估计的横向定位标准差 $\sigma_{\text{loc}}$ 按 $3\sigma$ 安全包络动态折算进走廊通宽与转角扫掠硬约束——定位不确定度升高时自动收紧窄巷准入，待校准收敛后再恢复窄巷通行能力。

### 3.3 Layer 3 · HOSMC 鲁棒平衡控制与陀螺仪/轮速差检滑闭环（Pure-Software Closed-Loop Verification）

全部在**纯软件动力学闭环仿真环境**中实现与验证，零实体硬件依赖：

- **Super-Twisting 二阶高阶滑模控制（HOSMC）**：
  - 针对晶圆托盘搬运对“抗加减速扰动 + 零高频微振（防晶圆盒震颤）”的双重严苛需求，选用 Super-Twisting 二阶滑模算法：在保留滑模变结构对载荷变化与地坪扰动强鲁棒性的同时，将不连续切换项移至控制量导数层，显著抑制一阶 SMC 的高频抖振（Chattering）并实现有限时间收敛。
- **编码器轮速与陀螺仪角速度差检滑机制**：
  $$\Delta\omega = \omega_{\text{enc}} - \omega_{\text{gyro}}$$
  - 正常无滑滚动时，由左右轮编码器差分推算的航向角速度 $\omega_{\text{enc}}$ 与机载陀螺仪实测角速度 $\omega_{\text{gyro}}$ 高度一致；当车轮驶入局部积液/低摩擦地坪发生打滑时，$|\Delta\omega|$ 在毫秒级显著越过残差阈值；
  - **闭环反馈机制**：检滑触发后即时对当前路段实施有效摩擦降额（$\mu_{\text{eff}} \downarrow$）并注入高滑移惩罚（$J_{\text{slip}} \uparrow$），反向推送给 Layer 2 规划层触发安全限速或绕行重规划。
- **纯软件三方对照实验设计（`PID vs 一阶 SMC vs Super-Twisting HOSMC`）**：
  - 在同一段含急弯、加减速阶跃与局部低摩擦扰动的晶圆厂路径上，横向记录三类控制器的**托盘峰值倾角、稳态高频抖振幅度、扰动恢复时间与路径跟踪横向误差**；
  - **实测结果**（默认种子）：PID / SMC / HOSMC 的峰值倾角为 0.356° / 0.077° / 0.064°，力矩总变差为 6.46 / 69.14 / 30.21 N·m，恢复时间为 0.960 / 0.075 / 0.080 s。HOSMC 的抖振低于 SMC，但力矩变化仍高于 PID；20 个种子下两种滑模的峰值倾角范围有重叠。

### 3.4 Layer 4 · 激光/视觉扫描校准与预期线路 100% 锁轨护栏（Scan Calibration & Expected-Route Corridor Guardrail）

- **周期性扫描校准压缩定位不确定度**：
  - 仿真轮速里程计 + IMU 航位推算的随里程累积漂移（$\sigma_{\text{loc}}$ 递增），叠加关键路口/巷道特征处的周期性 LiDAR / 视觉标线校准事件，将 $\sigma_{\text{loc}}$ 周期性压缩回安全区间，并实时联动 Layer 2 的 $c_{\text{eff}} = c_{\text{safe}} + 3\sigma_{\text{loc}}$ 动态净距膨胀。
- **前向扫描扇区（Scan Cone）与预期安全走廊硬护栏**：
  - 以 Layer 1–2 生成的已验证路径为中心，构造含安全净距包络的预期线路走廊（Expected-Route Safety Corridor）；
  - 沿途持续监测前向扫描扇区与横向偏移包络：
    1. 保证横向偏移严格收敛在预期走廊内，**禁行区与未扫描盲区 100% 零越界**；
    2. 一旦前向扫描扇区检测到未知突发障碍，在满足摩擦圆与托盘倾角上限的安全制动距离内执行**平衡优先平稳制动**，并无缝唤醒 Layer 1 的 `Wait-vs-Detour` 重规划器切换至已通过物理校验的备选预期走廊。

---

### 3.5 当前实现边界与实测（含 Sprint 4）

本章描述目标架构。以下内容**尚未实现**，对外介绍时不得说成已完成：

- 滑移代价 $w_s J_{\text{slip}}$ 与合成摩擦圆约束没有写入寻路；[`hardware_dynamics.py`](../planner/hardware_dynamics.py) 计算弯道限速，并在检滑后降低建议车速。
- 检滑报警不会自动触发绕行；HOSMC 控制器没有接入规划流程。
- 护栏与 `Wait-vs-Detour` 的联动只存在于下述软件耦合流程，且只在路口静止时派发新路线；CLI、本地接口与网页都没有接入。
- 平衡代价在独立的 [`balance_planner.py`](../planner/balance_planner.py) 中，默认 A\* 不使用；Jerk 与 `2×2` 转向同步动力学未建模。

**Sprint 4 已实现**（均为纯软件，参数为占位值）：

- [`coupled_pipeline.py`](../planner/coupled_pipeline.py)：耦合编队、平衡规划、定位不确定度、走廊护栏与等待/绕行决策；净距按 $c_{\text{safe}} + 3\sigma_{\text{loc}}$ 更新后重新选路。9 项端到端测试通过。
- [`adaptive.py`](../planner/algorithms/adaptive.py)：大图热查询首次 P50 为 A\* 的 10.36×（整合后复测 9.26×）；密集网格高 3.05%，中、大图冷启动慢于 A\*。
- [`hil_protocol.py`](../planner/hil_protocol.py)：软件协议层与故障注入测试，49 项通过；未连接真实硬件，不代表硬件在环验证或安全认证。
- [`geometry_envelope.py`](../planner/geometry_envelope.py)：直角弯净宽与抗倾覆限速，31 项测试通过；未接入规划器，限速须与打滑限速取较小值。

| 模块 | 实测结果（合成场景，软件仿真） |
|---|---|
| [`balance_planner.py`](../planner/balance_planner.py) | `sample_fab` `S1→M2`：时间 +12.6%，峰值等效倾角 8.70° → 2.04°；`medium_fab` `A01→T08BC`：时间 +4.8%，倾角降幅相同 |
| [`corridor_guard.py`](../planner/corridor_guard.py) | 0.8 m/s、障碍在 2.0 m 外出现：停车后剩余 0.34 m，50 帧全部在线；障碍直接闯入车体包络时在线率 75% |
| [`sensor_fusion.py`](../planner/sensor_fusion.py) | 打滑后 70 ms 报警；真实在线率由仅轮速的 36.9% 升至 100%，最大真实偏移由 2.611 m 降至 0.006 m（20 个种子最差 0.011 m） |

复现命令 `python -m benchmarks.signature_metrics`，完整论证见 [`signature-differentiators.md`](reports/signature-differentiators.md)。标题中的“100% 锁轨”只是设计目标；上述仿真结果不构成实机安全保证。

---

## 四、项目边界与开源合规规范

### 4.1 原创竞赛增量 vs 历史参考底座边界

为确保评委对团队原创贡献一目了然，同时杜绝任何外部私有信息耦合，仓库资产严格划分两条边界：

| 归属类别 | 覆盖范围 | 定位与红线 |
|---|---|---|
| **NAISC 2027 比赛原创增量** | `planner/` 核心规划器与轻量桥接、`configs/` 地图/车型/场景、`benchmarks/` 隔离测速基准、`tests/` 自动化测试、`simulation/index.html` 离线可视化，以及全部美光赛道技术企划、WBS、架构、分析与答辩文档 | **100% 为 NAISC 2027 竞赛全新设计与编写**，独立支撑全部 8 项官方交付物 |
| **历史参考底盘资料** | `hardware/`（既有机械 CAD 离线查看器与板卡评审记录）、`firmware/`（早期固件编译验证参考）、`docs/方案企划.md`、`docs/V2.1改板建议.md`、`docs/protocol/README.md` | **仅作可选模块化底盘 / ROS 2 扩展演示层的历史参考素材**；明确**不投入比赛主精力搭建实机**，与核心软件零运行耦合 |

- **隐私与洁净仓库红线**：仓库任意新增文档、代码与配置中，**严禁出现任何外部私有项目名称或本机绝对路径**；涉及实体底盘扩展时，统一表述为“可选模块化底盘 / ROS 2 扩展演示层”或“历史参考底盘资料”。

### 4.2 零依赖与 OSI 开源许可合规红线

- **零外部运行时依赖**：
  - Python 核心求解器、基准与测试保持 **100% Python 3.11+ 标准库零第三方包依赖**（PSF License，OSI 认可，无商用限制）；
  - 前端可视化 [`simulation/index.html`](../simulation/index.html) 保持**零外部 CDN、零远程脚本/样式链接**，完全单机离线运行（已由 [`.github/workflows/ci.yml`](../.github/workflows/ci.yml) 在每次提交自动断言校验）。
- **OSI 无商用限制许可**：
  - 严禁混入 GPL / AGPL / CC-BY-NC 或任何带有商业使用限制的第三方库、字体、图标或模型资产；
  - 保留上游 MIT 参考声明 [`licenses/mini-wheel-foot-robot-MIT.txt`](../licenses/mini-wheel-foot-robot-MIT.txt)；
  - **根目录 `LICENSE` 状态（WBS `E2`）**：仓库合规审计报告 [`license-and-compliance-audit.md`](license-and-compliance-audit.md) 已完成，根目录正式 `LICENSE` 文件待**马总**在 **`MIT`** 或 **`Apache-2.0`** 中二选一拍板后落盘。

---

## 五、研发推进节奏与工程协作约定

### 5.1 全周期阶段门控路线图

| 阶段 | 时间窗口 | 核心目标与官方节点 | 阶段硬门控（Exit Gate） |
|---|---|---|---|
| **已达成基线** | 已合入 `main @ 9bef141` | **Phase 1 v0.1 + v0.2 全量合拢**：纯 Python 核心规划器（Dijkstra / A\* / D\* Lite / Heading-Aware A\* / Wait-vs-Detour + 风险决策原型）、可选轻量桥接（`planner/server.py`）、评委可解释性 Web UI、113 项单测全绿、前后端联调 735/735 一致、CI 与 GitHub Pages 双绿、D1–D4 起步文档、合规审计与双语 README | 已达成，作为初始开发基线（当时 113 项单测；当前最新为 288 项） |
| **并行攻坚冲刺** | **Now – 2027-02-17**<br>（含 **2027-02-07 12:00 SGT 官方报名硬截止**，最迟 **2/10** 录取通知） | 1. 最高优先闭环 `E3` 官方报名与 `E2` 根 `LICENSE` 落盘；<br>2. `A8` Corridor-ALT 与大图基准（已合入 `main`）；<br>3. `A9` 三大特色与 Phase 2 仿真（已合入 `main`），Sprint 4 六条工作线（已完成整合）；<br>4. 全队在 2/15 前审阅定稿 [`briefing-questions-2027-02-18.md`](briefing-questions-2027-02-18.md) | 完成报名与根许可；`A8`/`A9` 实测数据回填并通过 CI 全绿；带齐 2/18 提问清单参会 |
| **官方说明会解构** | **2027-02-18** | **Micron Challenge Briefing**：获取官方地图格式、3 类正式机器人规格、附加约束与评测口径，48 小时内重排节点（`E5`） | 产出说明会纪要，启动非侵入式官方适配器 `B4` |
| **官方规格冻结** | **2027-02-19 – 2027-03-28** | 官方地图与 3 类正式车型全量适配（`B4`、`A6`、`C4`），跑通官方基准（`B5`），完成首版终稿报告（`D5`）与首轮干净环境盲测（`B6`） | **2027-03-28 冻结可提交软件 v1.0**（官方 3 类车型与任意起终点 100% 跑通） |
| **压测定型与加演门控** | **2027-03-29 – 2027-05-09** | 决赛主求解器最终调优定型（`A7`）、终版耗时冻结（`B5`）、离线单机包（`C5`）；仅在余力下推进可选加演 `F1`–`F3` | **2027-05-09 完成性能优化定型与 F 类可选展示最终 Go/No-Go 决策**（不稳即切纯仿真/3D 查看器） |
| **决赛冲刺与现场评测** | **2027-05-10 – 2027-05-29**<br>（官方决赛：**2027-05-28~29**） | 录屏兜底素材（`C6`）、终版交付报告（`D5`）、英文 Pitch Deck 与 Q&A 彩排（`D6`）、主备机双机冷启动盲测（`B6`）、Git Release 冻结（`E5`） | 代码、基准 CSV、技术报告与 PPT 全部数字 100% 一致；双机飞行模式冷启动零故障 |

### 5.2 团队 Git 与工程协作约定

1. **常规单线推进**：小步修复、文档同步与单点优化在本地验证通过后直接有序推进 `main`，保持 `main` 始终可运行、测试全绿、Pages 渲染正常。
2. **多路并行隔离**：同时开发多个大模块（如 `A8` 寻路王牌、`A9` 物理闭环、大型文档沉淀）时，采用临时独立分支与独立工作区，并约定**严格文件白名单隔离**，避免交叉修改核心公共文件引发冲突；完成后经统一评审与 CI 全绿后再合并入 `main`。
3. **数据溯源与零幻觉铁律**：文档与幻灯片中引用的全部耗时、展开数与通过率数字，必须来自仓库可一键复跑的脚本实测产出；未合拢实测的新算法性能指标一律明确标为“设计目标 / 待实测回填”。
4. **站内链接与卫生检查**：合入 `main` 前须确认零死链、零尾随空白（`git diff --check` 零警告）、零外部 CDN 链接及零本机绝对路径残留。

---

## 六、仓库文档地图（导航索引表）

> 按“顶层企划 → 任务分工 → 架构与算法设计 → 专项技术报告 → 2/18 提问与答辩 → 合规与基准 → 历史参考底盘资料”顺序排列。仅对仓库中真实存在的文件建立相对链接；规划中的文件以行内代码加状态标注，保证全站零死链。

| 阅读顺序 | 类别 | 文档 / 路径 | 状态 | 核心用途与对应交付物 |
|---:|---|---|---|---|
| 1 | 顶层入口 | [`README.md`](../README.md) · [`README.en.md`](../README.en.md) | 已合入 `main` | 项目中英双语总览、快速上手、实测摘要与交付物映射 |
| 2 | 最高纲领 | [`NAISC-2027-Micron-项目总企划与技术路线.md`](NAISC-2027-Micron-项目总企划与技术路线.md) | 本文档 | 70/20/10 铁律、Corridor-ALT 寻路路线、4 层物理闭环与协作总纲 |
| 3 | 任务分工 | [`NAISC-2027-Micron-任务拆解与分工清单.md`](NAISC-2027-Micron-任务拆解与分工清单.md) | 已同步升级 | A–F 类全周期 WBS（含 `A8` / `A9`）、认领表与时间轴路线图 |
| 4 | 参赛周计划 | [`NAISC-2027-Micron-开发计划.md`](NAISC-2027-Micron-开发计划.md) | 已合入 `main` | 2026-12 至 2027-05 内部周排期与可选 ROS 2 / 底盘阶段验收 |
| 5 | 架构与数据流 | [`architecture-and-dataflow.md`](architecture-and-dataflow.md) | 已合入 `main` | 端到端数据流、状态图设计、接口 Schema 与官方适配器扩展点（交付物 `#1`） |
| 6 | 算法扩展 | [`design/algorithm-extensions.md`](design/algorithm-extensions.md) | 已合入 `main` | `A5` 航向 A\* 与三角分布清障风险加权决策设计及微基准（交付物 `#3`, `#6`, `#7`） |
| 7 | 三大特色论证 | [`reports/signature-differentiators.md`](reports/signature-differentiators.md) | 已合入 `main` | 多车编队、托盘平衡与走廊护栏的模型、实现边界与仿真实测 |
| 7a | 技术白皮书 | [`reports/hardware-aware-closed-loop.md`](reports/hardware-aware-closed-loop.md) | Sprint 4 已整合 | 四层架构、实测数据、实现边界与评委问答 |
| 8 | 空间约束报告 | [`reports/spatial-constraints-analysis.md`](reports/spatial-constraints-analysis.md) | 已合入 `main` | 净宽/禁行区/转角扫掠公式与“几何最短路被拒”复现案例（交付物 `#6`） |
| 9 | 障碍决策报告 | [`reports/obstacle-decision-analysis.md`](reports/obstacle-decision-analysis.md) | 已合入 `main` | Wait-vs-Detour ETA 模型、临界清障时间与敏感性分析（交付物 `#7`） |
| 10 | 能力与局限 | [`reports/system-overview-and-limitations.md`](reports/system-overview-and-limitations.md) | 已合入 `main` | 系统能力矩阵、技术栈、占位数据清单与已知局限 L1–L8（交付物 `#8`） |
| 11 | 2/18 说明会 | [`briefing-questions-2027-02-18.md`](briefing-questions-2027-02-18.md) | 已合入 `main` | 2027-02-18 Micron Challenge Briefing 分级（P0/P1/P2）中英现场必问清单 |
| 12 | 决赛答辩 | [`presentation/outline.md`](presentation/outline.md) | 已合入 `main` | 英文决赛 Pitch Deck 逐页骨架与 7/10/12 分钟弹性时间编排（交付物 `#1`） |
| 13 | 实测基准 | [`benchmarks/results/latest.md`](../benchmarks/results/latest.md) · [`speed_ace.md`](../benchmarks/results/speed_ace.md) | 已合入 `main` | 三算法 P50/P100 基线与 Corridor-ALT 大图对比（交付物 `#3`, `#5`） |
| 14 | 开源合规 | [`license-and-compliance-audit.md`](license-and-compliance-audit.md) | 已合入 `main` | 零依赖验证、隐私边界扫描与 OSI 许可合规审计（根 `LICENSE` `[待马总拍板后落盘]`） |
| 15 | 终版交付报告 | `docs/reports/NAISC-2027-Micron-Final-Report.md` | `[规划中]` | 2/18 官方题包接入并冻结实测数据后的正式交付总报告（WBS `D5`） |
| 16 | 官方条款追踪 | `docs/micron-requirements-traceability.md` | `[规划中]` | 2/18 Briefing 后“官方条款 → 测试用例”追踪矩阵（WBS `B4`） |
| 17 | 历史底盘参考 | [`方案企划.md`](方案企划.md) · [`V2.1改板建议.md`](V2.1改板建议.md) · [`protocol/README.md`](protocol/README.md) | 历史参考留档 | 可选模块化底盘历史企划、板卡评审与通信草案（不参与竞赛软件主线依赖） |
