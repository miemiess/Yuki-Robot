# 障碍处理 Wait-vs-Detour 与清障时间敏感性分析报告 | Obstacle Handling & Clearing-Time Sensitivity Analysis

> **对应官方交付物**：Deliverable `#7`（Obstacle Handling Analysis: Detour vs. Wait Scenarios & Assumed Clearing Times）并衔接 Deliverable `#3` / `#5`（实时重规划性能）· **WBS 编号**：`D3`<br>
> **验证基线**：[`planner/decision.py`](../../planner/decision.py) · [`configs/scenarios/wait_vs_detour.json`](../../configs/scenarios/wait_vs_detour.json) · [`benchmarks/results/latest.md`](../../benchmarks/results/latest.md) · [`benchmarks/results/latest.json`](../../benchmarks/results/latest.json)<br>
> **占位与假设声明**：本文引用的地图（`sample_fab.json`、`synthetic_grid_30x30`）、3 类 Micron 占位车型及场景清障时间（如 `8 s`、`45 s`）均为 **2027-02-18 Micron Briefing 前的合成占位参数与显式场景假设**；官方题包发布后将以正式口径复跑更新（WBS `B5` / `D5`）。

---

## 1. Wait-vs-Detour ETA 决策模型与临界清障时间推导 | Decision Model & Break-Even Formula

当正在执行任务的 AMR 位于节点 $s$（携带入边朝向 `arrived_from`），前方规划路线上的路段出现突发障碍（如临时物料卸载、设备维护或短暂交会拥堵）时，盲目绕行未必最优——若绕行需经过低速服务旁路或大尺度折返，短时间原地等待反而能够更早到达目标工位 $g$。

Yuki 在 [`planner/decision.py`](../../planner/decision.py) 中以**预计到达时间（Estimated Time of Arrival, ETA）最小化**为统一目标建立量化决策模型。

### 1.1 单障碍场景数学推导

设机器人当前按封堵前最优路线从 $s$ 抵达 $g$ 的剩余行驶时间为 $T_{\text{direct\_remaining}}$，突发障碍的预计清障时间为 $T_{\text{clear}} \in [0, +\infty]$（未知清障记为 $+\infty$），完全避开封堵后的最优可行绕行耗时为 $T_{\text{detour}}$（无可行绕行记为 $+\infty$）。两种候选策略的总 ETA 为：

$$T_{\text{wait}} = T_{\text{direct\_remaining}} + T_{\text{clear}}, \qquad T_{\text{detour}} = T_{\text{replan\_alternate}}$$

令 $T_{\text{wait}} = T_{\text{detour}}$，即可解析得到**临界清障时间（Break-Even Clearing Time）** $T_{\text{clear}}^*$：

$$T_{\text{clear}}^* = T_{\text{detour}} - T_{\text{direct\_remaining}} \quad (\text{仅当存在可行绕行路线时定义})$$

### 1.2 多障碍并发的通用化处理

实际代码中 `decide()` 支持一次注入多条封堵边 $\{(e_k, t_k)\}$：

1. 首先将全部封堵边耗时临时置为 `inf`，调用 `planner.replan(clearing_edges)` 得到完全避让的绕行解 `detour`（耗时 $T_{\text{detour}}$）；
2. 将所有有限清障时间 $t \in \{t_k < \infty\}$ 按升序遍历，依次恢复在时刻 $t$ 前已恢复通行的边并调用 `replan()`，计算“原地等待 $t$ 秒后沿当时可用路网行驶”的总 ETA $t + T_{\text{option}}(t)$，取最小值作为最优等待方案 `(wait_route, t_clear, t_wait)`；
3. 在 `finally` 块中无条件恢复 `graph.time[]` 原始边权，保证 `decide()` 对共享图零副作用。

### 1.3 决策优先级、假设前提与边界条件

| 前提 / 边界情况 | 代码实现逻辑（[`planner/decision.py`](../../planner/decision.py)） | 工程语义说明 |
|---|---|---|
| **清障时间假设** | $T_{\text{clear}}$ 作为显式确定性场景输入；缺省 / `null` 视为 `math.inf` | 保守假设：机器人在等待期间保持静止，直到该障碍在 $T_{\text{clear}}$ 时刻完全清障后才起步 |
| **封堵未命中当前路线** | `not (on_route & clearing.keys())` → 返回 **`CONTINUE`** | 避免对无关通道波动做无效重规划，保持原路线与原 ETA |
| **安全停靠前提（`safe_hold`）** | 检查 `can_hold = map.nodes[start].safe_hold` | 仅当当前节点允许安全停靠时才允许选择 `WAIT`；若位于窄巷口等禁停节点（如 `M2`/`M3` 设置 `safe_hold: false`），则 `t_wait` 记为 `inf`，禁止原地等待 |
| **临界相等（$T_{\text{clear}} = T_{\text{clear}}^*$）** | 判据为 `t_wait <= t_detour` → 倾向 **`WAIT`** | 当等待与绕行 ETA 恰好相等时，选择原地等待可避免额外行驶里程与低速旁路转向风险 |
| **清障时间未知 + 有可行绕行** | $T_{\text{wait}} = \infty > T_{\text{detour}}$ → 返回 **`DETOUR`** | 在无可靠恢复时间承诺时，优先走确定可达的绕行路径 |
| **无可行绕行 + 清障未知或不可停靠** | 返回 **`SAFE_HOLD`**，并调用 `_nearest_hold()` 搜索最近 `safe_hold=true` 节点 | 显式上报异常与最近安全停靠点，绝不输出违规或死等在禁停区的危险方案 |

---

## 2. 典型对比场景实测表 | Measured Wait-vs-Detour Scenarios

基准场景定义于 [`configs/scenarios/wait_vs_detour.json`](../../configs/scenarios/wait_vs_detour.json)，测试环境为 `sample_fab.json`，使用 `class_b`（直行净宽 `1.20 m`，最高车速 `1.20 m/s`）从南侧决策点 `A2`（带停靠湾 `safe_hold: true`，入边 `arrived_from: A1`）前往南侧机台 `G1`：

- **封堵前原路线**：`A2 → A3 → A4 → G1`（3 段 `8 m` 主干道，共 `24.00 m`；边限速 `1.50 m/s`，受车速上限截断按 `1.20 m/s` 行驶，$T_{\text{direct}} = 24.00 / 1.20 = \mathbf{20.00\text{ s}}$）。
- **服务旁路绕行路线**：`A2 → P1 → P2 → A3 → A4 → G1`（旁路段 `A2-P1-P2-A3` 长 `4 + 8 + 4 = 16.00 m`，巷道宽 `2.20 m`、限速 `0.60 m/s`，耗时 `26.67 s`；后段 `A3-A4-G1` 长 `16.00 m @ 1.20 m/s`，耗时 `13.33 s`；合计距离 **`32.00 m`**，$T_{\text{detour}} = \mathbf{40.00\text{ s}}$）。
- **临界清障时间**：$T_{\text{clear}}^* = 40.00 - 20.00 = \mathbf{20.00\text{ s}}$。

下表汇总官方场景及关键边界实测结果（所有数值直接来自 `planner.decision.decide()` 与 [`benchmarks/results/latest.json`](../../benchmarks/results/latest.json)）：

| 场景名称 | 车型与起终点 | 封堵边与假设 $T_{\text{clear}}$ | $T_{\text{direct}}$ (s) | $T_{\text{wait}}$ (s) | $T_{\text{detour}}$ (s) | $T_{\text{clear}}^*$ (s) | 最终决策 | 最终 ETA (s) | 采纳路线 / 停靠点 |
|---|---|---|---:|---:|---:|---:|---|---:|---|
| `short_clearing_wait` | `class_b`, `A2→G1` | `A2-A3` (`8 s`) | `20.00` | `28.00` | `40.00` | `20.00` | **`WAIT`** | **`28.00`** | `A2→A3→A4→G1`（停靠 `A2`） |
| 临界点边界 *(实测验证)* | `class_b`, `A2→G1` | `A2-A3` (`20 s`) | `20.00` | `40.00` | `40.00` | `20.00` | **`WAIT`** | **`40.00`** | `A2→A3→A4→G1`（停靠 `A2`） |
| `long_clearing_detour` | `class_b`, `A2→G1` | `A2-A3` (`45 s`) | `20.00` | `65.00` | `40.00` | `20.00` | **`DETOUR`** | **`40.00`** | `A2→P1→P2→A3→A4→G1` |
| 清障未知单边封堵 *(实测)* | `class_b`, `A2→G1` | `A2-A3` (`null`) | `20.00` | `∞` | `40.00` | `20.00` | **`DETOUR`** | **`40.00`** | `A2→P1→P2→A3→A4→G1` |
| `all_blocked_safe_hold` | `class_b`, `A2→G1` | `A2-A3`, `P1-P2`, `M2-M3`, `N2-N3` (均 `null`) | `20.00` | `∞` | `∞` | 无定义 | **`SAFE_HOLD`** | `∞` | 无可行路（安全停靠 `A2`） |
| 禁停节点强绕 *(实测验证)* | `class_b`, `M2→G2` (`arrived_from=M1`) | `M2-M3` (`5 s`) | `26.00` | `∞` *(禁停)* | `36.67` | `10.67` | **`DETOUR`** | **`36.67`** | `M2→N2→N3→N4→G4→G2` |

> **亮点边界说明（禁停节点 `M2`）**：在最后一行中，尽管假设清障时间 `5.00 s` 远小于临界值 `10.67 s`，但由于 `M2` 被地图标注为 `"safe_hold": false`（窄捷径入口不得占道停靠），决策器拒绝原地等待并果断下发 `DETOUR`，避免引发通道级联死锁。

---

## 3. 清障时间敏感性分析 | Clearing-Time Sensitivity Analysis

### 3.1 `class_b`（`A2 → G1`，封堵 `A2-A3`）决策反转梯度表

固定车型 `class_b`、起终点 `A2 → G1`（`arrived_from=A1`），扫描假设清障时间 $T_{\text{clear}}$ 从 `0 s` 至 `60 s` 及 `unknown`（`None`）：

| 假设清障时间 $T_{\text{clear}}$ | 等待 ETA $T_{\text{wait}}$ (s) | 绕行 ETA $T_{\text{detour}}$ (s) | 相对临界值 $\Delta = T_{\text{clear}} - T_{\text{clear}}^*$ | 推荐决策 | 最终 ETA (s) | 相比另一策略节省时间 (s) |
|---:|---:|---:|---:|---|---:|---:|
| `0.0 s` | `20.00` | `40.00` | `-20.0 s` | `WAIT` | `20.00` | 省 `20.00` |
| `5.0 s` | `25.00` | `40.00` | `-15.0 s` | `WAIT` | `25.00` | 省 `15.00` |
| **`8.0 s`** *(场景预设)* | **`28.00`** | `40.00` | `-12.0 s` | **`WAIT`** | **`28.00`** | 省 **`12.00`** |
| `15.0 s` | `35.00` | `40.00` | `-5.0 s` | `WAIT` | `35.00` | 省 `5.00` |
| **`20.0 s`** *(精确临界点 $T_{\text{clear}}^*$)* | **`40.00`** | **`40.00`** | **`0.0 s`** | **`WAIT`** *(临界平局优先等待)* | **`40.00`** | `0.00` |
| `20.1 s` *(反转点)* | `40.10` | `40.00` | `+0.1 s` | **`DETOUR`** | `40.00` | 省 `0.10` |
| `30.0 s` | `50.00` | `40.00` | `+10.0 s` | `DETOUR` | `40.00` | 省 `10.00` |
| **`45.0 s`** *(场景预设)* | `65.00` | **`40.00`** | `+25.0 s` | **`DETOUR`** | **`40.00`** | 省 **`25.00`** |
| `60.0 s` | `80.00` | `40.00` | `+40.0 s` | `DETOUR` | `40.00` | 省 `40.00` |
| `unknown` (`None`) | `∞` | `40.00` | `+∞` | **`DETOUR`** | `40.00` | 避免无限期阻塞 |

**决策区间结论**：
- **等待占优区** $T_{\text{clear}} \in [0,\; 20.0\text{ s}]$：总 ETA 随清障时间线性增长 $T_{\text{wait}} = 20 + T_{\text{clear}}$，但始终不晚于绕行；
- **绕行占优区** $T_{\text{clear}} \in (20.0\text{ s},\; +\infty) \cup \{\text{unknown}\}$：总 ETA 被低速服务旁路严格锁定为常数 `40.00 s`，对上游清障延误免疫。

### 3.2 跨车型临界清障时间对比（空间约束与决策的耦合效应）

同一处主干道封堵（`A2-A3`，`A2 → G1`，`arrived_from=A1`），不同车型的临界清障时间 $T_{\text{clear}}^*$ 存在剧烈差异，充分展示了**空间约束引擎与动态障碍决策的深度耦合**：

| 车型 ID | 原主干道耗时 $T_{\text{direct}}$ (s) | 绕行耗时 $T_{\text{detour}}$ (s) | 临界清障时间 $T_{\text{clear}}^*$ (s) | 绕行路线 | 耦合机制解释 |
|---|---:|---:|---:|---|---|
| `class_a` | `16.00` | `37.33` | **`21.33`** | `A2→P1→P2→A3→A4→G1` | 走 `2.20 m` 服务旁路；因主干道满速 `1.50 m/s`，原路极快 |
| `class_b` | `20.00` | `40.00` | **`20.00`** | `A2→P1→P2→A3→A4→G1` | 走 `2.20 m` 服务旁路（扫掠 `1.844 m ≤ 2.20 m` 合法） |
| `class_c` | `30.00` | `95.00` | **`65.00`** | `A2→A1→M1→N1→N2→N3→M3→M4→A4→G1` | 扫掠直径 `2.843 m > 2.20 m` **无法拐入服务旁路**，被迫折返绕走北环，因此等待容忍度高达 `65.00 s`！ |
| `yuki_1x1` | `20.00` | `40.00` | **`20.00`** | `A2→P1→P2→A3→A4→G1` | 与 `class_b` 具备相同的车速与旁路通行能力 |
| `yuki_1x2` | `22.86` | `72.38` | **`49.52`** | `A2→A1→M1→N1→N2→N3→N4→G4→G2→G1` | 编队直行净宽 `2.30 m > 2.20 m` 被服务旁路拒收，须绕行 `3.40 m` 外环干道 |

---

## 4. 动态重规划算法实时性能衔接 | Real-Time Replanning Compute Performance

为评估突发障碍出现后的现场计算速度，下表直接引用仓库真实基准测试结果（[`benchmarks/results/latest.md`](../../benchmarks/results/latest.md) 与 [`latest.json`](../../benchmarks/results/latest.json)）：
- **测试环境**：`Intel(R) Core(TM) i9-14900HX`（32 逻辑核），`Windows-11-10.0.26300-SP0`，`CPython 3.14.7`
- **基准命令**：`python -m benchmarks.run_all --runs 100 --seed 2027`（20 次预热后记录 `N = 100` 次独立查询，严格仅统计 `time.perf_counter_ns()` 纯搜索与路径提取耗时）

### 4.1 障碍决策核心场景重规划耗时（`sample_fab`，100 次重复）

| 场景 | 算法 | 决策 | Initial P50 / P100 (ms) | Replan P50 / P100 (ms) | Expanded P50（首算 / 重算） |
|---|---|---|---:|---:|---:|
| `short_clearing_wait` (`8 s`) | Dijkstra | `WAIT` | `0.013` / `0.202` | `0.025` / `0.203` | `16` / `40` |
| `short_clearing_wait` (`8 s`) | A\* | `WAIT` | `0.010` / `0.079` | `0.014` / `0.065` | `4` / `9` |
| `short_clearing_wait` (`8 s`) | D\* Lite | `WAIT` | `0.036` / `0.050` | `0.049` / `0.197` | `10` / `18` |
| `long_clearing_detour` (`45 s`) | Dijkstra | `DETOUR` | `0.013` / `0.049` | `0.024` / `0.147` | `16` / `40` |
| `long_clearing_detour` (`45 s`) | A\* | `DETOUR` | `0.009` / `0.083` | `0.014` / `0.021` | `4` / `9` |
| `long_clearing_detour` (`45 s`) | D\* Lite | `DETOUR` | `0.035` / `0.063` | `0.049` / `0.167` | `10` / `18` |
| `all_blocked_safe_hold` | Dijkstra | `SAFE_HOLD` | `0.013` / `0.021` | `0.015` / `0.152` | `16` / `26` |
| `all_blocked_safe_hold` | A\* | `SAFE_HOLD` | `0.010` / `0.016` | `0.023` / `0.054` | `4` / `26` |
| `all_blocked_safe_hold` | D\* Lite | `SAFE_HOLD` | `0.035` / `0.056` | `0.057` / `0.114` | `10` / `21` |

### 4.2 随机起终点 + 实时障碍重规划性能对比（21 节点图 vs 900 节点网格）

| 测试地图 | 规模（节点 / 边） | 算法 | $N$ | Initial P50 / P100 (ms) | Replan P50 / P100 (ms) | Expanded P50（首算 / 重算） | 封堵后无解次数 |
|---|---|---|---:|---:|---:|---:|---:|
| `sample_fab` *(合成)* | 21 / 32 | Dijkstra | 100 | `0.014` / `0.113` | `0.019` / `0.035` | `18` / `30` | 3 |
| `sample_fab` *(合成)* | 21 / 32 | **A\*** | 100 | **`0.011`** / `0.080` | **`0.016`** / `0.055` | `5` / `11` | 3 |
| `sample_fab` *(合成)* | 21 / 32 | D\* Lite | 100 | `0.043` / `0.132` | `0.088` / `2.090` | `11` / `16` | 3 |
| `synthetic_grid_30x30` *(合成)* | 900 / 1740 | Dijkstra | 100 | `1.142` / `4.195` | `0.426` / `2.842` | `1378` / `502` | 1 |
| `synthetic_grid_30x30` *(合成)* | 900 / 1740 | **A\*** | 100 | **`0.406`** / `4.710` | **`0.130`** / `4.481` | `280` / `86` | 1 |
| `synthetic_grid_30x30` *(合成)* | 900 / 1740 | **D\* Lite** | 100 | `1.362` / `8.861` | `0.289` / `5.561` | `428` / **`42`** | 1 |

> 注：每图每车型一次的约束状态图预计算耗时不计入上述求解时间：`sample_fab` 为 P50 `3.233 ms` / P100 `5.956 ms`，`synthetic_grid_30x30` 为 P50 `38.888 ms` / P100 `43.918 ms`。

### 4.3 实测现象剖析：为何 A\* 当前 P50 最快，而 D\* Lite 展开更少却更慢？

1. **A\* 在随机查询下 P50 最快**：在 900 节点网格上，A\* 首次规划 P50 仅 `0.406 ms`（较 Dijkstra `1.142 ms` 快 **2.8×**），重规划 P50 仅 `0.130 ms`（较 Dijkstra `0.426 ms` 快 **3.3×**），核心循环 [`best_first()`](../../planner/algorithms/dijkstra.py) 极其紧凑，仅操作扁平整数列表与 `bytearray` 标记位。
2. **D\* Lite 在 900 节点图上展开状态最少，但 Python 常数开销更高**：如上表所示，在 900 节点网格重规划中，D\* Lite 的 P50 展开状态数仅 **42**（不足 A\* **86** 的一半、仅为 Dijkstra **502** 的 **8.4%**），证明其局部增量树修复在算法复杂度上完全生效；但墙钟耗时仍为 `0.289 ms`（高于 A\* 的 `0.130 ms`），原因在于纯 Python 实现中每次状态修复都需要维护双元组键 `(k1, k2)`、字典 `queued` 惰性过期检查、`_key()` / `_recompute()` 函数调用及反向前驱遍历，单状态解释器常数开销显著高于扁平 A\*。
3. **后续优化与定型路线（WBS `A7`）**：当前 v0.1 依据实测证据默认选用 `--algo astar`；2/18 拿到官方地图后，若地图规模进一步放大（例如数千至数万节点）或单任务连续发生高频局部障碍，将针对 D\* Lite 内联键计算、用索引数组替代 `queued` 字典并复测对比，最终以官方地图实测 P50/P100 拍板决赛主算法。

---

## 5. 一键复现命令 | Reproducibility Commands

```bash
# 1. 短时封堵（8 s）-> WAIT
python -m planner.cli --robot class_b --start A2 --goal G1 --arrived-from A1 --block-edge A2-A3 --clearing-time 8 --lang zh

# 2. 临界边界（20 s）-> WAIT vs 超过临界值（20.1 s）-> DETOUR
python -m planner.cli --robot class_b --start A2 --goal G1 --arrived-from A1 --block-edge A2-A3 --clearing-time 20 --lang zh
python -m planner.cli --robot class_b --start A2 --goal G1 --arrived-from A1 --block-edge A2-A3 --clearing-time 20.1 --lang zh

# 3. 长期封堵（45 s）-> DETOUR（可切换 --algo dstar_lite / dijkstra 对比）
python -m planner.cli --robot class_b --start A2 --goal G1 --arrived-from A1 --block-edge A2-A3 --clearing-time 45 --algo dstar_lite --lang zh

# 4. 全通道封堵 + 未知清障时间 -> SAFE_HOLD（退出码为 1）
python -m planner.cli --robot class_b --start A2 --goal G1 --arrived-from A1 --block-edge A2-A3 --block-edge P1-P2 --block-edge M2-M3 --block-edge N2-N3 --lang zh

# 5. 运行全部决策单元测试（11 项）与基准复测（导出到临时路径不覆盖已提交基线）
python -m unittest tests.test_decision -v
python -m benchmarks.run_all --runs 100 --seed 2027 --export benchmark-results/latest.csv
```
