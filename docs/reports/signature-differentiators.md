# Yuki 三大核心差异化特色评委论证报告 | Signature Differentiators Technical & Judge Defense Report

> **适用赛道**：NAISC 2027 · Local Track 03（Micron Technology 美光赛道）<br>
> **对应官方交付物**：横跨 Deliverable `#1`–`#8`（在 100% 满足美光官方 3 类固定车型必测基线之上构建差异化技术护城河）<br>
> **文档基线**：基于仓库 Phase 1 v0.1 / v0.2 已验证软件基线（[`benchmarks/results/latest.md`](../../benchmarks/results/latest.md) · [`docs/architecture-and-dataflow.md`](../architecture-and-dataflow.md)）编写；**基线数据引用实测文件，特色模块数据来自 `python -m benchmarks.signature_metrics` 与 [`test_signature_features.py`](../../tests/test_signature_features.py)；全部为合成场景的软件仿真**。代码已合入 `main`。<br>
> **关联文档**：[项目主页](../../README.md) · [系统架构与数据流](../architecture-and-dataflow.md) · [决赛英文 Pitch Deck 骨架](../presentation/outline.md) · [空间约束分析](spatial-constraints-analysis.md) · [障碍决策分析](obstacle-decision-analysis.md) · [系统能力与局限](system-overview-and-limitations.md) · [航向与风险决策原型](../design/algorithm-extensions.md)

---

## 1. 定位总览：三大特色如何精准命中美光赛道评分标准 | Executive Positioning & Scoring Alignment

在半导体晶圆厂（Fab）真实搬运任务中，传统 AMR 路径规划往往只解决“几何最短或耗时最短的可通行路线”，却忽视三个高价值工业痛点：**多尺码载具难以复用统一底盘编队**、**急弯/急刹引起的晶圆盒（FOUP）滑移与微振风险**，以及**静态离线规划与在线感知安全走廊脱节**。

Yuki 在严格满足 Micron 官方 3 类固定车型（`Class A / B / C`）全部必测要求的基础上，构建了三大相互协同、可插拔的差异化特色，并逐一映射到 NAISC 2027 美光赛道的三大官方评审维度与 `#1`–`#8` 交付物：

| 三大核心特色（中英） | 命中 **Algorithmic Novelty & Soundness**（算法新颖性与严谨性） | 命中 **Presentation & Visualisation**（展示与可视化效果） | 命中 **Live Calculation Speed**（现场实测计算速度） | 关联官方交付物 |
|---|---|---|---|---|
| **特色一：多车联动适配多场景搬运**<br>*Modular Multi-Robot Formation Adaptation* | 将 `1×1` / `1×2` / `2×2`（先仿真验证）编队抽象为同一约束引擎下的参数化包络族，统一处理净宽、禁行区与转角扫掠约束，并与 `Class A/B/C` 严格正交 | 在离线 2D 交互界面与可选模块化底盘 / 3D 展示中直观对比“小件 `1×1` 穿窄巷”与“大件 `1×2` 自动绕避紧转角”的视觉冲击 | 复用预剪枝 `PlanningGraph` 整数状态图；编队几何静态预计算与在线搜索隔离，不向官方 `Class A/B/C` 查询增加任何额外状态或分支开销 | `#1`, `#2`, `#4`, `#6`, `#8` |
| **特色二：算法加权「小车托盘绝对平衡」**<br>*Algorithm-Weighted "Absolute Tray Balance"* | 将晶圆载具最敏感的横向加速度 $a_{\text{lat}}$、等效托盘倾角 $\phi_{\text{tilt}}$、纵向加减速冲击（Accel/Jerk）与联体同步平整度量化纳入 $J = w_t T_{\text{travel}} + w_b J_{\text{balance}}$，并严格保持 A\* 可采纳性与一致性 | 支持 **Speed Mode（$w_b=0$）** 与 **Absolute Balance Mode（$w_b>0$）** 一键切换对比，直观展示路线平滑度、弯道限速与托盘倾角安全包络的 Pareto 权衡 | 极速模式 $w_b=0$ 与纯 ETA 基线完全等价（零开销）；平衡模式由独立规划器求解，中位耗时 `0.36 ms`（21 节点）/ `4.42 ms`（98 节点） | `#1`, `#3`, `#4`, `#5`, `#7` |
| **特色三：扫描场景保证一定在预期线路上**<br>*Active Scan-Cone & Expected-Route Corridor Guardrail* | 提出“前方实时扫描视距（Scan Cone）× 预期线路安全走廊包络”闭环硬护栏，形式化给出三条可检验硬不变式，并与 `Wait-vs-Detour` ETA 决策无缝衔接 | 实时绘制前方探测扇区（$R_{\text{scan}}, \theta_{\text{fov}}$）、双侧预期走廊包络线、平稳制动安全距离及遇障后的走廊切换动画，极具晶圆厂安全工程说服力 | 走廊校验与视距制动判定均为 $O(1)$ 几何/代数检查；仅在扫描扇区命中预期走廊障碍时按需触发增量重规划（`A*` / `D* Lite`），避免无意义的每帧全图重算 | `#1`, `#4`, `#5`, `#6`, `#7`, `#8` |

> **英文电梯陈述（Judge Elevator Pitch）**：<br>
> *"Yuki is 100% baseline-first for Micron's three fixed robot classes, delivering sub-millisecond verified planning and explainable spatial rejections. On top of the exact same constraint engine, we plug in three fab-grade differentiators—modular multi-robot formations (`1×1 / 1×2 / 2×2`), a separate Absolute Tray Balance planner for wafer carriers, and a corridor guard that brakes or hands off to a verified detour in simulation, all outside the official baseline's solve path."*

---

## 2. 与官方 3 类固定必测车型的正交关系 | Baseline-First Orthogonal Architecture

评委在面对团队扩展特色时，最常产生的核心疑虑是：**“这些创新是否偏离了 Micron 官方 3 类固定车型必测题目，或者把核心求解器拖慢、搞复杂？”**

Yuki 在架构层面通过**严格正交（Strict Orthogonality）**与**基线优先（Baseline-First）**设计彻底消除这一顾虑：

```mermaid
flowchart TB
    subgraph BASE["Baseline-First Core (100% Mandatory Micron Compliance / 零侵入必测主线)"]
        B1["Official 3 Robot Classes<br/>Class A / Class B / Class C"]
        B2["Official Fab Map Adapter<br/>2027-02-18 后无损接入"]
        B3["PlanningGraph + ConstraintValidator<br/>净宽 / 禁行区 / 转角扫掠"]
        B4["Core Solvers (Speed Mode: w_b = 0)<br/>Dijkstra / A* / D* Lite"]
        B5["Wait-vs-Detour ETA Decision<br/>WAIT / DETOUR / CONTINUE / SAFE_HOLD"]
        B1 --> B3
        B2 --> B3
        B3 --> B4
        B4 --> B5
    end

    subgraph EXT["Pluggable Signature Modules (Orthogonal Extensions / 可插拔差异化特色层)"]
        F1["特色一: Modular Formations<br/>参数化配置 1x1 / 1x2 / 2x2 (仿真验证)"]
        F2["特色二: Absolute Tray Balance<br/>可选权重 w_b > 0 转移代价扩展"]
        F3["特色三: Scan-Cone Corridor Guardrail<br/>执行期闭环包络校验 + 平稳制动触发"]
    end

    F1 -. "同一 Robot Schema 注入<br/>不改 Class A/B/C 参数" .-> B3
    F2 -. "仅 w_b > 0 时激活<br/>w_b = 0 零分支开销" .-> B4
    F3 -. "监测障碍并触发<br/>decide() / replan()" .-> B5
```

### 2.1 实现边界（以代码为准）

第 3 节的公式描述完整目标模型，当前代码只实现了其中一部分。答辩时以下表为准：

| 目标模型 | 当前实现 | 尚未实现 |
|---|---|---|
| 编队选择 | [`formation.py`](../../planner/formation.py)：按载重、所需车辆数和全程可行性，选出最小可行编队 | 按时间与平衡综合代价择优；刚性连杆与轮速差动力学 |
| 平衡代价 | [`balance_planner.py`](../../planner/balance_planner.py)：独立规划器，在“巷道 + 车速 + 转弯历史”状态上运行 Dijkstra，对给定速度策略精确最优 | 在默认 A\* 中启用平衡代价；Jerk 约束；$\phi_{\max}$ 硬上限；第 3.2.3 节的预计算 A\* 方案 |
| 走廊护栏 | [`corridor_guard.py`](../../planner/corridor_guard.py)：逐帧检查横向偏差、禁行区、盲区限速与制动距离，输出限速、停车或切换 | 扇形视场（目前以前向可视距离代替）；Jerk 项。自动调用 `decide()` 已由 [`coupled_pipeline.py`](../../planner/coupled_pipeline.py) 在软件仿真中实现（仅限路口静止时） |
| 托盘控制 | [`hosmc_controller.py`](../../planner/hosmc_controller.py)：PID / SMC / HOSMC 同条件对照仿真 | 实机参数标定；稳定性证明 |
| 检滑与融合 | [`sensor_fusion.py`](../../planner/sensor_fusion.py)、[`hardware_dynamics.py`](../../planner/hardware_dynamics.py)：轮速与陀螺仪差值检滑、扫描校准、净距按 $3\sigma$ 膨胀，并据此限速 | 检滑后自动重规划；把滑移代价写入寻路 |

### 四条架构隔离保证（Four Architectural Guarantees）

1. **配置空间零耦合（Zero Config Pollution）**：Micron 官方 `Class A / B / C` 独立存放在官方车型配置中；模块化编队（`yuki_1x1`、`yuki_1x2` 及仿真验证的 `yuki_2x2`）以完全相同的 `Robot` Schema 注册为附加配置项，不修改官方车型的任何几何或速度参数。
2. **默认零额外耗时（Zero Baseline Overhead）**：当运行官方必测与现场测速基准时，平衡权重默认为 $w_b = 0$（Speed Mode），核心搜索走现有扁平数组循环 [`planner/algorithms/astar.py`](../../planner/algorithms/astar.py) 与 [`planner/graph.py`](../../planner/graph.py)，完全保留 Phase 1 v0.1 实测的 **900 节点图 A\* 首算 P50 `0.406 ms` / 重算 P50 `0.130 ms`** 性能基线。
3. **单向依赖、独立开关（Unidirectional & Toggleable）**：核心求解器不依赖扫描走廊模拟器或可选模块化底盘 / ROS 2 扩展演示层；任何特色模块均可一键开关，保证现场演示时**先 100% 通过官方 3 类车型任意起终点、障碍重规划与测速检验，再叠加展示三大特色**。
4. **测试与一致性的硬契约（Parity Contract）**：核心 3 算法（Dijkstra / A\* / D\* Lite）在 Speed Mode（$w_b = 0$）下的同图最优性一致性校验（[`benchmarks/run_all.py`](../../benchmarks/run_all.py)）保持强制开启；未来平衡加权模式合拢后，同样以相同口径校验加权目标下的最优性一致性。

---

## 3. 三大核心特色的数学建模与工程架构详解 | Mathematical Models & Engineering Architecture

---

### 3.1 特色一：多车联动适配多场景搬运 | Modular Multi-Robot Formation Adaptation

#### 3.1.1 工业动机与场景映射

半导体晶圆厂内同时存在轻量晶圆盒（单 FOUP / 备件）、中等托盘与重型工艺载具三类典型搬运载荷。传统方案需要为每类载荷维护完全异构的专用底盘；Yuki 提出以同一款模块化双轮足底盘单元为最小积木，按任务载荷与巷道几何动态拼装为三种编队形态：

| 编队形态 | 典型搬运场景 | 几何包络与约束特征 | 当前仓库验证状态 |
|---|---|---|---|
| **`1×1`（单车敏捷模式）** | 窄巷道紧急备件、单晶圆盒高频敏捷派送 | 极小占地与扫掠半径，可穿梭中央窄捷径与高密度机台支路；占位示例 `yuki_1x1`：`0.70 m × 0.65 m`，$c_{\text{safe}} = 0.20\text{ m}$，$W_{\text{req}} = 1.10\text{ m}$，$D_{\text{turn}} = 1.521\text{ m}$，$v_{\max} = 1.20\text{ m/s}$ | **已实测（v0.1 合成占位）**，见 [`micron_placeholder.json`](../../configs/robot_classes/micron_placeholder.json) 与 [`obstacle-decision-analysis.md`](obstacle-decision-analysis.md) |
| **`1×2`（双车联体托盘模式）** | 中大件托盘、双载具刚性托板协同搬运 | 联合包络宽度显著增大，自动触发窄巷道与紧转角剪枝；占位示例 `yuki_1x2`：`1.90 m × 1.65 m`，$c_{\text{safe}} = 0.20\text{ m}$，$W_{\text{req}} = 2.30\text{ m}$，$D_{\text{turn}} = 3.081\text{ m}$，$v_{\max} = 1.05\text{ m/s}$ | **已实测（v0.1 合成占位）**，在 `sample_fab` 中已被验证会自动拒收 `2.20 m` 服务旁路并绕走 `3.40 m` 外环干道 |
| **`2×2`（四车重载矩阵模式）** | 重型大型载具与高载荷长宽托盘搬运 | 高载荷且高稳定性，但刚性连接下的弯道内/外轮速差、扫掠多边形与同步平整度约束极为严苛；**明确采用“先仿真验证转向与同步约束，再评估物理验证”的工程路径** | **路线级仿真已完成**：`2.00 m × 2.20 m`，$W_{\text{req}} = 2.40\text{ m}$，$D_{\text{turn}} = 3.538\text{ m}$；转向同步动力学尚未仿真 |

#### 3.1.2 统一参数化包络与场景选型模型

将编队构型记为 $\mathcal{F} \in \{1\times 1,\; 1\times 2,\; 2\times 2\}$。每一种构型由单元物理尺寸 $(w_0, l_0)$、模块间刚性连杆/托盘间距 $(\Delta_w, \Delta_l)$ 及任务安全净距 $c_{\mathcal{F}}$ 唯一映射为规划器输入包络：

$$W_{\text{req}}(\mathcal{F}) = W(\mathcal{F}) + 2 c_{\mathcal{F}}, \qquad L_{\text{req}}(\mathcal{F}) = L(\mathcal{F}) + 2 c_{\mathcal{F}}$$

$$D_{\text{turn}}(\mathcal{F}) = \max\!\left(\sqrt{W_{\text{req}}(\mathcal{F})^2 + L_{\text{req}}(\mathcal{F})^2},\; D_{\text{kinematic}}(\mathcal{F})\right)$$

其中 $D_{\text{kinematic}}(\mathcal{F})$ 为考虑多车刚性联体转向几何（例如 `2×2` 矩阵非原地转向时的最小转弯半径 $R_{\min}(\mathcal{F})$ 与外轮廓扫掠半径）所得的运动学扫掠下界。对于任一搬运任务 $\mathcal{T} = (s, g, m_{\text{payload}}, W_{\text{payload}}, L_{\text{payload}})$，可行编队集合为：

$$\Omega(\mathcal{T}) = \Big\{\mathcal{F} \;\Big|\; M_{\max}(\mathcal{F}) \ge m_{\text{payload}},\; W_{\text{tray}}(\mathcal{F}) \ge W_{\text{payload}},\; L_{\text{tray}}(\mathcal{F}) \ge L_{\text{payload}},\; \mathrm{Feasible}\big(\mathcal{G}(\mathcal{F}), s, g\big)\Big\}$$

在所有满足载荷能力且存在空间可行路径的编队中，按任务综合目标 $J(\mathcal{F})$（时间 + 托盘平衡代价）择优选择最佳编队，确保**绝不为追求大承载而硬塞进窄巷，也不让小车超载**。

#### 3.1.3 现有代码集成点与评测指标口径

- **集成点**：[`planner/models.py`](../../planner/models.py)（`Robot` 数据模型扩展可选编队与运动学参数）、[`planner/constraints.py`](../../planner/constraints.py)（`ConstraintValidator` 支持 `2×2` 离散多边形扫掠与 $R_{\min}$ 校验）、[`planner/graph.py`](../../planner/graph.py)（按编队构建共享朝向状态图）、[`simulation/index.html`](../../simulation/index.html)（多编队切换与路径对比可视化），以及可选模块化底盘 / ROS 2 扩展演示层（WBS `F1`–`F4`）。
- **评测指标口径表**：

| 评测指标 | 口径说明 | 当前已实测基线数据（`sample_fab`, v0.1） | 新模块扩展目标与状态 |
|---|---|---|---|
| 编队直行净宽 / 90° 扫掠直径 | $W_{\text{req}}$ / $D_{\text{turn}}$（m） | `yuki_1x1`: `1.10 m` / `1.521 m`；`yuki_1x2`: `2.30 m` / `3.081 m`（对照 `class_c`: `1.80 m` / `2.843 m`） | `2×2`（`2.00 m × 2.20 m`，净距 `0.20 m`）：`2.40 m` / `3.538 m`，按矩形对角线校核。网页展示用的是另一组占位尺寸（`2.54 m` / `3.59 m`） |
| 同障碍下跨编队临界清障时间 | `A2→G1` 封堵 `A2-A3` 时的 $T_{\text{clear}}^*$（s） | `yuki_1x1`: `20.00 s`（走旁路 `40.00 s`）；`yuki_1x2`: `49.52 s`（拒收 `2.20 m` 旁路，绕外环 `72.38 s`） | `2×2`：没有可行绕行路线，$T_{\text{clear}}^*$ 无定义，只能等待；官方地图数据待 2/18 后实测 |
| `2×2` 刚性转向约束违反率 | 仿真回放中扫掠越界与轮速差越界次数 | — | 仅完成路线级校验：选出的路线 0 违规，拐角宽度小于 `3.538 m` 时拒绝通行（有单测）。**轮速差与刚性连杆转向尚未仿真** |
| 对 `Class A/B/C` 基线耗时增量 | 启用编队模块后官方 3 类车型求解 P50 变化 | `A*` 900 节点图首算 `0.406 ms` / 重算 `0.130 ms` | 三种基线算法、约束与图代码相对 `9bef141` 无任何改动，编队模块不在其调用路径上；未单独做耗时对照 |

---

### 3.2 特色二：算法加权「小车托盘绝对平衡」 | Algorithm-Weighted "Absolute Tray Balance"

#### 3.2.1 目标函数与物理分解

晶圆厂中一盒 300 mm 晶圆（FOUP）价值极高，急转弯产生的横向离心力或频繁启停产生的加速度冲击会引起晶圆微振、颗粒脱落甚至载具滑移。因此，Yuki 将“托盘绝对平衡”从单纯的底层底盘姿态控制前移至**路径与速度联合规划目标函数**：

$$J(\pi) = w_t \, T_{\text{travel}}(\pi) + w_b \, J_{\text{balance}}(\pi), \qquad w_t > 0,\; w_b \ge 0$$

其中 $T_{\text{travel}}(\pi) = \sum_{k} \Delta t_k$ 为路径总行驶时间（秒），$J_{\text{balance}}(\pi) \ge 0$ 为无量纲归一化后按等效时间量纲缩放的托盘平稳性代价，拆解为四项核心物理分量：

$$J_{\text{balance}}(\pi) = \lambda_{\text{lat}} J_{\text{lat}}(\pi) + \lambda_{\text{tilt}} J_{\text{tilt}}(\pi) + \lambda_{\text{long}} J_{\text{long}}(\pi) + \lambda_{\text{sync}} J_{\text{sync}}(\pi)$$

1. **转弯横向加速度项 $J_{\text{lat}}$（Cornering Lateral Acceleration）**：
   在路口转角 $u \to v \to w$（航向变化 $\theta_k > 0$，等效转弯曲率半径 $R_{\text{eff},k}$）以过弯速度 $v_{\text{turn},k}$ 行驶时，横向加速度为：
   $$a_{\text{lat},k} = \frac{v_{\text{turn},k}^2}{R_{\text{eff},k}} \quad \text{（或原地/低速缓转时按转角与角加速度耦合建模）}$$
   对应的二次惩罚项为 $J_{\text{lat}} = \sum_{k} \left(\frac{a_{\text{lat},k}}{a_{\text{lat,ref}}}\right)^2 \tau_{\text{turn},k}$，引导规划器优先选择**大曲率半径、少直角急弯**的干道，并在必要弯道主动降速。
2. **等效托盘倾角项 $J_{\text{tilt}}$（Equivalent Tray Tilt Angle）**：
   由静力学与准静态惯性力合成，横向加速度在托盘平面上等效为重力倾角偏转：
   $$\phi_{\text{tilt},k} = \arctan\!\left(\frac{a_{\text{lat},k}}{g}\right), \qquad g = 9.81\text{ m/s}^2$$
   设置晶圆安全防滑移倾角硬上限 $\phi_{\max} < \arctan(\mu_{\text{static}})$（$\mu_{\text{static}}$ 为托盘静摩擦系数），在安全裕度内通过 $J_{\text{tilt}} = \sum_{k} \left(\frac{\phi_{\text{tilt},k}}{\phi_{\text{ref}}}\right)^2 \tau_{\text{turn},k}$ 严格抑制倾角峰值；超出 $\phi_{\max}$ 的高速过弯转移直接限速降档或剪枝。
3. **纵向加减速冲击项 $J_{\text{long}}$（Longitudinal Acceleration & Jerk Penalty）**：
   覆盖起步加速、相邻巷道限速跳变（例如 `1.50 m/s` 骤降至 `0.60 m/s` 低速旁路）与遇障制动减速过程：
   $$J_{\text{long}} = \sum_{k} \left[\alpha_a \left(\frac{\Delta v_k / \Delta t_{\text{trans},k}}{a_{\text{long,ref}}}\right)^2 + \alpha_j \left(\frac{\dot{a}_{\text{long},k}}{j_{\text{ref}}}\right)^2\right] \Delta t_{\text{trans},k}$$
   惩罚“高频变速锯齿路线”，使速度剖面满足有界加加速度（Jerk-Limited S-Curve）。
4. **多车协同同步平整度项 $J_{\text{sync}}$（Multi-Robot Tray Flatness & Sync Deviation）**：
   仅在 `1×2` / `2×2` 联体托盘模式下生效（单车或官方 `Class A/B/C` 时 $J_{\text{sync}} \equiv 0$），惩罚编队各单元在转弯与变速段的速度偏差 $\Delta v_{ij}$、位姿滞后 $\Delta p_{ij}$ 及由此引发的托盘俯仰/横滚角偏差 $\Delta \theta_{\text{tray}}$：
   $$J_{\text{sync}} = \sum_{k} \sum_{(i,j) \in \mathcal{E}_{\text{form}}} \left[\beta_v \left(\frac{\Delta v_{ij,k}}{v_{\text{sync,ref}}}\right)^2 + \beta_p \left(\frac{\Delta p_{ij,k}}{p_{\text{sync,ref}}}\right)^2\right] \tau_k$$

#### 3.2.2 极速模式 vs 绝对平衡模式的 Pareto 权衡

| 运行模式 | 权重配置 | 物理行为与适用场景 | 与官方必测基线的关系 |
|---|---|---|---|
| **极速模式（Speed Mode）** | $w_t = 1.0,\; w_b = 0.0$ | 纯时间最优（$J \equiv T_{\text{travel}}$）；用于空载返程、普通非敏感物料与**官方测速基准** | **100% 等价于现有 v0.1 基线**，零额外代价计算 |
| **均衡巡航模式（Balanced Mode）** | $w_t = 1.0,\; w_b \in (0, 1]$ | 在可接受的时间增量内显著削减急弯次数与限速剧烈跳变 | 展示 $T_{\text{travel}}$ 与 $\max \phi_{\text{tilt}}$ 之间的连续 Pareto 前沿 |
| **绝对平衡模式（Absolute Balance Mode）** | $w_t = 1.0,\; w_b > 1$（高平衡权重） | 精密晶圆盒/高重心载具优先：主动规避连续 90° 急弯与低速急刹路段，强制弯道与制动满足 $\phi_{\text{tilt}} \le \phi_{\max}$ 与 Jerk 上限 | 同一引擎一键切换，供评委直观对比“最快路线 vs 最稳路线” |

#### 3.2.3 如何保持 A\* 可采纳性/一致性且不牺牲实时性

这是算法严谨性的核心防线。我们在现有入边朝向状态图 [`planner/graph.py`](../../planner/graph.py) 上给出严格证明与低开销实现路径：

1. **可采纳性与一致性严格证明（Admissibility & Consistency Proof）**：
   - 在 `PlanningGraph` 中，状态 $s = (u \to v)$ 到后继状态 $t = (v \to w)$ 的单步复合转移代价为：
     $$c(s, t) = w_t \, t_{\text{edge}}(v, w) + w_b \, \Delta J_{\text{balance}}(u \to v \to w)$$
   - 因为物理项均为平方/非负项且 $w_b \ge 0$，必有 $\Delta J_{\text{balance}}(u \to v \to w) \ge 0$；同时由 [`planner/map_loader.py`](../../planner/map_loader.py) 强制保证 $L(v, w) \ge d_{\text{euclid}}(v, w)$ 且 $v_{\text{eff}}(v, w) \le v_{\max}$，故：
     $$c(s, t) \ge w_t \, t_{\text{edge}}(v, w) \ge w_t \, \frac{d_{\text{euclid}}(v, w)}{v_{\max}}$$
   - 取缩放欧氏启发函数 $h(s) = w_t \cdot \frac{d_{\text{euclid}}(v, g)}{v_{\max}} \cdot (1 - 10^{-9})$。由欧氏三角不等式 $d_{\text{euclid}}(v, g) \le d_{\text{euclid}}(v, w) + d_{\text{euclid}}(w, g)$，立得：
     $$h(s) \le w_t \, \frac{d_{\text{euclid}}(v, w)}{v_{\max}} (1 - 10^{-9}) + h(t) \le c(s, t) + h(t)$$
   - **结论**：$h(s)$ 在任意 $w_t > 0,\; w_b \ge 0$ 下**严格可采纳（Admissible）且一致（Consistent）**，A\* 保证找到加权目标 $J$ 的全局精确最优解，绝不会出现节点重复展开死循环或次优偏差。
2. **保持实时求解速度的工程机制（设计方案，尚未实现，见第 2.1 节）**：
   - 与仓库中已验证的 [`planner/algorithms/heading_astar.py`](../../planner/algorithms/heading_astar.py)（详见 [`docs/design/algorithm-extensions.md`](../design/algorithm-extensions.md)）相同，所有静态路口转角 $\theta(u \to v \to w)$、弯道平衡项与相邻边限速跳变项均在**建图/查询初始化阶段一次性预计算为扁平数组**；
   - 在线 A\* 扩展每条转移时仅做一次浮点加法 `g + time[e] + w_b * bal_cost[trans_idx]`，零在线三角函数或开方计算；
   - 作为先导工程证据，`HeadingAStarPlanner` 原型在预计算转移转向代价后已验证保持启发式可采纳且保持微秒级响应（具体见 [`algorithm-extensions.md`](../design/algorithm-extensions.md)）。当前平衡规划器采用另一种实现（独立 Dijkstra），实测耗时见第 3.2.4 节。

#### 3.2.4 现有代码集成点与评测指标口径

- **集成点**：[`planner/graph.py`](../../planner/graph.py)（静态转移平衡分量预计算）、[`planner/algorithms/astar.py`](../../planner/algorithms/astar.py) & [`planner/algorithms/heading_astar.py`](../../planner/algorithms/heading_astar.py)（复合代价扩展）、[`planner/decision.py`](../../planner/decision.py)（平衡模式下的 Wait-vs-Detour 综合代价比较）、[`simulation/index.html`](../../simulation/index.html)（Speed / Balance 切换按钮与倾角/加速度曲线仪表）。
- **评测指标口径表**：

| 评测指标 | 数学口径 | 已有基线参考（Speed Mode, $w_b=0$） | Absolute Balance Mode（$w_b>0$）实测 |
|---|---|---|---|
| 路径总行驶时间 $T_{\text{travel}}$ | 含加减速与转向的总时间（s） | 最快模式：`24.43`（`sample_fab` `S1→M2`）/ `83.41`（`medium_fab` `A01→T08BC`） | `27.52`（+12.6%）/ `87.39`（+4.8%） |
| 峰值等效托盘倾角 $\max \phi_{\text{tilt}}$ | $\max_k \arctan(a_{\text{lat},k}/g)$（deg） | `8.70`（两张图相同，由横向加速度上限决定） | `2.04` |
| 峰值横向加速度 | $\max \lvert a_{\text{lat}} \rvert$（$\text{m/s}^2$） | `1.500` | `0.350`。纵向 Jerk 未建模，以加减速冲击代价代替 |
| 纯求解耗时 | 同一查询 50 次求解的中位数（ms） | `0.483` / `6.412` | `0.360` / `4.422` |
| 与时间最优 A\* 的耗时关系 | 状态空间不同，不可直接比较 | A\* 不受影响，默认流程不调用平衡规划器 | 平衡规划器的状态还包含车速与转弯历史，明显慢于默认 A\*，目前仅用于独立仿真 |

---

### 3.3 特色三：扫描场景保证一定在预期线路上 | Active Scan-Cone & Expected-Route Corridor Guardrail

#### 3.3.1 闭环护栏架构

传统离线规划器只负责输出一条折线，并不保证机器人在存在跟踪误差、局部未知盲区或突发障碍时始终处于预期安全通道内。Yuki 将**前方实时扫描视距（Scan Cone）**与规划器输出的**预期线路安全走廊包络（Expected-Route Corridor Envelope）**深度耦合，构成执行期的实时硬护栏：

- **前方扫描视距（Scan Cone）**：以机器人当前位姿 $(x, y, \psi)$ 为原点、沿行进航向张开探测距离 $R_{\text{scan}}$、视场角 $\theta_{\text{fov}}$ 的前向感知扇区 $\mathcal{S}(q, R_{\text{scan}}, \theta_{\text{fov}})$。
- **预期线路安全走廊包络（Expected-Route Corridor Envelope, $\mathcal{C}_{\text{exp}}$）**：由规划器输出的合法路线 $\pi = (v_0, v_1, \dots, v_m)$ 及其每段经过 `ConstraintValidator` 认证的有效净宽 $W_{\text{aisle}}(e_k)$、安全净距 $c_{\text{safe}}$、转角扫掠包络 $W_{\text{swept}}(\theta_k)$ 共同围成的连续安全通行管域。

#### 3.3.2 三大硬不变式（Three Formal Hard Invariants）

在机器人沿预期线路行驶的任意时刻 $t$，闭环护栏持续验证以下三条硬不变式，任一条件逼近边界即触发限速、平稳制动或走廊切换：

1. **硬不变式 1：横向跟踪偏差严格受控于安全走廊边界内（Corridor Lateral Tracking Bound）**
   设 $e_{\text{lat}}(t)$ 为机器人几何中心相对当前预期中心线的横向偏移，则直行段必须满足：
   $$|e_{\text{lat}}(t)| \le e_{\text{lat,max}}(e) = \frac{W_{\text{aisle}}(e) - W_{\text{robot}}}{2} - c_{\text{safe}}$$
   转角段额外收紧至扫掠包络边界 $e_{\text{lat,turn,max}}(\theta) = \frac{\min(W_{\text{in}}, W_{\text{out}}) - W_{\text{swept}}(\theta)}{2}$。保证车身物理外缘与两侧机台/墙体始终留足至少 $c_{\text{safe}}$ 的双向安全净距，**绝不漂移出预期走廊**。

2. **硬不变式 2：禁行区与未扫描盲区零越界（Zero Keep-Out & Blind-Spot Encroachment）**
   设 $\mathcal{B}_{\text{robot}}(q(t))$ 为带安全净距的机器人占用包络，$\mathcal{O}_{\text{keep-out}}$ 为全部禁行区多边形与禁行边，$\mathcal{U}_{\text{unscanned}}(t)$ 为当前尚未被扫描扇区 $\mathcal{S}$ 验证通畅的盲区集合，则恒有：
   $$\mathcal{B}_{\text{robot}}(q(t)) \cap \mathcal{O}_{\text{keep-out}} = \emptyset, \qquad \mathcal{B}_{\text{ahead}}(q(t), d_{\text{brake}}) \cap \mathcal{U}_{\text{unscanned}}(t) = \emptyset$$
   换言之，机器人的制动停靠包络永远只落在**已被当前扫描视距实时确认无障、且属于预期走廊的自由空间**内。

3. **硬不变式 3：扫描视距满足托盘平衡优先的平稳制动安全下界（Balance-Safe Braking Horizon Bound）**
   为避免遇障急刹破坏托盘绝对平衡，定义受托盘倾角/加加速度约束的平稳减速度上限 $a_{\text{dec,balance}} \le \min(a_{\text{dec,max}},\; g \tan\phi_{\max})$ 与最大加加速度 $j_{\max}$。在系统感知-决策闭环延时 $\tau_{\text{loop}}$ 下，平稳制动总距离为：
   $$d_{\text{brake}}(v, a_{\text{dec,balance}}) = v \cdot \tau_{\text{loop}} + \frac{v^2}{2 \, a_{\text{dec,balance}}} + \frac{v \, a_{\text{dec,balance}}}{2 \, j_{\max}}$$
   当前行进速度 $v(t)$ 与有效前向可见扫描距离 $R_{\text{scan,eff}}(t)$（含拐角遮挡截断）必须恒满足：
   $$R_{\text{scan,eff}}(t) \ge d_{\text{brake}}\!\big(v(t), a_{\text{dec,balance}}\big) + d_{\text{margin}}$$
   **推论（拐角自动降速护栏）**：当机器人在紧弯道或遮挡路口处有效扫描视距 $R_{\text{scan,eff}}$ 缩小时，护栏自动求解上述不等式反函数并下调允许速度上限 $v_{\text{safe}}(R_{\text{scan,eff}})$，从而保证**只要前方突发障碍进入扫描扇区，就一定有充足距离平稳刹停而不洒托盘，或提前完成走廊切换**。

#### 3.3.3 突发障碍触发与 Wait-vs-Detour 走廊切换衔接

当扫描扇区在预期走廊前方距离 $d_{\text{obs}}$ 处检测到未登记障碍：

1. **即时边界标记**：将命中障碍对应的走廊边映射为动态 `Blockage(u, v, clearing_time_s)`，通过 `PlanningGraph.block(u, v)` 更新边权；
2. **在线重规划与决策**：同步调用 [`planner/decision.py`](../../planner/decision.py) 的 `decide()`（或不确定清障时的 [`planner/risk_decision.py`](../../planner/risk_decision.py) `decide_risk()`）：
   - 若上游存在已验证的可行旁路且 `DETOUR` 综合代价更优，在保持托盘平衡约束的前提下平滑切入**已验证的备选预期走廊**；
   - 若清障时间较短（$T_{\text{clear}} \le T_{\text{clear}}^*$）且前方或当前存在 `safe_hold=true` 安全停靠位，则沿平衡减速度曲线 $a_{\text{dec,balance}}$ 在障碍前安全净距 $d_{\text{margin}}$ 处平稳刹停进入 `WAIT`；
   - 若全通道封堵且清障时间未知，平稳刹停并上报 `SAFE_HOLD` 及最近安全停靠点。

#### 3.3.4 现有代码集成点与评测指标口径

- **集成点**：[`planner/constraints.py`](../../planner/constraints.py)（走廊净宽、禁行区距离与扫掠包络查询）、[`planner/graph.py`](../../planner/graph.py)（动态 `block()` / `set_speed_limit()`）、[`planner/decision.py`](../../planner/decision.py) & [`planner/risk_decision.py`](../../planner/risk_decision.py)（遇障决策与清障敏感性）、[`simulation/index.html`](../../simulation/index.html)（前端实时 Scan-Cone 扇区射线投射、预期走廊高亮与制动距离安全圈可视化）。
- **评测指标口径表**：

| 评测指标 | 数学口径 | 已有基线参考（v0.1） | Scan-Cone 护栏模块实测 |
|---|---|---|---|
| 走廊越界 / 禁行区入侵率 | 违规帧数 / 总仿真帧数（%） | 静态全路径复检 **0 违规** | 正常、扰动（120 帧）与可控制动（50 帧）用例均为 **0%**；障碍直接闯入车体包络的用例为 **25%**（30 / 120 帧），护栏会停车但无法避免 |
| 闭环延时 $\tau_{\text{loop}}$ | 扫描命中 → 指令输出（ms） | 纯重规划 P50：`0.016 ms`（21 节点）/ `0.130 ms`（900 节点，A\*） | 端到端延时未单独测量。制动用例按 `100 ms` 周期 + `150 ms` 指令延迟仿真；整套融合跟踪仿真（含两个护栏）约 `0.08 ms` / 帧 |
| 突发障碍制动 | 停车后与障碍的剩余间距 | — | `0.8 m/s`、障碍在 `2.0 m` 外出现：停车后剩余 `0.34 m`，全程可用距离比所需制动距离至少多 `0.29 m`。只验证了这一组参数，不是达标率统计 |
| 备选预期走廊切换 | 切换后路线是否合法 | 静态/动态 `DETOUR` 决策均输出零违规合法路径 | 单测覆盖合法切换与 6 类非法备选的拒绝。备选路线由调用方提供，只在路口静止时切换 |

---

### 3.4 Phase 2：托盘控制与检滑融合仿真结果

全部为固定随机种子的软件仿真，参数为合成假设。复现命令：`python -m benchmarks.signature_metrics`。

**托盘控制**（急弯 + 0.5 kg 加载 + 湿滑地面，5 s，默认种子 41；范围来自 20 个种子）：

| 控制器 | 峰值倾角 (deg) | 稳态平均误差 (deg) | 恢复时间 (s) | 力矩总变差 (N·m) | 峰值倾角范围 (deg) | 力矩总变差范围 (N·m) |
|---|---:|---:|---:|---:|---:|---:|
| PID | 0.3559 | 0.0029 | 0.960 | 6.46 | 0.3488–0.3623 | 5.99–6.50 |
| 一阶 SMC | 0.0773 | 0.0025 | 0.075 | 69.14 | 0.0720–0.0842 | 65.96–71.76 |
| HOSMC | 0.0639 | 0.0032 | 0.080 | 30.21 | 0.0599–0.0978 | 28.04–33.97 |

HOSMC 的抗扰能力与 SMC 相当，力矩变化不到其一半；但力矩变化仍是 PID 的约 4.7 倍，稳态误差与恢复时间也略逊于 SMC。三者的横向跟踪误差相同（最大 0.036 m）。

**检滑与融合**（1000 帧直巷，3.0–4.5 s 右轮丢失 14% 接触速度，默认种子 23；最差值来自 20 个种子）：

| 观测方式 | 真实在线率 | 自认在线率 | 最大真实偏移 (m) | 检滑报警延迟 (ms) | 最差真实在线率 | 最差真实偏移 (m) |
|---|---:|---:|---:|---:|---:|---:|
| 仅轮速里程计 | 36.9% | 100% | 2.611 | — | 36.8% | 2.620 |
| 轮速 + 陀螺仪 + 扫描校准 | 100% | 100% | 0.006 | 70 | 100% | 0.011 |

仅靠轮速时，机器人偏离 2.6 m 仍认为自己在线，这正是需要外部校准的原因。该场景没有障碍、丢包或扫描离群值，不能外推为实机的 100% 保证。

---

## 4. 三大特色的协同闭环场景故事线 | End-to-End Integrated Fab Storyline

为了让评委在 1 分钟内看懂“三大特色不是孤立堆砌的三个功能，而是一条完整的晶圆厂精密搬运闭环”，我们以一条端到端故事线串联全局：

> **说明**：这是目标闭环流程。Sprint 4 的 `coupled_pipeline.py` 已在软件仿真中耦合编队、平衡、定位不确定度、护栏与等待/绕行决策；检滑报警与 HOSMC 尚未接入，见第 2.1 节。
>
> **故事场景（Fab Precision Wafer-Carrier Mission）**：某洁净室需将一组对微振极度敏感的大尺寸精密晶圆载具，从南侧上料区运送至东侧工艺机台；中途主干道突发临时设备维护封堵。

```mermaid
sequenceDiagram
    participant Task as Fab Dispatch / 调度任务
    participant Form as 特色一: Formation Selector
    participant Plan as 特色二: Balance-Weighted Planner
    participant Guard as 特色三: Scan-Cone Corridor Guardrail
    participant Dec as Wait-vs-Detour Engine

    Task->>Form: 下发精密载具尺寸/载荷与 (start, goal)
    Form->>Plan: 选定 1x2 联体编队 (或官方 Class A/B/C 基线)
    Note over Plan: 1. 静态剪枝窄巷与紧转角扫掠<br/>2. 启用 Absolute Balance Mode (w_b > 0)<br/>优化 J = w_t * T_travel + w_b * J_balance
    Plan-->>Guard: 下发最优预期线路 + 安全走廊包络 C_exp + 弯道平稳速度剖面
    loop 行进期闭环护航
        Guard->>Guard: 校验 3 大硬不变式:<br/>横向偏差 / 禁行与盲区 / R_scan >= d_brake + d_margin
    end
    Note over Guard: 前方 Scan Cone 在安全视距内<br/>检测到主干道突发障碍!
    Guard->>Dec: 注入动态 Blockage + 当前位姿 + 平稳制动裕度
    Dec->>Plan: 毫秒级调用 A*/D* Lite 重规划备选走廊
    alt T_clear <= T_clear* 且可安全停靠
        Dec-->>Guard: WAIT — 按 a_dec,balance 平稳刹停于 safe_hold 节点
    else T_clear > T_clear* 且存在合法备选走廊
        Dec-->>Guard: DETOUR — 平滑切入已验证的备选预期走廊 (满足 1x2 净宽与平衡约束)
    else 全走廊封堵且清障未知
        Dec-->>Guard: SAFE_HOLD — 平稳刹停并上报最近安全停靠点
    end
```

1. **Step 1 · 选编队（特色一）**：任务为双载具大托盘，系统自动选取 `1×2` 联体模式（对比小件任务用 `1×1` 走窄巷），在 `PlanningGraph` 建图期自动剪除窄于 `2.30 m` 的服务旁路与紧转角。
2. **Step 2 · 稳规划（特色二）**：因载荷为精密晶圆盒，操作员启用 **Absolute Balance Mode（$w_b > 0$）**，规划器在毫秒级内避开连续直角急弯与剧烈限速切换，将弯道等效倾角 $\phi_{\text{tilt}}$ 与加减速 Jerk 压在安全上限内（同时支持一键切回 $w_b = 0$ 对比 Speed Mode）。
3. **Step 3 · 严护航（特色三）**：车辆启程后，前方实时 Scan Cone 持续扫描预期线路安全走廊；经过弯道视野受限时自动降速满足 $R_{\text{scan,eff}} \ge d_{\text{brake}} + d_{\text{margin}}$，保证车身始终处于安全走廊内、零越界、零闯盲区。
4. **Step 4 · 稳遇障（闭环联动）**：扫描扇区提前在制动安全距离之外发现主干道突发封堵，既不急刹晃动托盘，也不盲目绕行——同步触发 `Wait-vs-Detour` 决策引擎：若清障短于 $T_{\text{clear}}^*$ 则沿平衡减速曲线平稳停靠在 `safe_hold` 节点等待；若长期封堵则平滑切入已验证满足 `1×2` 净宽与平衡约束的备选预期走廊。

---

## 5. 评委高频追问与回答策略 | Judge Q&A Playbook

以下预案覆盖 8 个评委最可能提出的尖锐追问，每条提供**可直接上台口述的英文回答主干**与**中文核心防御要点**。

### Q1 · *Micron's track specifies three fixed robot classes (Class A/B/C). Doesn't your modular `1×1 / 1×2 / 2×2` formation deviate from the problem statement?*
- **English Answer Backbone**:
  > *"Not at all—our architecture is strictly baseline-first. All mandatory benchmarks, arbitrary start-goal queries, spatial rejections, and live speed checks run 100% natively on Micron's three fixed classes (`Class A / B / C`) with zero extra overhead. Modular formations (`1×1 / 1×2 / 2×2`) plug into the exact same parameterized `Robot` schema and `ConstraintValidator` as an orthogonal extension, showing that our constraint engine generalizes cleanly to reconfigurable fab transport without touching the official baseline."*
- **中文核心防御点**：强调“主线 100% 合规达标 + 特色严格正交零侵入”；现场演示顺序也是**先完整跑完官方 `Class A / B / C` 必测项，最后再一键切出 `1×1 / 1×2` 加分演示**；绝不把可选特色混进官方基线数据。

### Q2 · *Does adding the Absolute Tray Balance term $w_b J_{\text{balance}}$ break A\* optimality or slow down live calculation speed?*
- **English Answer Backbone**:
  > *"It neither breaks optimality nor slows down the baseline. First, the official baseline solvers are unchanged and never call the balance code (`0.406 ms` initial / `0.130 ms` replan P50 on the 900-node grid). Second, the balance planner is a separate Dijkstra search over aisle, speed and turn history, so it is exactly optimal for its fixed speed policy without needing a heuristic. Third, it costs more: a median of about `0.36 ms` on 21 nodes and `4.4 ms` on 98 nodes. An admissible A* version is designed but not implemented yet."*
- **中文核心防御点**：官方基线不调用平衡代码，因此不受影响；平衡规划器用 Dijkstra 求解，对给定速度策略精确最优，代价是更慢。第 3.2.3 节的可采纳性证明对应尚未实现的 A\* 方案，不要说成已完成。

### Q3 · *How do you calibrate the weights $w_t$ and $w_b$ instead of tuning magic numbers by hand?*
- **English Answer Backbone**:
  > *"We avoid arbitrary magic numbers through two layers: physical normalization and Pareto-guided presets. Every balance sub-term is first normalized against physical fab limits—such as maximum allowable tilt $\phi_{\max} < \arctan(\mu_{\text{static}})$, lateral acceleration cap, and jerk bound—so $J_{\text{balance}}$ is dimensionless and comparable across maps. Then we sweep the ratio $w_b / w_t$ to expose the exact Pareto frontier between travel time and peak tilt/jerk, giving operators transparent named presets (Speed, Balanced, Absolute Balance) that can be calibrated directly once Micron's official payload and speed specs arrive on Feb 18."*
- **中文核心防御点**：先按物理安全上限（静摩擦防滑倾角、舒适加减速/Jerk）做无量纲归一化，再通过 Pareto 前沿扫参生成语义化预设档位，并在 2/18 Briefing 通过 `Q-P1-03` 对齐官方代价口径。

### Q4 · *Without a physical LiDAR on stage, how can we trust your Scan-Cone and Expected-Route Corridor Guardrail validation?*
- **English Answer Backbone**:
  > *"Our verification is deterministic and sensor-agnostic. In the standalone software stack, we intersect the expected corridor with the exact map geometry, keep-out polygons, and injected obstacles, given a forward visible range, and check lateral margin, keep-out and blind-zone speed, and stopping distance on every simulation tick. We do not model a real LiDAR beam or its noise. Because the guardrail consumes an abstract obstacle-and-corridor interface rather than raw driver packets, the same logic can be fed by a physical LiDAR or ROS 2 stream later, after calibration."*
- **中文核心防御点**：强调“确定性几何仿真 + 逐帧检查 + 传感器抽象解耦”，结果可复现；同时说明没有模拟真实激光束与噪声，实机接入前仍需标定。

### Q5 · *What happens if a sudden obstacle pops up closer than the balance-safe braking distance $d_{\text{brake}}(v, a_{\text{dec,balance}})$?*
- **English Answer Backbone**:
  > *"We handle that with two layers of defense: prevention first, and tiered safety fallback second. First, whenever a corner or blind intersection shortens the effective scan range $R_{\text{scan,eff}}$, the guard lowers the speed limit so the robot can stop within the visible distance. Second, if an obstacle appears inside the braking distance, safety overrides comfort: the guard commands zero speed at once and reports `BALANCED_SAFE_HOLD`. It cannot stop a moving load instantly, and our simulation shows this honestly: when an obstacle is placed inside the robot envelope, 25% of the frames are logged as violations."*
- **中文核心防御点**：明确“两级防线”：正常几何遮挡靠弯道视距限速**事前杜绝**；极端外部突闯场景下明确**安全优先于平稳**，立即下发零速指令并记录违规。必须承认护栏无法让运动中的载荷瞬间停下。

### Q6 · *A rigid `2×2` four-robot matrix faces severe turning kinematics and inter-robot slip issues—are you overclaiming it?*
- **English Answer Backbone**:
  > *"We are very deliberate about not overclaiming `2×2`. Right now, `1×1`, `1×2` and `2×2` all pass route-level checks for width, turns and keep-out zones, but `2×2` is simulation only. Before any physical test it still requires verifying rigid-body swept polygons, minimum turning radius, and inter-robot velocity synchronization ($J_{\text{sync}}$) in simulation before any physical test—and our optional hardware showcase follows a strict May 9 Go/No-Go gate so unproven hardware never threatens the core competition deliverable."*
- **中文核心防御点**：坦诚边界反而是高分项！明确区分 `1×1 / 1×2`（已有参数化模型验证）与 `2×2`（只完成路线级校验，转向与同步动力学尚未仿真，不夸大实机能力），并强调 `2027-05-09` Go/No-Go 门控保障主线零风险。

### Q7 · *Once Micron releases the official fab map and rules at the Feb 18 Briefing, how fast can you adapt both the baseline and your three differentiators?*
- **English Answer Backbone**:
  > *"Our entry layer is built specifically for fast post-briefing turnaround. Within one week of Feb 18, we implement a non-invasive `micron_adapter` to ingest the official map and replace our placeholder `Class A / B / C` specs without modifying the core search algorithms, immediately locking in the mandatory deliverables `#1`–`#8`. If the briefing specifies one-way aisles, minimum turning radius, or turn-time penalties (our prepared questions `Q-P0-02` and `Q-P1-03`), they plug straight into `ConstraintValidator` and `PlanningGraph`—and our three differentiators automatically inherit the official geometry for re-benchmarking."*
- **中文核心防御点**：引用 [`briefing-questions-2027-02-18.md`](../briefing-questions-2027-02-18.md) 中的 `Q-P0-01` / `Q-P0-02` / `Q-P1-03` 与非侵入式 Adapter 边界，证明团队节奏清晰：2/18 后先 1 周内完成官方必测项，再在官方地图上复跑三大特色。

### Q8 · *Won't having both Speed Mode ($w_b=0$) and Absolute Balance Mode ($w_b>0$) confuse benchmark comparisons across algorithms?*
- **English Answer Backbone**:
  > *"Never, because we enforce strict benchmark separation. All official algorithm parity and live calculation speed tables run first in pure Speed Mode ($w_b = 0$) where Dijkstra, A\*, and D\* Lite are automatically asserted to produce identical optimal travel times. Absolute Balance Mode is always reported as a clearly labeled side-by-side comparison with explicit $(w_t, w_b)$ weights and Pareto metrics: time delta versus peak tilt and lateral acceleration."*
- **中文核心防御点**：基线测速口径与加权模式严格分层展示，保证 [`benchmarks/run_all.py`](../../benchmarks/run_all.py) 的三算法一致性与纯求解 `perf_counter_ns()` 隔离计时始终 100% 透明可复核。
