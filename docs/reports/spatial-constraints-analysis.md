# 空间约束建模与“几何最短路被拒”案例实测报告 | Spatial Constraints & Rejected Shortest Path Analysis

> **对应官方交付物**：Deliverable `#6`（Spatial Constraint Modelling & Concrete "Geometric Shortest Path Rejected" Cases）· **WBS 编号**：`D2`<br>
> **验证基线**：[`planner/constraints.py`](../../planner/constraints.py) · [`planner/models.py`](../../planner/models.py) · [`planner/graph.py`](../../planner/graph.py) · [`configs/scenarios/rejected_shortest.json`](../../configs/scenarios/rejected_shortest.json) · [`benchmarks/results/latest.md`](../../benchmarks/results/latest.md)<br>
> **占位数据声明**：本文引用的厂区地图 [`sample_fab.json`](../../configs/maps/sample_fab.json)（21 节点 / 32 边）与 Micron 三类车型参数 [`micron_placeholder.json`](../../configs/robot_classes/micron_placeholder.json) 均为 **2027-02-18 Micron Challenge Briefing 前的合成占位参数**；官方题包发布后将通过适配器原位替换为正式规格（WBS `A6` / `B4` / `D5`）。

---

## 1. 空间约束数学模型 | Spatial Constraint Mathematical Model

在类晶圆厂环境中，仅按几何中心线长度寻路会直接导致宽体 AMR 卡死在窄巷、转弯时尾角扫撞工艺机台或侵入洁净室禁行区。Yuki 在 [`planner/constraints.py`](../../planner/constraints.py) 中实现了统一的空间可行性判定器 `ConstraintValidator`，被 Dijkstra、Time-Weighted A\* 与 D\* Lite 共同调用，确保三大算法在**完全相同的可行域**内求解。

### 1.1 有效直行净宽约束（Aisle Width Clearance Constraint）

设机器人物理包络为宽 $W_{\text{robot}}$、长 $L_{\text{robot}}$，单侧安全净距为 $c_{\text{safe}}$，则带净距包络尺寸定义为：

$$W_{\text{req}} = W_{\text{robot}} + 2 c_{\text{safe}}, \qquad L_{\text{req}} = L_{\text{robot}} + 2 c_{\text{safe}}$$

对任意巷道边 $e = (u, v)$，其有效通道宽度为 $W_{\text{aisle}}(e)$。边 $e$ 满足直行净宽约束的充要条件为（代码中容差 $\varepsilon = 10^{-9}$）：

$$W_{\text{aisle}}(e) + \varepsilon \ge W_{\text{req}}$$

若违反该条件，`check_edge()` 记录结构化拒收原因 **`INSUFFICIENT_AISLE_WIDTH`**，并携带精确的 `required_m` 与 `available_m` 数值。

### 1.2 禁行区与通道扫掠硬约束（Keep-Out Zone Constraint）

禁行区约束覆盖两类来源（均返回拒收码 **`KEEP_OUT_ZONE`**）：

1. **显式禁行边（Flagged Keep-Out Edge）**：若边属性 `edge.keep_out == true`（如 `sample_fab.json` 中的 `M4-N4`），直接禁止通行。
2. **多边形禁行区碰撞（Keep-Out Polygon Proximity）**：设 $d(\overline{uv}, P)$ 为线段 $\overline{uv}$ 到禁行多边形 $P$ 的最短欧氏距离（`distance_to_polygon()`，端点落入内部或线段相交时距离为 `0`）：
   - **直行通道包络检测**：若 $d(\overline{uv}, P) \le \varepsilon$ 或 $d(\overline{uv}, P) + \varepsilon < \frac{W_{\text{req}}}{2}$，则判定车体直行通行带侵入禁行区 $P$；
   - **路口转角扫掠检测**：在路口节点 $v$ 处以转角扫掠半径 $R_{\text{turn}} = \frac{W_{\text{swept}}(\theta)}{2}$ 检测点到多边形距离，若 $d(v, P) \le \varepsilon$ 或 $d(v, P) + \varepsilon < R_{\text{turn}}$，则判定转弯扫掠侵入禁行区 $P$。

### 1.3 转角扫掠包络约束（Swept Turning Envelope Constraint）

当机器人沿相邻两段通道 $u \to v \to w$ 在路口 $v$ 发生航向变化 $\theta \in [0, \pi]$ 时（由节点坐标向量计算 $\theta = |\operatorname{atan2}(\vec{d}_1 \times \vec{d}_2,\, \vec{d}_1 \cdot \vec{d}_2)|$，直行 $\theta < 10^{-9}$ 不触发转角检查），矩形带净距包络旋转所扫过的所需通道宽度由 `swept_width(robot, theta)` 精确给出：

$$D_{\text{turn}} = \max\!\left(\sqrt{W_{\text{req}}^2 + L_{\text{req}}^2},\; D_{\text{declared}}\right)$$

$$W_{\text{swept}}(\theta) = \begin{cases} W_{\text{req}} \cos\theta + L_{\text{req}} \sin\theta, & 0 < \theta < \arctan\!\left(\dfrac{L_{\text{req}}}{W_{\text{req}}}\right) \\ D_{\text{turn}}, & \theta \ge \arctan\!\left(\dfrac{L_{\text{req}}}{W_{\text{req}}}\right) \end{cases}$$

特别地，在晶圆厂最常见的 **90° 直角转弯**（$\theta = \frac{\pi}{2}$）以及掉头（$\theta = \pi$）情形下，由于 $\theta \ge \arctan(L_{\text{req}}/W_{\text{req}})$，所需净空即等于对角线扫掠直径 $D_{\text{turn}}$。

该转角合法的充要条件为两侧相接巷道的较窄宽满足：

$$\min\!\big(W_{\text{aisle}}(u, v),\; W_{\text{aisle}}(v, w)\big) + \varepsilon \ge W_{\text{swept}}(\theta)$$

若不满足，`check_turn()` 记录拒收码 **`SWEPT_TURN_VIOLATION`**，并定位到精确的三节点转角标识 `"u>v>w"`。

> **工程关键点（入边朝向状态图）**：为避免在普通节点图上漏检转角或误杀“换方向直入”的合法路径，[`planner/graph.py`](../../planner/graph.py) 将搜索状态定义为有向入边 `(prev -> at)`。建图阶段即一次性调用 `check_edge()` 与 `check_turn()` 剪枝所有非法边和非法转向，保证三大搜索算法绝不会输出违规路径，也不会漏掉“绕行后直线进入窄口”的合法解。

### 1.4 几何最短路拒因诊断机制（`explain_shortest()`）

为了向评委严格证明“几何最短路径确实不可用”而非仅偶然挑了一条违规等价短路径，`explain_shortest()` 在原图上按整数微米边长（`round(length_m * 1e6)`）执行最短路搜索，并以**违规数最少作为同长路径的次级决胜条件**。因此，只要 `ShortestPathReport.rejected == True`，就严格保证了**所有几何最短路径均至少违反一项空间约束**。

---

## 2. 车型参数表（2/18 前合成占位与扩展参考）| Robot Class Profiles

以下参数全部源自 [`configs/robot_classes/micron_placeholder.json`](../../configs/robot_classes/micron_placeholder.json)。**前 3 类 Micron 车型明确为 2027-02-18 Briefing 前的合成占位参数**，后 2 类为 Yuki 模块化搬运扩展示例参数：

| 车型 ID | 名称 | 物理尺寸 $W \times L$ (m) | 单侧净距 $c_{\text{safe}}$ (m) | 直行所需净宽 $W_{\text{req}}$ (m) | 90° 扫掠直径 $D_{\text{turn}}$ (m) | 最高限速 $v_{\max}$ (m/s) | 数据来源标注 |
|---|---|---:|---:|---:|---:|---:|---|
| `class_a` | Micron Class A (Compact) | `0.60 × 0.80` | `0.15` | `0.90` | `1.421` | `1.50` | **合成占位参数（2/18 后替换）** |
| `class_b` | Micron Class B (Standard) | `0.80 × 1.00` | `0.20` | `1.20` | `1.844` | `1.20` | **合成占位参数（2/18 后替换）** |
| `class_c` | Micron Class C (Heavy/Wide) | `1.30 × 1.70` | `0.25` | `1.80` | `2.843` | `0.80` | **合成占位参数（2/18 后替换）** |
| `yuki_1x1` | Yuki 1×1 Solo | `0.70 × 0.65` | `0.20` | `1.10` | `1.521` | `1.20` | Yuki 扩展示例占位 |
| `yuki_1x2` | Yuki 1×2 Duo | `1.90 × 1.65` | `0.20` | `2.30` | `3.081` | `1.05` | Yuki 扩展示例占位 |

> 注：配置文件中声明的 `turn_diameter_m` 经 [`tests/test_map_loader.py`](../../tests/test_map_loader.py) 单元测试验证与 $\sqrt{(W+2c)^2 + (L+2c)^2}$ 在 `1e-3 m` 内一致（例如 `class_c`：$\sqrt{1.80^2 + 2.20^2} = \sqrt{8.08} \approx 2.8425\text{ m}$，取 `max(2.8425, 2.843) = 2.843 m`）。

---

## 3. “几何最短路径被拒绝”实测案例精讲 | Concrete Rejected Shortest Path Cases

所有案例均在合成厂区地图 [`configs/maps/sample_fab.json`](../../configs/maps/sample_fab.json)（21 节点 / 32 边，含南北主干道、中央窄捷径 `M2-M3`、内侧机台通道 `A3-G3-M3`、低速服务旁路 `P1-P2` 与禁行区 `Z1`）上实跑验证，完整定义见 [`configs/scenarios/rejected_shortest.json`](../../configs/scenarios/rejected_shortest.json)，基准实测结果见 [`benchmarks/results/latest.md`](../../benchmarks/results/latest.md)。

### 案例总览对比表

| 用例 ID | 车型 | 起终点 | 几何最短路径 | 最短路长 / 理论耗时 | 判定结果与拒收码 | 违规位置与数值依据 | 采纳可行路径 | 可行路长 / 耗时 | 代价增量（距离 / 时间） |
|---|---|---|---|---:|---|---|---|---:|---:|
| `narrow_aisle_accepts_class_b` *(对照)* | `class_b` | `S3 → G2` | `S3→M1→M2→M3→M4→G2` | `40.00 m` / `42.00 s` | **通过** (`SHORTEST_OK`) | `M2-M3`: 需 `1.20 m` ≤ 宽 `1.35 m` | `S3→M1→M2→M3→M4→G2` | `40.00 m` / `42.00 s` | `0` / `0` |
| `narrow_aisle_rejects_class_c` | `class_c` | `S3 → G2` | `S3→M1→M2→M3→M4→G2` | `40.00 m` / `50.00 s`* | **拒绝** `INSUFFICIENT_AISLE_WIDTH` | `M2-M3`: 需 **`1.80 m`** > 宽 **`1.35 m`** | `S3→S2→N1→N2→N3→N4→G4→G2` | `56.00 m` / `70.00 s` | `+16.00 m` (`+40.0%`) / `+20.00 s` (`+40.0%`) |
| `swept_turn_accepts_class_b` *(对照)* | `class_b` | `S1 → G3` | `S1→A1→A2→A3→G3` | `30.00 m` / `27.50 s` | **通过** (`SHORTEST_OK`) | `A2>A3>G3`: 扫掠 `1.844 m` ≤ 净空 `2.40 m` | `S1→A1→A2→A3→G3` | `30.00 m` / `27.50 s` | `0` / `0` |
| `swept_turn_rejects_class_c` | `class_c` | `S1 → G3` | `S1→A1→A2→A3→G3` | `30.00 m` / `37.50 s`* | **拒绝** `SWEPT_TURN_VIOLATION` | `A2>A3>G3`: 90° 扫掠 **`2.843 m`** > 净空 **`2.40 m`** | `S1→S3→S2→N1→N2→N3→M3→G3`† | `54.00 m` / `67.50 s` | `+24.00 m` (`+80.0%`) / `+30.00 s` (`+80.0%`) |
| `keep_out_rejects_diagonal` | `class_a` | `S2 → G2` | `S2→N1→N2→N3→M4→G2` | `43.314 m` / `39.31 s`* | **拒绝** `KEEP_OUT_ZONE` | `N3-M4`: 斜穿禁行区 `Z1` | `S2→N1→N2→N3→N4→G4→G2` | `48.00 m` / `40.00 s` | `+4.686 m` (`+10.8%`) / `+0.69 s` (`+1.8%`) |

> \*“理论耗时”指忽略空间约束、强行沿被拒几何最短路以边限速与车速较小值行驶的计算参考值，用于量化绕行代价增量。<br>
> †在 `swept_turn_rejects_class_c` 中，Dijkstra 与 A\* 选中 `S1→S3→S2→N1→N2→N3→M3→G3`，D\* Lite 选中等代价路径 `S1→A1→M1→N1→N2→N3→M3→G3`，二者总长均为 `54.00 m`、总耗时均为 `67.50 s`，且最后均以 **`N3→M3→G3`** 零度直行进入 `G3`。

### 3.1 案例一：窄巷道净宽不足拒收（`INSUFFICIENT_AISLE_WIDTH`，`S3 → G2`）

- **物理背景**：中央通道 `S3 — M1 — M2 — M3 — M4 — G2` 为东西向直线捷径（总长 `40.00 m`），其中 `M2-M3` 段为仅 `1.35 m` 宽的窄捷径（`kind: narrow_shortcut`）。
- **对照组（`class_b`）**：所需直行净宽 $0.80 + 2 \times 0.20 = 1.20\text{ m} \le 1.35\text{ m}$，安全通过该捷径，耗时 `42.00 s`（5 段中 4 段 `8 m @ 1.0 m/s` 共 `32 s` + 窄段 `8 m @ 0.8 m/s` 耗时 `10 s`）。
- **宽车拒收（`class_c`）**：所需直行净宽 $1.30 + 2 \times 0.25 = 1.80\text{ m} > 1.35\text{ m}$，缺口达 `0.45 m`。规划器在 `M2-M3` 触发 `INSUFFICIENT_AISLE_WIDTH` 并拒绝中央捷径，自动转走北侧宽主干道 `S3→S2→N1→N2→N3→N4→G4→G2`（全程巷道宽 `3.40 m`），以 `+16.00 m` / `+20.00 s` 的可控增量确保零碰撞。
- **三算法实测一致性**：Dijkstra、A\*、D\* Lite 均返回完全相同的 `56.00 m` / `70.00 s` 可行解（A\* P50 求解耗时 `0.028 ms`，展开 22 状态）。

### 3.2 案例二：直行可进但 90° 转角扫掠越界拒收（`SWEPT_TURN_VIOLATION`，`S1 → G3`）

- **物理背景**：目标工位 `G3(24, 6)` 位于南侧主干道 `A3(24, 0)` 与中央轴 `M3(24, 10)` 之间的内侧机台通道上，巷道 `A3-G3` 与 `G3-M3` 宽度均为 `2.40 m`。
- **为什么该案例极具说服力**：重型宽车 `class_c` 的直行所需净宽为 `1.80 m <= 2.40 m`，**如果规划器只做直行净宽检查，就会错误地放行 `S1→A1→A2→A3→G3`（30.00 m）**！
- **转角扫掠数值推导**：从 `A2(16, 0)` 经 `A3(24, 0)` 左转 90° 进入 `G3(24, 6)` 时，车体扫掠宽度达到对角线直径：
  $$D_{\text{turn}}(\text{class\_c}) = \max\!\left(\sqrt{1.80^2 + 2.20^2},\; 2.843\right) = 2.843\text{ m} > \min(3.60,\, 2.40) = 2.40\text{ m}$$
  超宽 `0.443 m`，被 `check_turn("A2", "A3", "G3")` 精准拒收（`SWEPT_TURN_VIOLATION`）。
- **朝向感知图如何找到“直入”合法解**：由于 `PlanningGraph` 保留了入边朝向状态，规划器发现从北侧 `N3(24, 18) → M3(24, 10) → G3(24, 6)` 为正南向 **0° 直行**进入 `2.40 m` 通道（无需在 `2.40 m` 巷道口转弯；此前在 `N2→N3→M3` 的 90° 转角两侧巷道宽均为 `3.40 m >= 2.843 m`，完全合法）。最终输出 `54.00 m` / `67.50 s` 安全路线，且经 `tests/test_constraints.py` 全路径复检零违规。

### 3.3 案例三：工艺禁行区斜穿拒收（`KEEP_OUT_ZONE`，`S2 → G2`）

- **物理背景**：地图中 `N3(24, 18)` 到 `M4(32, 10)` 存在一条斜向捷径 `N3-M4`（长 `11.314 m`，宽 `3.00 m`），恰好穿过受限工艺区多边形 `Z1`（坐标 `[26.5, 12.5]` 至 `[29.5, 15.5]`）；此外 `M4-N4` 被直接标记为 `keep_out: true`。
- **拒收与绕避**：即使是对空间要求最宽松的小型车 `class_a`（`W_req = 0.90 m`），`S2→N1→N2→N3→M4→G2`（`43.314 m`）也因线段 `N3-M4` 与 `Z1` 距离为 `0.0 m` 被判 `KEEP_OUT_ZONE`。规划器自动绕经北侧外环 `S2→N1→N2→N3→N4→G4→G2`（`48.00 m`，耗时 `40.00 s`，仅多 `0.69 s`）。

---

## 4. 一键复现命令 | Reproducibility Commands

在仓库根目录使用 Python 3.11+ 直接执行以下命令（零第三方依赖）：

```bash
# 案例一：窄巷道净宽拒收（Class C vs Class B 对照）
python -m planner.cli --robot class_c --start S3 --goal G2 --lang zh
python -m planner.cli --robot class_b --start S3 --goal G2 --lang zh

# 案例二：直行可进但 90° 转角扫掠越界拒收（含 JSON 结构化输出）
python -m planner.cli --robot class_c --start S1 --goal G3 --lang zh
python -m planner.cli --robot class_c --start S1 --goal G3 --json

# 案例三：工艺禁行区斜穿拒收
python -m planner.cli --robot class_a --start S2 --goal G2 --lang zh

# 运行全部空间约束与场景单元测试（含 14 项约束专项测试）
python -m unittest tests.test_constraints -v
```

> 网页可视化对照：离线打开 [`simulation/index.html`](../../simulation/index.html) 后，预设按钮 1（窄巷拒收）以及工具栏中的“紧转角拒因”“禁行区拒因”快捷按钮亦可直观演示三类拒因（注：网页使用独立示例图与较大号占位车型，数值与上表不同；CLI 指定 `configs/maps/web_demo.json` 与 `configs/robot_classes/web_demo.json` 即可复现网页 Python 核心模式的结果）。

---

## 5. 2027-02-18 Micron Briefing 后扩展清单 | Post-Briefing Extension Checklist

待 **2027-02-18** 拿到 Micron 官方地图与 3 类正式车型规格后，空间约束模块按以下清单增量演进（对应 WBS `A5` / `A6` / `B4`）：

1. **官方参数无损替换**：以官方 3 类规格文件（如 `configs/robot_classes/micron_official.json`）替换 `micron_placeholder.json`，重新运行 `explain_shortest()` 挖掘并归档官方厂区图上的“几何最短路被拒”代表性案例。
2. **单向巷道与通行方向规则**：若官方晶圆厂存在单向洁净走廊，在 `Edge` 增补方向属性并在 `PlanningGraph` 中仅生成合法单向入边状态。
3. **最小转弯半径与非完整运动学扩展**：若官方车型为阿克曼/非原地转向底盘，在 `ConstraintValidator.check_turn()` 引入最小转弯半径 $R_{\min}$ 与转角圆弧包络校验，必要时启用 WBS `A5` 离散朝向状态空间 $(x, y, \theta)$ 搜索。
4. **精确多边形扫掠面积校验**：针对偏心载台或异形长件（如 `1×2` 协同载台），将当前中心点圆形扫掠升级为离散旋转步进多边形扫掠（Swept Polygon）碰撞检测，在保持毫秒级建图开销的前提下消除保守过近似。
5. **非均匀净距与特殊工艺缓冲带**：支持按边或区域覆写差异化安全净距（例如高洁净度光刻区加大侧向净距 $c_{\text{safe}}$）。
