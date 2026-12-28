# 系统能力、约束、工具栈、数据来源与已知局限初稿 | System Overview, Tools, Provenance & Known Limitations

> **对应官方交付物**：Deliverable `#8`（System Capabilities, Constraints, Tools, Data Sources, Known Limitations & OSI Compliance）· **WBS 编号**：`D4`<br>
> **文档状态**：Phase 1 v0.1 初稿（面向 2027-02-18 Micron Challenge Briefing 前评审与队内对齐；官方题包接入后在 WBS `D5` 冻结终版）<br>
> **配套参考**：[项目主页](../../README.md) · [系统架构与数据流](../architecture-and-dataflow.md) · [空间约束分析](spatial-constraints-analysis.md) · [障碍决策分析](obstacle-decision-analysis.md) · [2/18 Briefing 提问清单](../briefing-questions-2027-02-18.md)

---

## 1. 系统核心能力清单 | System Capabilities Matrix

| 能力域 | 当前已达成能力（已实现并经测试验证） | 计划增量能力（2/18 Briefing 后与冲刺期） | 对应 WBS |
|---|---|---|---|
| **点对点路径规划** | 支持加载任意合法 JSON 地图与车型，对任意 `(start, goal)` 节点对及可选初始朝向 `arrived_from` 求解时间最优路径；结构化返回非法输入错误码（CLI 退出码 `0`/`1`/`2`） | 接入 Micron 官方地图格式与 3 类正式车型规格；若官方要求支持自由连续 `(x, y)` 起终点，增加最近边投影接入 | `A6`, `B4` |
| **空间约束建模与可解释性** | 统一校验巷道直行净宽、显式禁行边、多边形禁行区距离（含直行带与转角扫掠）及任意角度转角扫掠宽度；`explain_shortest()` 诊断所有几何最短路被拒精确原因码与数值 | 按官方规则补充单向巷道、最小转弯半径、异形载台多边形精确扫掠与差异化区域净距 | `A5`, `A6` |
| **多算法横向对比** | 在同一入边朝向状态图与时间代价模型下运行 `Dijkstra`、`Time-Weighted A*`、`D* Lite`，基准脚本强制校验三者旅行时间与决策一致；另有可选的 `corridor_alt` 与按地图结构选择后端的 `auto`（`--algo`） | 基于官方大规模地图优化数据结构与 D\* Lite 常数开销，依据实测 P50/P100 拍板决赛主求解器 | `A7`, `B5` |
| **突发障碍处理与重规划** | `decision.decide()` 支持单/多障碍封堵与已知/未知清障时间，自动计算 $T_{\text{clear}}^*$ 并输出 `CONTINUE` / `WAIT` / `DETOUR` / `SAFE_HOLD` 与中英双语解释及最近安全停靠点 | 将已有的风险加权决策原型（`risk_decision.py`）接入 CLI；补充中段突发折返机制 | `A5`, `A6` |
| **隔离测速与回归验证** | `benchmarks/run_all.py` 以 `time.perf_counter_ns()` 隔离纯求解耗时，输出场景与随机查询的 P50/P100 CSV/JSON/MD；288 项标准库 `unittest` 单元测试全部通过 | 增补官方真实规模地图压测与干净机器冷启动盲测 | `B3`, `B5`, `B6`, `E4` |
| **物理感知仿真与软件接口** | 编队、平衡、护栏、HOSMC、检滑融合的纯软件仿真；[`coupled_pipeline.py`](../../planner/coupled_pipeline.py) 耦合编队、平衡、定位不确定度、护栏与等待/绕行；[`hil_protocol.py`](../../planner/hil_protocol.py) 为软件协议层与故障注入测试；[`geometry_envelope.py`](../../planner/geometry_envelope.py) 计算扫掠与抗倾覆包络 | 均未接入 CLI 与网页求解；检滑报警、HOSMC 未接入耦合流程；未连接真实硬件，参数待标定 | `A5`, `A9` |
| **离线交互可视化** | [`simulation/index.html`](../../simulation/index.html) 零依赖双语 2D 交互演示：5 车型切换、3 组评委预设、任意起终点点选、三算法切换、点击注入障碍与清障时间滑块 | 已可通过本地 HTTP/JSON 服务（[`planner/server.py`](../../planner/server.py)）调用 Python 核心；待适配官方地图缩放/平移与决赛演示包 | `C2`, `C3`, `C4`, `C5`, `C6` |
| **可选实体/仿真扩展层** | 仓库保留 3D 装配离线查看器（[`Solo-R41-DD.html`](../../hardware/cad/solo-r41-dd/Solo-R41-DD.html)）及 `yuki_1x1` / `yuki_1x2` 占位编队模型 | 主线 v1.0 冻结后按门控推进 ROS 2 Jazzy 封装与可选模块化底盘单/双车演示（2027-05-09 最终 Go/No-Go） | `F1`–`F4` |

---

## 2. 建模约束汇总 | Summary of Modelled Constraints

| 约束类别 | 当前已建模内容 | 生效位置 |
|---|---|---|
| **静态空间约束** | 1. 巷道直行净宽 $W_{\text{aisle}} \ge W_{\text{robot}} + 2 c_{\text{safe}}$（`INSUFFICIENT_AISLE_WIDTH`）<br>2. 显式禁行边 `keep_out=true` 与禁行区多边形直行带/转角圆碰撞（`KEEP_OUT_ZONE`）<br>3. 路口任意转角 $\theta$ 扫掠包络 $W_{\text{swept}}(\theta) \le \min(W_{\text{in}}, W_{\text{out}})$，90° 处为对角线直径 $D_{\text{turn}}$（`SWEPT_TURN_VIOLATION`） | [`planner/constraints.py`](../../planner/constraints.py) · [`planner/graph.py`](../../planner/graph.py) |
| **运动学与速度约束** | 1. 边有效行驶速度受车型上限与巷道限速双重截断：$v_{\text{eff}}(e) = \min(v_{\text{robot,max}}, v_{\text{limit}}(e))$<br>2. 节点入边朝向状态 `(prev -> at)` 约束起始及途经每个路口的合法转向<br>3. 地图加载期校验 `length_m >= straight_line_distance - 1e-3`，确保欧氏下界启发式严格可采纳 | [`planner/graph.py`](../../planner/graph.py) · [`planner/map_loader.py`](../../planner/map_loader.py) |
| **动态障碍与决策约束** | 1. 动态封堵边实时置 `time[e] = inf`，支持临时限速与解除封堵恢复<br>2. 节点级停靠许可 `safe_hold` 限制（禁停节点不可原地 `WAIT`）<br>3. 已知清障时间下 $T_{\text{wait}} \le T_{\text{detour}}$ 选 `WAIT`，未知清障或超阈值选 `DETOUR`，无解时安全停靠 `SAFE_HOLD` | [`planner/decision.py`](../../planner/decision.py) |

---

## 3. 技术栈、工具链与 OSI 开源许可合规 | Tools, Stack & OSI License Compliance

为满足 NAISC 2027 **“所有使用工具与依赖必须采用无商用限制的 OSI 认可开源许可”** 红线，Yuki 核心软件严格执行极简零依赖技术选型：

| 组件层 | 工具 / 运行时 | 第三方外部依赖 | 开源许可与合规状态 |
|---|---|---|---|
| **核心规划器（`planner/`）** | Python 3.11+（开发与实测于 CPython 3.14.7） | **无（0 个第三方包，纯 Python 标准库）** | PSF License（OSI 认可，无商用限制） |
| **基准与单元测试（`benchmarks/`、`tests/`）** | Python 标准库 `unittest`、`time`、`csv`、`json`、`statistics` | **无（0 个第三方包）** | PSF License（OSI 认可，无商用限制） |
| **离线 2D 可视化（`simulation/index.html`）** | 原生 HTML5 Canvas + CSS3 + Vanilla ES6 JS | **无（零 CDN、零外部 JS/CSS 框架）** | 项目原创代码，完全离线可运行 |
| **文档与图表（`docs/`）** | Markdown + Mermaid | 无运行时依赖 | 纯文本开放格式 |
| **可选扩展层（后期 `F1`–`F4`）** | ROS 2 Jazzy（可选，不进入主线依赖） | 仅在独立扩展目录引入 | Apache-2.0（OSI 认可，无商用限制） |
| **上游历史参考归属** | 保留历史参考许可声明 [`licenses/mini-wheel-foot-robot-MIT.txt`](../../licenses/mini-wheel-foot-robot-MIT.txt) | 仅作硬件参考归属 | MIT License（OSI 认可，无商用限制） |
| **仓库根目录 `LICENSE`** | **待落盘（WBS `E2`，推荐 MIT 或 Apache-2.0）** | — | 需队长最终确认后随 `E2` 补齐，覆盖全部 NAISC 2027 原创代码与文档 |

> **合规自查结论**：截至 v0.1，仓库核心软件、基准脚本、测试与前端均**零 GPL / AGPL / CC-BY-NC 或任何商用受限依赖**，且无需联网下载模型权重或远程 API。

---

## 4. 数据来源与占位参数清单 | Data Sources & Placeholder Register

为确保评审透明性，系统严格区分**合成占位基线**与**未来官方题包数据**：

| 数据文件 / 来源 | 性质分类 | 当前内容摘要 | 替换计划 |
|---|---|---|---|
| [`configs/maps/sample_fab.json`](../../configs/maps/sample_fab.json) | **合成占位数据**（`synthetic_placeholder_until_2027_02_18_briefing`） | 21 节点 / 32 边类晶圆厂平面图，含主干道、中央窄捷径 `M2-M3`（`1.35 m`）、`2.40 m` 机台支路、低速服务旁路 `P1-P2`（`0.6 m/s`）与禁行区 `Z1` | 2027-02-18 后经适配器替换为 Micron 官方厂区图（WBS `B4`） |
| `synthetic_grid_30x30`（[`benchmarks/run_all.py`](../../benchmarks/run_all.py) 生成） | **合成压测数据** | 900 节点 / 1740 边随机混合巷宽与限速网格（固定种子 `seed=2027`） | 保留作可扩展性补充基准，并新增官方地图全量压测（WBS `B5`） |
| [`configs/robot_classes/micron_placeholder.json`](../../configs/robot_classes/micron_placeholder.json) | **合成占位数据**（`class_a`/`b`/`c`）+ **Yuki 示例占位**（`yuki_1x1`/`1x2`） | 3 类 Micron 占位尺寸与速度 + 2 类模块化扩展示例 | 2027-02-18 后替换为官方 3 类正式规格（WBS `A6`） |
| [`configs/scenarios/rejected_shortest.json`](../../configs/scenarios/rejected_shortest.json) & [`wait_vs_detour.json`](../../configs/scenarios/wait_vs_detour.json) | **合成验证场景** | 5 个空间约束对比用例 + 3 个障碍等待/绕行/全封堵用例（含假设清障时间 `8 s` / `45 s` / `null`） | 2027-02-18 后补充官方指定用例与官方清障时间口径（WBS `B4` / `D5`） |
| [`simulation/index.html`](../../simulation/index.html) 内置图与车型 | **网页端独立合成占位** | 18 节点 / 22 边示例图及较大号 `class_a/b/c` 占位尺寸 | 已导出为 [`configs/maps/web_demo.json`](../../configs/maps/web_demo.json) 供 Python 核心使用，由测试检查一致；2027-02-18 后随官方数据替换（WBS `C4`） |

---

## 5. 实测性能概览 | Measured Performance Summary (Phase 1 v0.1)

以下全部实测数据直接采自 [`benchmarks/results/latest.md`](../../benchmarks/results/latest.md)（测试环境：**Intel(R) Core(TM) i9-14900HX** / 32 逻辑核，**Windows 11**，**CPython 3.14.7**；命令 `python -m benchmarks.run_all --runs 100 --seed 2027`；纯求解耗时隔离 `perf_counter_ns()`）：

- **单元测试质量**：`python -m unittest discover -s tests -v` **288 / 288 项全部通过**（Sprint 3 为 195 项；覆盖 5 车型 × 420 节点对穷举 Oracle 最优性校验、40 轮随机图测试、D\* Lite 40 轮 × 12 步随机动态变更序列校验及全部 CLI 异常路径）。
- **核心随机查询纯求解耗时（`N = 100` 次合法查询 + 单次实时障碍封堵）**：

| 地图（规模） | 算法 | Initial P50 / P100 (ms) | Replan P50 / P100 (ms) | Expanded P50（首算 / 重算） | 备注 |
|---|---|---:|---:|---:|---|
| `sample_fab` (21 节点 / 32 边) | Dijkstra | `0.014` / `0.113` | `0.019` / `0.035` | `18` / `30` | 全量最优基线 |
| `sample_fab` (21 节点 / 32 边) | **A\*** *(默认)* | **`0.011`** / `0.080` | **`0.016`** / `0.055` | `5` / `11` | 中位数最快 |
| `sample_fab` (21 节点 / 32 边) | D\* Lite | `0.043` / `0.132` | `0.088` / `2.090` | `11` / `16` | 小图常数开销占主导 |
| `synthetic_grid_30x30` (900 节点 / 1740 边) | Dijkstra | `1.142` / `4.195` | `0.426` / `2.842` | `1378` / `502` | 展开数最多 |
| `synthetic_grid_30x30` (900 节点 / 1740 边) | **A\*** *(默认)* | **`0.406`** / `4.710` | **`0.130`** / `4.481` | `280` / `86` | 首算与重算墙钟 P50 最快 |
| `synthetic_grid_30x30` (900 节点 / 1740 边) | D\* Lite | `1.362` / `8.861` | `0.289` / `5.561` | `428` / **`42`** | 重规划展开数最少，但 Python 常数开销略高 |

- **约束预计算开销（每图每车型一次，单独统计）**：`sample_fab` P50 `3.233 ms`（P100 `5.956 ms`）；`synthetic_grid_30x30` P50 `38.888 ms`（P100 `43.918 ms`）。

---

## 6. 原创竞赛增量 vs 历史参考底座边界声明 | Provenance Boundary

为确保评委清晰审视团队在 NAISC 2027 期间的独立原创贡献，仓库资产按如下边界严格划分：

| 归属类别 | 包含目录与内容 | 定位说明 |
|---|---|---|
| **NAISC 2027 比赛原创增量（Original Competition Work）** | 全部独立路径规划核心（`planner/`）、类晶圆厂配置与场景库（`configs/`）、多算法与隔离耗时基准（`benchmarks/`）、288 项自动化单元测试（`tests/`）、双语离线 2D 交互演示（`simulation/index.html`）以及全部美光赛道技术报告、架构说明与演示文档（`docs/architecture-and-dataflow.md`、`docs/presentation/`、`docs/reports/`、`docs/briefing-questions-2027-02-18.md`、`docs/NAISC-2027-Micron-*.md`） | **100% 为 NAISC 2027 Micron 赛道全新设计与编写**，独立完成全部 8 项官方交付物 |
| **复用历史机器人底盘参考资料（Reused Reference Base）** | 既有机械结构 3D CAD 查看器与装配资料（`hardware/cad/`）、历史控制板卡评审记录（`hardware/pcb/`）、早期底盘固件验证示例（`firmware/platformio-eval/`）及早期模块化底盘企划/通信草案（`docs/方案企划.md`、`docs/protocol/`） | **仅作为可选模块化底盘 / ROS 2 扩展演示层的参考素材**，与比赛核心规划软件零耦合、不阻塞主线交付 |

---

## 7. 已知局限与演进缓解计划 | Known Limitations & Mitigation Roadmap

| # | 已知局限（Known Limitation） | 当前影响范围 | 缓解措施与演进计划（对应 WBS） |
|---|---|---|---|
| **L1** | **当前使用 2/18 前合成占位地图与车型参数** | 现有路径距离、时间与耗时数据仅代表合成基线，尚不能直接等同于官方厂区实测 | 2027-02-18 Briefing 当日解构官方题包，一周内完成非侵入式适配器（`B4`）与 3 类正式规格替换（`A6`），并冻结官方数据（`B5` / `D5`） |
| **L2** | **网页两种求解模式的 ETA 口径不同** | 内置 JS 求解器计入转弯时间；经 [`planner/server.py`](../../planner/server.py) 使用的 Python 核心不计入，因此两种模式的 ETA 和路线可能不同。两者的地图与车型参数已一致 | 根据官方规则确定转弯耗时口径后统一（WBS `A6`） |
| **L3** | **单车/单编队视角，暂不含多车时空冲突消解（MAPF）** | 当前聚焦按 3 类车型做单查询规划与障碍重规划，未对多台同时在途 AMR 进行时空避碰调度 | 在 2/18 Briefing 通过 `Q-P0-03` 向官方明确范围边界；若赛题明确要求多车避碰，可在现有时间边图上扩展时间维状态或 CBS 协调层 |
| **L4** | **起终点须为预设地图拓扑节点，不支持自由连续 `(x, y)` 坐标** | 若评委直接给出地图上非节点处的任意坐标，当前 CLI 会报 `unknown node` | 在 2/18 Briefing 通过 `Q-P1-02` 确认评委选点格式；如需连续坐标，可在适配器层增加安全区校验与最近可行边临时投影节点插入 |
| **L5** | **CLI 与网页的清障时间 $T_{\text{clear}}$ 为显式确定性输入** | 若现场实际清障时间偏离预估值，单点临界判据可能产生次优等待或过早绕行 | 当前对未知清障已安全默认 `DETOUR` / `SAFE_HOLD`；基于三角分布的风险加权决策已有原型（`risk_decision.py`，WBS `A5`）并用于软件耦合流程，尚未接入 CLI；在 `Q-P2-03` 询问官方是否提供历史统计数据 |
| **L6** | **纯 Python 下 D\* Lite 常数开销高于 A\*，且转弯检查基于弦线/圆包络** | 900 节点图上 D\* Lite 重规划展开更少（42 vs 86）但墙钟仍慢于 A\*（`0.289 ms` vs `0.130 ms`）；弯曲走廊按节点连线弦近似 | WBS `A7` 针对官方地图规模优化数据结构（数组替代字典、内联键值），以实测 P50/P100 定型主求解器；弯曲走廊可通过增密中间节点逼近 |
| **L7** | **测试地图均为合成图，且 P100 受 OS 抖动影响** | 三算法基准覆盖 21 与 900 节点，Corridor-ALT 基准另含 98、1174、3638 节点；单次最大值 P100 易受后台进程调度抖动影响 | WBS `B5` 补充官方真实地图基准，并同步记录 P50 / P95 / P100 与固定硬件环境 |
| **L8** | **可选模块化底盘 / ROS 2 加演存在硬件调试不确定性** | 实体底盘板卡试制、双车协同载荷平衡与赛场摆放条件存在客观风险 | 严格执行“独立软件优先”与 **2027-05-09 Go/No-Go 门控**（`F1`–`F4`）：硬件未达标即无缝降级为离线 3D 查看器或 RViz2 录屏，零风险保障主线得分 |
