# Yuki 阶段 1 MuJoCo 刚体验证

这是可选的洁净室差速 AMR 与主动托盘仿真。MuJoCo 解算自由底盘、两只驱动轮、带单轴铰链的托盘总成与巷道障碍刚体。PID、一阶 SMC、HOSMC 和 RL 比较的是托盘滚转控制，四组共享底盘速度和路径跟踪回路。

## 复现

在仓库根目录打开 PowerShell。以下命令在系统临时目录创建相互独立的零依赖和物理环境。已有相同版本的环境可直接用其 Python 执行相应命令。

```powershell
$env:PYTHONDONTWRITEBYTECODE = '1'
$simTemp = Join-Path ([IO.Path]::GetTempPath()) ('yuki-mujoco-' + [guid]::NewGuid())
python -m venv (Join-Path $simTemp 'clean')
python -m venv (Join-Path $simTemp 'physics')
$cleanPython = Join-Path $simTemp 'clean/Scripts/python.exe'
$physicsPython = Join-Path $simTemp 'physics/Scripts/python.exe'
& $physicsPython -m pip install 'mujoco==4.2.0'
& $cleanPython -m unittest discover -s tests -p 'test_*.py'
& $physicsPython -m unittest discover -s tests -p 'test_*.py'
& $physicsPython -m simulation.mujoco.run_physics_eval --output (Join-Path $simTemp 'results')
& $cleanPython scripts/repo_guard.py
```

实测版本为 Windows x64、CPython 3.12.16、MuJoCo 4.2.0、NumPy 2.5.5（MuJoCo 的依赖）。评测、PPO 更新与导出都可在 CPU 上复现。评测目录包含 `metrics.json` 和 12 条 `<controller>-<seed>.json`，每条含 0–6 s 的 361 帧。使用 `--seeds` 可指定独立评测种子，`--train-iterations` 可调整更新次数。带依赖的测试实际编译 MJCF 并步进，零依赖环境仍执行 XML、接口、噪声计划和轨迹格式测试。

## 模型与试验

| 项目 | 设定 |
| --- | --- |
| 刚体及质量 | 底盘 12 kg，两轮各 0.55 kg，托盘含载荷 1.5 kg，障碍 2 kg。各刚体质心与主惯量见 MJCF |
| 差驱与托盘 | 轮半径 0.080 m，轮距 0.430 m，两个低阻球形支撑近似脚轮。托盘绕局部 +X 滚转，弹簧 7 N·m/rad，阻尼 0.4 N·m·s/rad，转角限位 ±0.32 rad |
| 时钟与执行器 | 0.002 s 刚体步，100 Hz 零阶保持控制，12 ms 一阶力矩滞后。每步更新 `u += (1-exp(-dt/tau))*(target-u)`，轮电机各限 ±6 N·m，托盘限 ±1.2 N·m |
| 轮地接触 | 显式左右轮地接触对，`condim=3`，两个滑动轴在 1.70 至 4.20 s 切到 0.25，其余时间为 0.65。切换由统一仿真时钟触发 |
| 参考与扰动 | 6 s 固定 S 形速度参考，最高 0.8 m/s。障碍在 2.60 s 从候场位置投入 (2.03, −0.48, 0.112) m 并给定 +Y 2 m/s 初速度，随后接受 MuJoCo 摩擦及碰撞。底盘在 3.00 至 3.22 s 受 +Y 41 N 推力 |
| 传感与观测 | 100 Hz 使用 MJCF 轮编码器、托盘铰链及 IMU。编码器角量化为 4096 格/圈，角度、角速率噪声 σ 为 0.0005 rad、0.025 rad/s。底盘偏航和托盘滚转陀螺仪各有每回合恒定零偏 σ 0.003、0.002 rad/s，白噪声 σ 0.004、0.002 rad/s；托盘铰链角 σ 0.0002 rad |
| 位姿与惯性 | 每 0.2 s 可用一次底盘位姿观测，平面位置噪声 σ 3 mm、偏航 σ 0.003 rad、滚转 σ 0.001 rad。间隔内车体用轮速和偏航陀螺推算，驱动使用与地面打滑的真实轮速。两处加速度计输出含 σ 0.025 m/s² 噪声，使用最近已解算的加速度供诊断 |

每个评测种子的四组试验从相同 MJCF 和初始状态开始，预生成并共用参考、扰动计划、传感偏置和噪声序列。日志中的同种子 `scenario_sha256` 可核对输入一致性。撞击响应和传感读数随实际状态变化。三组解析控制器直接调用 `planner/hosmc_controller.py` 的 `TrayController`，包括原有的 super-twisting HOSMC。托盘反馈角来自托盘关节编码器与低频底盘滚转估计，角速度来自托盘陀螺仪。

RL 使用三权重线性高斯策略，输入为缩放后经 tanh 的带噪角度、角速度和常数。以弱 PD 权重初始化，训练动作采样标准差 0.22，潜在动作裁剪到相同力矩区间。奖励惩罚真值滚转、滚转速率和执行器力矩。每次采集 6 段真实物理回合，按折扣回报与同一控制时刻的批均值求优势，再做 4 轮 PPO 裁剪策略梯度更新。折扣 0.97，比例裁剪 0.20，步长 0.025，无价值网络。训练共 12 次更新，种子 1000–1071，独立流采样载荷总成质量 ±15%、质心高度 ±20%、两个地面摩擦系数 0.20–0.80（较小值用于湿滑时窗）、执行器时间常数 8–20 ms。评测种子为 41、73、101，冻结权重并使用策略均值。

## 实测指标

下表取三条独立评测轨迹的均值，恢复时间按种子 41、73、101 分别列出。两只轮胎的实际承载接触均读到 `contact.friction[:2] = (0.65, 0.65)`、湿滑 `(0.25, 0.25)`，结束后回到干燥系数。三组种子均产生 AMR 与动态障碍的碰撞。

| 控制器 | 峰值滚转 ° | 尾段 MAE ° | 恢复时间 s | 托盘实际力矩 TV N·m | 平面 RMSE m | 轮滑 RMS m/s | 障碍碰撞冲量 N·s |
| --- | ---: | ---: | --- | ---: | ---: | ---: | ---: |
| PID | 0.4606 | 0.0395 | — / 0 / 0 | 13.350 | 0.05555 | 0.00478 | 0.761 |
| 一阶 SMC | 0.2969 | 0.0765 | — / — / — | 412.472 | 0.05570 | 0.00449 | 0.671 |
| HOSMC | 0.2856 | 0.0468 | — / 0.020 / 1.384 | 148.698 | 0.05547 | 0.00467 | 0.729 |
| RL | 0.7100 | 0.0281 | — / 0 / 0 | 3.598 | 0.05575 | 0.00436 | 0.652 |

- 峰值与尾段误差使用托盘世界坐标滚转角的绝对值。峰值取整段最大值，尾段 MAE 取最后 1 s 的 500 个步点。
- 恢复时间从 4.20 s 湿滑结束计起，找到滚转从此一直保持在 ±0.10° 内且剩余观察时间至少 0.25 s 的最早时刻。破折号表示本次记录内未满足。
- 力矩 TV 从初始零力矩开始，按 500 Hz 求解器电机实际力矩的相邻变化量绝对值求和。
- 平面 RMSE 使用底盘与同一时刻参考的 XY 距离。轮滑 RMS 使用左右轮周速度与轮心沿车头方向投影速度的差。障碍冲量对障碍与 AMR 接触的法向力积分。

HOSMC 在本批次平均峰值最低。一阶 SMC 的力矩变化最大。PPO 权重从 `[-0.25, -0.18, 0]` 更新到约 `[-0.333179, -0.322005, 0.003636]`，评测中的尾段误差及力矩变化最低，峰值滚转最高。训练批次使用不同域样本，不能单凭批次回报变化推断泛化。

## 60 fps 视觉交换

`yuki.mujoco.trajectory.v1` 使用右手世界坐标。原点在底盘起始标称平面位置的地面，+X 初始朝前、+Y 朝左、+Z 向上。时间为秒，位置为米，角为弧度，单位四元数以 `[w,x,y,z]` 表示局部到世界旋转。

- `frame=n` 的时间直接计算为 `n/60`，从 0 开始，到仿真末时刻以内的最后一帧。以整数网格定位相邻的 500 Hz 状态，平移和关节角线性插值，姿态走四元数最短弧。例如第 1 帧在 0.016666… s，位于 0.016 s 和 0.018 s 之间，插值权重为 1/3。
- `chassis`、`tray` 和 `obstacle` 记录刚体世界位置和姿态，`tray_roll_rad` 是托盘相对底盘的关节角。以世界托盘姿态放置网格时只读关节角作遥测，以底盘下的托盘关节驱动网格时应用相对角。
- `wheel_angles_rad.left/right` 保存 MuJoCo 无限位铰链的累计角度，跨整圈保持连续。轮网格按 MJCF 中的轮心偏移挂到底盘，对局部 +Y 旋转。
- `obstacle.released` 在投入时刻切换。投入前保留候场位置，投入后从实际碰撞轨迹插值，投入瞬间的位置不跨空插值。
- Blender 可用米和 Z 向上坐标，将世界四元数赋给对象。UE5 若采用 +X 前、+Y 右、+Z 上，将位置转换为 `(x,-y,z)*100` cm，并按 `D R D` 转换旋转矩阵，`D=diag(1,-1,1)`，再生成引擎四元数。播放以 60 fps 驱动运动学对象，关闭 Chaos 刚体求解及二次碰撞。

## 标定与开发记录

质量、质心、惯量、轮胎接触及柔顺性、滚动阻力、支撑件、执行器限幅和时延、传感器频谱与偏差均为待实车标定的名义参数。载荷固定在单滚转轴托盘上，模型未包含晶圆相对载具滑移、真实脚轮转向机构或安全制动与避障。湿滑为全局时窗切换，5 Hz 位姿观测以抽样真值和噪声代替传感器重建。策略随机化仅覆盖上述四类参数，三评测种子的结果仅描述该短场景。跨版本或平台的浮点轨迹允许出现差异。

开发日志摘要草案。阶段 1 接入了雪白洁净室刚体模型、复用的 HOSMC、可复现的 PPO 更新与 60 fps 视觉轨迹。双轮实测摩擦切换、托盘受力响应和动态障碍碰撞均通过物理测试。后续可用实车辨识参数复测滚转峰值与尾段误差，并把视觉导出用于同一时标的场景回放。

# 阶段 1.5 真实规划闭环与 Blender 回放

本阶段在 `sample_fab.json` 的合成南侧走廊中，将仓库 `auto` 规划器接到 MuJoCo 轮驱动闭环。`fab_planner_loop.xml` 提供碰撞地坪、分区、实体墙和滑动障碍。运行时装入阶段 1 的底盘、两轮、托盘与传感器组件。阶段 1 仍可单独执行上面的固定 S 形实验。

## 阶段 1.5 复现

在仓库根目录运行。使用带 MuJoCo 4.2.0 的 Python 环境运行物理评测，使用 Blender 5.3 和 FFmpeg 制作影片。命令将结果放到临时目录，渲染器可通过 `--device CUDA` 选择 CUDA，也可通过 `--device-name` 指定 GPU 名称片段。中文版叠字可加 `--language zh --font` 并传入本机有权使用的 CJK 字体路径。

```powershell
$result = Join-Path ([IO.Path]::GetTempPath()) ('yuki-stage15-' + [guid]::NewGuid())
python -m simulation.mujoco.planner_bridge --output (Join-Path $result 'physics')
$replay = Join-Path $result 'physics/trajectory_hosmc_41.json'
$script = 'simulation/mujoco/render_blender_cleanroom.py'
$blender = (Get-Command blender -ErrorAction Stop).Source
& $blender -b --python-exit-code 17 --python $script -- --trajectory $replay --output (Join-Path $result 'preview') --mode preview --width 960 --height 540 --samples 16
& $blender -b --python-exit-code 17 --python $script -- --trajectory $replay --output (Join-Path $result 'stills') --mode stills --width 1920 --height 1080 --samples 64
& $blender -b --python-exit-code 17 --python $script -- --trajectory $replay --output (Join-Path $result 'frames') --mode frames --width 1280 --height 720 --fps 30 --duration 13 --samples 16
$video = Join-Path $result 'yuki-stage15-cleanroom.mp4'
ffmpeg -n -framerate 30 -start_number 0 -i (Join-Path $result 'frames/frame_%04d.png') -frames:v 390 -c:v libx264 -preset slow -crf 17 -pix_fmt yuv420p -movflags +faststart $video
ffmpeg -v error -xerror -i $video -f null -
```

`metrics.json` 含训练历史、9 次封边绕行和 1 次短封路等待结果。每次运行同时输出一份 60 fps 轨迹。轨迹记录地图及世界节点、湿区几何、墙体、实际刚体与轮角、初始路径、事件时标、重规划和实际经过节点。默认电影使用 HOSMC、种子 41。虚线表示当前规划，松绿实线是从整段底盘实测记录采样的轨迹参考，橙线表示障碍占据的边。当前进度以车体位置及屏幕仿真时钟为准，角度读数是托盘世界滚转角。Blender 按 60 Hz 导出的刚体姿态逐帧摆放几何，按原关节角旋转轮子。电影 30 fps 时按分镜均匀抽取源帧，每段速率及输出帧到物理时标的端点均可查 `render_frames.json`。物理源约 47.23 s，成片 13 s。三张静帧分别对应 1.30、7.2833 和 46.8833 s。

根目录常规发现命令为 `python -m unittest discover -s tests -p 'test_*.py'`。裸 `discover` 从仓库根目录找不到无包标记的 `tests/`。要复现裸命令的有效发现，在 PowerShell 中运行以下命令，分别对干净 Python 和 MuJoCo Python 执行。测试入口无需 Blender。

```powershell
$env:PYTHONPATH = (Get-Location).Path
Push-Location tests
python -m unittest discover
Pop-Location
```

## 路由、接触与控制口径

- 地图单位为米和米每秒，`world_xy = map_xy - (8, 0)`，比例 1:1，+X 沿南主巷、+Y 指北、+Z 向上。实际模拟 A1 → A2 → A3 → A4 及 A2 → P1 → P2 → A3 的南侧摘录。规划使用完整地图及车体名义包络、净空和转弯约束。物理路段按实际通过的节点核验，墙体碰撞包围盒和模型尺寸均可从场景和导出复核。
- 500 Hz 物理、100 Hz 控制，所有驱动使用有界力矩和一阶滞后。共用路径跟踪器使用带噪轮速和偏航 IMU 推算、5 Hz 带噪位姿修正，驱动左右轮以追踪当前合法边。PID、原有 super-twisting HOSMC 和 PPO 仅控制主动托盘的滚转轴。底盘与障碍的运动均由 MuJoCo 积分，门进入巷道由有界滑动执行器驱动。
- 干湿地坪是共面的互补几何块。湿区在世界 `x=3.0…6.4, y=−0.64…0.64 m`。地坪 geom 优先级 2 高于轮胎，脚轮仿真支撑优先级 3 保留低拖曳。两轮各自按真实接触的地坪块采用双切向 0.65 或 0.25。只统计法向承载超过 0.1 N 的接触，记录触点范围和接缝上同时承载的干湿接触数。另有测试将车体初始布置在横向干湿边界，使双轮在同一物理时刻分别承载于两类地坪。
- HOSMC 41 在 4.33 s 触发障碍投入，4.64 s 检测到障碍进入 A2–A3 的中心通行包络并封边。7.16 s 到 A2 进行 `auto` 重规划，直接剩余路线 16 m、12.80 s，绕行 24 m、33.07 s，临界清障时间 20.27 s。45 s 的封路估计对应 57.80 s 等待方案，实跑选择 A2 → P1 → P2 → A3 → A4 并于 46.48 s 抵达。2 s 清障估计对应 14.80 s 等待方案，实跑选择停车，实测停车位移 0.013 m，门于 9.76 s 退出通行包络，24.19 s 沿 A3 抵达 A4。门运动产生约 0.60 s 的额外开放延迟，已由位置反馈核查。
- 物理评测种子 41、73、101。各控制器共用模型、任务、初始状态、噪声序列、门策略、两次横向推力和执行器限幅。PPO 在 CPU 上从三权重高斯策略初始化，以 1000–1035 的独立种子训练 6 批，每批 6 条、每条 22 s，共 79,200 次控制交互。沿用标准库 PPO 裁剪更新，依据仿真滚转、角速度和力矩计算奖励，随机化托盘质量、质心、干湿滑动摩擦与电机时间常数。评测冻结最终均值策略权重 `[-0.286211, -0.272378, 0.004389]`。

## 阶段 1.5 实测结果

Windows x64、Intel Core i9-14900HX、Python 3.12.16、MuJoCo 4.2.0。下表对每种控制器的三次长封路评测取均值，净距取各组观测最小值。到达指进入目标 0.065 m 且速度低于 0.12 m/s。终点误差在此后 0.75 s 采集。路径 RMSE 以当前已授权线段为参考，轮滑 RMS 和滚转采用全程物理采样。力矩 TV 为托盘电机相邻实测力矩变化的绝对值之和。

| 托盘控制器 | 抵达 s | 终点误差 m | 路径 RMSE m | 轮滑 RMS m/s | 滚转峰值 ° | 滚转 MAE ° | 力矩 TV N·m | 障碍 / 墙最小净距 m |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| PID | 46.61 | 0.0181 | 0.1343 | 0.03835 | 0.2029 | 0.0441 | 91.08 | 3.4915 / 0.6728 |
| HOSMC | 46.58 | 0.0169 | 0.1335 | 0.03807 | 0.2415 | 0.0483 | 1177.05 | 3.4906 / 0.6712 |
| PPO | 46.61 | 0.0186 | 0.1333 | 0.03840 | 0.3833 | 0.0427 | 19.12 | 3.4912 / 0.6734 |

九次绕行与一次等待均抵达，障碍及墙接触计数为零。等待场景最小障碍净距 0.5082 m。HOSMC 41 左右轮在 2.546 s 首次于 `x≈3.000 m` 采得承载湿接触，法向力分别 36.44 N 和 35.31 N，5.242 s 在 `x≈6.400 m` 恢复干接触。对照测试另验证门接触能对车体产生冲量。PID 的平均滚转峰值最低，PPO 的平均滚转 MAE 与力矩变化量最低且峰值最高。

这是合成地图的仿真摘录。地面、车体、托盘、脚轮和障碍参数待实车标定，规划 ETA 假设边限速行驶，实跑还含加减速、节点停车和转向。5 Hz 位姿修正、障碍检测与清障估计使用仿真状态及已知几何。训练域变化有限，三评测种子只覆盖一个布局、单个闭塞和两种清障时长。Blender 的玻璃、设备外观、照明、镜头和叠字为展示几何。设备参数与环氧接触系数的工厂实测、实体车安全验证和赛道验收均仍待开展。

开发日志草案（2026-12-28）。阶段 1.5 接通 `auto` 规划、空间接触与轮驱动，完成南侧巷道长封路绕行和短等待回归，复用 PID/HOSMC 并完成小型 PPO 实训对照。用同一物理轨迹完成 Blender Cycles OptiX 成片及三张静帧。
