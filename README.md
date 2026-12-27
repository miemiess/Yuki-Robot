# Yuki-Robot

**简体中文** · [English](README.en.md)

咩咩羊双轮足机器人的 NAISC 2027 Micron 赛道参赛工作区。规划器在同一张厂区地图上比较单车小件运输、双车协作搬运，以及封堵后的等待和绕行。

**参赛组员 · Team**　LUCA · ZOEY · YUCHEN · AIKO

## 从这里开始

- [中文在线演示](https://miemiess.github.io/Yuki-Robot/?lang=zh) · [English demo](https://miemiess.github.io/Yuki-Robot/?lang=en) · [离线 HTML](simulation/index.html)。在「编队联动」里点击动作时间轴，可以查看双车直行、枢轴转向和同步等待时各车的模拟速度。离线使用时先克隆或下载仓库，再用本地浏览器打开 HTML。
- [Micron 开发计划](docs/NAISC-2027-Micron-开发计划.md)。包括独立软件、ROS 2 联调、单车与双车验证，以及决赛安排。
- [机器人项目原方案](docs/方案企划.md)和[通信协议草案](docs/protocol/README.md)。保留模块化搬运的早期目标及接口背景，早期双板接线数据见对应的硬件版本。

## 目录

| 目录 | 内容 |
|---|---|
| [`simulation/`](simulation/) | 可独立打开的双语演示。地图、车型外廓和速度为示例数据。 |
| [`docs/`](docs/) | 参赛开发计划、原项目方案、负载预算与通信草案。 |
| [`hardware/cad/`](hardware/cad/) | [Solo R3 DD 离线查看器](hardware/cad/solo-r3-dd/Solo-R3-DD.html)与 [Solo R4.1 DD](hardware/cad/solo-r41-dd/README.md) 的装配、模型、图像和几何检查。 |
| [`hardware/pcb/`](hardware/pcb/) | [2in1 R4.1](hardware/pcb/v2-midsize/2in1-R4.1/README.md) 的评审资料、原理图、BOM、板文件和历史 V2.1F 接口资料。 |
| [`firmware/platformio-eval/`](firmware/platformio-eval/) | 旧版双板 PlatformIO 编译验证，适合作为接口移植参考。R4.1 须独立核对引脚和上电流程。 |
| [`licenses/`](licenses/) | 原项目保留的第三方许可声明。 |

## 当前状态

离线模拟可独立运行。ROS 2 整车联调、底盘载荷验证和双车协同均属于后续开发。硬件资料用于工作区内设计复核，实机状态和放行项见对应版本的审查及台架记录。Micron 的三类正式车型规格和题包以赛事说明会为准。 [赛事官网](https://naisc.aisingapore.org/#eligibility)

机器人资料从 MMY-TwoWheelRobot 本地项目选取。历史文档中指向未随本项目复制的文件保留为正文标签。原项目的第三方来源和许可见[方案企划](docs/方案企划.md)与[上游许可](licenses/mini-wheel-foot-robot-MIT.txt)。本仓库新增内容的许可沿用原项目的现状，尚未单独指定。
