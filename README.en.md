# Yuki-Robot

[简体中文](README.md) · **English**

Competition workspace for the MMY two-wheel-legged robot in the NAISC 2027 Micron track. The planner uses one factory layout to compare single-robot transport for small loads, coordinated transport for oversized loads, and waiting versus rerouting around a blocked aisle.

**Team** · LUCA · ZOEY · YUCHEN · AIKO

## Start here

- [English online demo](https://miemiess.github.io/Yuki-Robot/?lang=en) · [中文在线演示](https://miemiess.github.io/Yuki-Robot/?lang=zh) · [Offline HTML](simulation/index.html). Pick a robot class, click any start and goal, and block an aisle to compare three algorithms and waiting versus detouring. To run offline, clone or download the repository and open the HTML file in a browser.
- [Micron development plan (Chinese)](docs/NAISC-2027-Micron-开发计划.md) covers the standalone demo, ROS 2 integration, single- and dual-robot validation, and the finals.
- [Original robot proposal (Chinese)](docs/方案企划.md) and [draft communications protocol (Chinese)](docs/protocol/README.md) document the early modular transport goals and interfaces. Historical dual-board wiring is listed under the corresponding hardware revision.

## Repository layout

| Directory | Contents |
|---|---|
| [`planner/`](planner/) | Standard-library Python planner and CLI: Dijkstra, A*, D* Lite, spatial constraints, wait-versus-detour decisions. Commands are in [README section 6.1](README.md#61-quick-start--快速上手). |
| [`configs/`](configs/) | Synthetic map, placeholder robot classes, and test scenarios. |
| [`benchmarks/`](benchmarks/) | Timing comparison script and [measured results](benchmarks/results/latest.md). |
| [`tests/`](tests/) | Unit and scenario tests. |
| [`simulation/`](simulation/) | Standalone bilingual demo with an example map, load footprints, and speeds. |
| [`docs/`](docs/) | Competition plan, original proposal, load estimates, and draft communications protocol. |
| [`hardware/cad/`](hardware/cad/) | [Solo R3 DD offline viewer](hardware/cad/solo-r3-dd/Solo-R3-DD.html) and [Solo R4.1 DD](hardware/cad/solo-r41-dd/README.md) assembly, models, renders, and geometry checks. |
| [`hardware/pcb/`](hardware/pcb/) | [2in1 R4.1](hardware/pcb/v2-midsize/2in1-R4.1/README.md) reviews, schematics, BOM, board files, and historical V2.1F interfaces. |
| [`firmware/platformio-eval/`](firmware/platformio-eval/) | PlatformIO compilation examples for the earlier dual-board setup. Check the R4.1 pinout and bring-up procedure before porting them. |
| [`licenses/`](licenses/) | Third-party license notices retained from the original project. |

## Status

The Python planner v0.1 and the standalone demo run offline on synthetic maps with placeholder robot classes. ROS 2 integration, payload validation, and physical dual-robot coordination remain development work. Hardware documents are design review material. Refer to the appropriate revision's review and bench records for its hardware status. Micron's three official robot profiles and case materials will follow the contest briefing. [Competition website](https://naisc.aisingapore.org/#eligibility)

The robot reference files were selected from MMY-TwoWheelRobot. Some historical references are plain text where the corresponding files were omitted from this repository. See the [original proposal](docs/方案企划.md) and [upstream license notice](licenses/mini-wheel-foot-robot-MIT.txt) for third-party attribution. A separate license has yet to be assigned to new content in this repository.
