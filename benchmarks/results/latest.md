# Benchmark summary / 基准摘要

- CPU: Intel(R) Core(TM) i9-14900HX; OS: Windows-11-10.0.26300-SP0; Python: CPython 3.14.7
- Command: `python -m benchmarks.run_all --runs 100 --seed 2027`
- Typical = P50, Worst = P100 (observed maximum), pure solve time in ms / 纯求解耗时，单位 ms
- Maps and Micron Class A/B/C are synthetic placeholders until the 2027-02-18 briefing / 地图与三类车型均为占位数据

## Scenarios / 核心场景

| Scenario | Robot | Algorithm | Result | Feasible | Distance (m) | Travel (s) | ETA (s) | Initial P50 / P100 | Replan P50 / P100 | Expanded (initial / replan) |
|---|---|---|---|---|---:|---:|---:|---:|---:|---:|
| narrow_aisle_accepts_class_b | class_b | dijkstra | SHORTEST_OK | yes | 40.00 | 42.00 | 42.00 | 0.029 / 0.045 | — / — | 49 / — |
| narrow_aisle_accepts_class_b | class_b | astar | SHORTEST_OK | yes | 40.00 | 42.00 | 42.00 | 0.017 / 0.065 | — / — | 10 / — |
| narrow_aisle_accepts_class_b | class_b | dstar_lite | SHORTEST_OK | yes | 40.00 | 42.00 | 42.00 | 0.074 / 0.303 | — / — | 28 / — |
| narrow_aisle_rejects_class_c | class_c | dijkstra | REJECTED:INSUFFICIENT_AISLE_WIDTH | yes | 56.00 | 70.00 | 70.00 | 0.022 / 0.063 | — / — | 39 / — |
| narrow_aisle_rejects_class_c | class_c | astar | REJECTED:INSUFFICIENT_AISLE_WIDTH | yes | 56.00 | 70.00 | 70.00 | 0.028 / 0.049 | — / — | 22 / — |
| narrow_aisle_rejects_class_c | class_c | dstar_lite | REJECTED:INSUFFICIENT_AISLE_WIDTH | yes | 56.00 | 70.00 | 70.00 | 0.075 / 0.263 | — / — | 39 / — |
| swept_turn_accepts_class_b | class_b | dijkstra | SHORTEST_OK | yes | 30.00 | 27.50 | 27.50 | 0.016 / 0.125 | — / — | 24 / — |
| swept_turn_accepts_class_b | class_b | astar | SHORTEST_OK | yes | 30.00 | 27.50 | 27.50 | 0.010 / 0.015 | — / — | 5 / — |
| swept_turn_accepts_class_b | class_b | dstar_lite | SHORTEST_OK | yes | 30.00 | 27.50 | 27.50 | 0.052 / 1.554 | — / — | 17 / — |
| swept_turn_rejects_class_c | class_c | dijkstra | REJECTED:SWEPT_TURN_VIOLATION | yes | 54.00 | 67.50 | 67.50 | 0.021 / 0.190 | — / — | 36 / — |
| swept_turn_rejects_class_c | class_c | astar | REJECTED:SWEPT_TURN_VIOLATION | yes | 54.00 | 67.50 | 67.50 | 0.027 / 0.120 | — / — | 27 / — |
| swept_turn_rejects_class_c | class_c | dstar_lite | REJECTED:SWEPT_TURN_VIOLATION | yes | 54.00 | 67.50 | 67.50 | 0.057 / 0.646 | — / — | 26 / — |
| keep_out_rejects_diagonal | class_a | dijkstra | REJECTED:KEEP_OUT_ZONE | yes | 48.00 | 40.00 | 40.00 | 0.027 / 0.195 | — / — | 46 / — |
| keep_out_rejects_diagonal | class_a | astar | REJECTED:KEEP_OUT_ZONE | yes | 48.00 | 40.00 | 40.00 | 0.021 / 0.036 | — / — | 14 / — |
| keep_out_rejects_diagonal | class_a | dstar_lite | REJECTED:KEEP_OUT_ZONE | yes | 48.00 | 40.00 | 40.00 | 0.082 / 0.371 | — / — | 36 / — |
| short_clearing_wait | class_b | dijkstra | WAIT | yes | 24.00 | 20.00 | 28.00 | 0.013 / 0.202 | 0.025 / 0.203 | 16 / 40 |
| short_clearing_wait | class_b | astar | WAIT | yes | 24.00 | 20.00 | 28.00 | 0.010 / 0.079 | 0.014 / 0.065 | 4 / 9 |
| short_clearing_wait | class_b | dstar_lite | WAIT | yes | 24.00 | 20.00 | 28.00 | 0.036 / 0.050 | 0.049 / 0.197 | 10 / 18 |
| long_clearing_detour | class_b | dijkstra | DETOUR | yes | 32.00 | 40.00 | 40.00 | 0.013 / 0.049 | 0.024 / 0.147 | 16 / 40 |
| long_clearing_detour | class_b | astar | DETOUR | yes | 32.00 | 40.00 | 40.00 | 0.009 / 0.083 | 0.014 / 0.021 | 4 / 9 |
| long_clearing_detour | class_b | dstar_lite | DETOUR | yes | 32.00 | 40.00 | 40.00 | 0.035 / 0.063 | 0.049 / 0.167 | 10 / 18 |
| all_blocked_safe_hold | class_b | dijkstra | SAFE_HOLD | no | — | — | — | 0.013 / 0.021 | 0.015 / 0.152 | 16 / 26 |
| all_blocked_safe_hold | class_b | astar | SAFE_HOLD | no | — | — | — | 0.010 / 0.016 | 0.023 / 0.054 | 4 / 26 |
| all_blocked_safe_hold | class_b | dstar_lite | SAFE_HOLD | no | — | — | — | 0.035 / 0.056 | 0.057 / 0.114 | 10 / 21 |

Replan is the first re-solve after the blockage appears (the detour search). ETA includes waiting.

## Random queries with a live blockage / 随机起终点 + 动态封堵

| Map | Nodes / edges | Algorithm | N | Initial P50 | Initial P100 | Replan P50 | Replan P100 | Expanded P50 (initial / replan) | No route after blockage |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| sample_fab | 21 / 32 | dijkstra | 100 | 0.014 | 0.113 | 0.019 | 0.035 | 18 / 30 | 3 |
| sample_fab | 21 / 32 | astar | 100 | 0.011 | 0.080 | 0.016 | 0.055 | 5 / 11 | 3 |
| sample_fab | 21 / 32 | dstar_lite | 100 | 0.043 | 0.132 | 0.088 | 2.090 | 11 / 16 | 3 |
| synthetic_grid_30x30 | 900 / 1740 | dijkstra | 100 | 1.142 | 4.195 | 0.426 | 2.842 | 1378 / 502 | 1 |
| synthetic_grid_30x30 | 900 / 1740 | astar | 100 | 0.406 | 4.710 | 0.130 | 4.481 | 280 / 86 | 1 |
| synthetic_grid_30x30 | 900 / 1740 | dstar_lite | 100 | 1.362 | 8.861 | 0.289 | 5.561 | 428 / 42 | 1 |

Constraint precomputation, once per map and robot, not part of the solve times / 约束预计算（每图每车型一次）：

- sample_fab: P50 3.233 ms, P100 5.956 ms
- synthetic_grid_30x30: P50 38.888 ms, P100 43.918 ms
