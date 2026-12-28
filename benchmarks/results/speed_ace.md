# Corridor-Contracted ALT A* speed benchmark

- CPU: Intel(R) Core(TM) i9-14900HX; OS: Windows-11-10.0.26300-SP0; Python: 3.14.7
- 100 queries per map, 3 repeats, seed 2027; synthetic placeholder maps

## sample_fab: 21 nodes / 32 edges

- 100 queries, 3 without a route after the blockage; all corridor_alt routes legal
- Search states 81 -> hubs 32, 4 landmarks; offline per robot: shared graph 1.8 ms, corridor index 0.4 ms

| Phase | Algorithm | P50 ms | P95 ms | P100 ms | Raw max ms | Mean expanded | Max error s | corridor_alt speedup P50 / P95 / P100 | corridor_alt expands less by |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| initial | dijkstra | 0.0171 | 0.0322 | 0.1016 | 0.8890 | 21.3 | 0.0e+00 | 0.55x / 0.71x / 1.21x | 83.0% |
| initial | astar | 0.0143 | 0.0326 | 0.0898 | 0.1545 | 7.5 | 0.0e+00 | 0.46x / 0.72x / 1.07x | 51.9% |
| initial | dstar_lite | 0.0508 | 0.1181 | 0.3639 | 0.7752 | 16.6 | 0.0e+00 | 1.64x / 2.61x / 4.33x | 78.2% |
| initial | corridor_alt | 0.0311 | 0.0453 | 0.0840 | 0.8929 | 3.6 | 0.0e+00 | - | - |
| replan | dijkstra | 0.0202 | 0.0317 | 0.0738 | 0.1659 | 27.6 | 0.0e+00 | 0.73x / 0.70x / 0.68x | 79.6% |
| replan | astar | 0.0163 | 0.0341 | 0.0565 | 2.2854 | 13.7 | 0.0e+00 | 0.59x / 0.75x / 0.52x | 58.9% |
| replan | dstar_lite | 0.0822 | 0.2060 | 0.3305 | 1.7534 | 17.6 | 0.0e+00 | 2.97x / 4.52x / 3.05x | 68.0% |
| replan | corridor_alt | 0.0277 | 0.0456 | 0.1082 | 0.3118 | 5.6 | 0.0e+00 | - | - |

## medium_fab: 98 nodes / 143 edges

- 100 queries, 10 without a route after the blockage; all corridor_alt routes legal
- Search states 372 -> hubs 176, 4 landmarks; offline per robot: shared graph 26.0 ms, corridor index 1.8 ms

| Phase | Algorithm | P50 ms | P95 ms | P100 ms | Raw max ms | Mean expanded | Max error s | corridor_alt speedup P50 / P95 / P100 | corridor_alt expands less by |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| initial | dijkstra | 0.0824 | 0.1701 | 0.6098 | 2.4148 | 113.2 | 0.0e+00 | 1.74x / 2.02x / 5.04x | 91.9% |
| initial | astar | 0.0399 | 0.1101 | 0.2027 | 0.2400 | 29.5 | 0.0e+00 | 0.84x / 1.31x / 1.67x | 68.8% |
| initial | dstar_lite | 0.1468 | 0.3279 | 0.4214 | 1.0718 | 54.5 | 0.0e+00 | 3.11x / 3.90x / 3.48x | 83.1% |
| initial | corridor_alt | 0.0473 | 0.0841 | 0.1211 | 0.3498 | 9.2 | 0.0e+00 | - | - |
| replan | dijkstra | 0.0699 | 0.1772 | 0.2011 | 0.8116 | 115.9 | 0.0e+00 | 1.97x / 2.58x / 1.61x | 92.2% |
| replan | astar | 0.0374 | 0.2491 | 0.3160 | 1.0567 | 53.1 | 0.0e+00 | 1.06x / 3.63x / 2.53x | 83.1% |
| replan | dstar_lite | 0.1961 | 0.7016 | 1.1541 | 2.5755 | 43.0 | 0.0e+00 | 5.53x / 10.23x / 9.24x | 79.1% |
| replan | corridor_alt | 0.0354 | 0.0686 | 0.1249 | 0.2068 | 9.0 | 0.0e+00 | - | - |

## synthetic_grid_30x30: 900 nodes / 1740 edges

- 100 queries, 1 without a route after the blockage; all corridor_alt routes legal
- Search states 4380 -> hubs 2139, 16 landmarks; offline per robot: shared graph 43.2 ms, corridor index 90.8 ms

| Phase | Algorithm | P50 ms | P95 ms | P100 ms | Raw max ms | Mean expanded | Max error s | corridor_alt speedup P50 / P95 / P100 | corridor_alt expands less by |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| initial | dijkstra | 0.8455 | 2.7570 | 3.5461 | 9.2245 | 1305.4 | 0.0e+00 | 5.36x / 4.84x / 2.49x | 95.8% |
| initial | astar | 0.3202 | 1.6236 | 2.9777 | 4.5488 | 380.7 | 0.0e+00 | 2.03x / 2.85x / 2.09x | 85.5% |
| initial | dstar_lite | 1.0607 | 3.8531 | 6.2121 | 8.7186 | 500.2 | 0.0e+00 | 6.72x / 6.76x / 4.36x | 89.0% |
| initial | corridor_alt | 0.1578 | 0.5699 | 1.4245 | 2.2049 | 55.1 | 0.0e+00 | - | - |
| replan | dijkstra | 0.3444 | 2.2305 | 4.3654 | 7.7683 | 684.9 | 0.0e+00 | 3.82x / 7.01x / 6.66x | 94.1% |
| replan | astar | 0.1003 | 0.9401 | 1.1573 | 2.0122 | 165.4 | 0.0e+00 | 1.11x / 2.95x / 1.77x | 75.6% |
| replan | dstar_lite | 0.2838 | 3.2430 | 10.4479 | 11.4682 | 152.3 | 2.8e-14 | 3.15x / 10.19x / 15.94x | 73.5% |
| replan | corridor_alt | 0.0902 | 0.3184 | 0.6556 | 0.9179 | 40.4 | 2.8e-14 | - | - |

## fab_1200: 1174 nodes / 1226 edges

- 100 queries, 7 without a route after the blockage; all corridor_alt routes legal
- Search states 3606 -> hubs 257, 11 landmarks; offline per robot: shared graph 356.0 ms, corridor index 6.5 ms

| Phase | Algorithm | P50 ms | P95 ms | P100 ms | Raw max ms | Mean expanded | Max error s | corridor_alt speedup P50 / P95 / P100 | corridor_alt expands less by |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| initial | dijkstra | 0.6823 | 1.7213 | 1.9579 | 3.5759 | 1022.0 | 0.0e+00 | 8.84x / 13.61x / 8.01x | 99.1% |
| initial | astar | 0.2893 | 1.2635 | 2.2584 | 3.0471 | 346.7 | 0.0e+00 | 3.75x / 9.99x / 9.24x | 97.5% |
| initial | dstar_lite | 0.7766 | 3.7555 | 4.7667 | 8.1975 | 387.2 | 0.0e+00 | 10.07x / 29.69x / 19.50x | 97.7% |
| initial | corridor_alt | 0.0771 | 0.1265 | 0.2444 | 3.9588 | 8.8 | 0.0e+00 | - | - |
| replan | dijkstra | 0.4288 | 1.5600 | 2.2996 | 3.5729 | 903.6 | 0.0e+00 | 7.38x / 11.64x / 9.02x | 98.2% |
| replan | astar | 0.2233 | 1.9962 | 2.6416 | 3.3024 | 400.2 | 0.0e+00 | 3.84x / 14.90x / 10.36x | 96.0% |
| replan | dstar_lite | 0.7702 | 3.1506 | 7.2621 | 10.2927 | 233.6 | 0.0e+00 | 13.26x / 23.51x / 28.49x | 93.2% |
| replan | corridor_alt | 0.0581 | 0.1340 | 0.2549 | 1.2315 | 15.9 | 0.0e+00 | - | - |

## fab_3600: 3638 nodes / 3815 edges

- 100 queries, 3 without a route after the blockage; all corridor_alt routes legal
- Search states 11218 -> hubs 836, 16 landmarks; offline per robot: shared graph 2203.7 ms, corridor index 39.2 ms

| Phase | Algorithm | P50 ms | P95 ms | P100 ms | Raw max ms | Mean expanded | Max error s | corridor_alt speedup P50 / P95 / P100 | corridor_alt expands less by |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| initial | dijkstra | 3.3062 | 7.3951 | 10.4530 | 13.1511 | 3901.3 | 0.0e+00 | 19.13x / 16.85x / 14.18x | 99.4% |
| initial | astar | 1.2284 | 5.4254 | 12.5088 | 15.5644 | 1404.1 | 0.0e+00 | 7.11x / 12.36x / 16.97x | 98.4% |
| initial | dstar_lite | 3.5981 | 10.7965 | 16.9399 | 19.8486 | 1553.0 | 0.0e+00 | 20.82x / 24.60x / 22.98x | 98.5% |
| initial | corridor_alt | 0.1729 | 0.4389 | 0.7373 | 2.6331 | 22.8 | 0.0e+00 | - | - |
| replan | dijkstra | 1.5025 | 5.2204 | 9.7651 | 11.9356 | 2441.0 | 0.0e+00 | 16.27x / 20.70x / 12.33x | 99.0% |
| replan | astar | 0.4996 | 3.6150 | 9.3658 | 10.4775 | 823.1 | 0.0e+00 | 5.41x / 14.33x / 11.83x | 96.9% |
| replan | dstar_lite | 1.0718 | 4.7894 | 10.1994 | 10.9861 | 312.8 | 0.0e+00 | 11.61x / 18.99x / 12.88x | 91.9% |
| replan | corridor_alt | 0.0924 | 0.2522 | 0.7920 | 0.9049 | 25.3 | 0.0e+00 | - | - |

