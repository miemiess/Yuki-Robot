"""Print the simulated numbers behind the Yuki formation, balance, tray and corridor claims.

    python -m benchmarks.signature_metrics

Everything except the solve times is deterministic: fixed maps, fixed seeds, no hardware.
All maps, robots, loads, friction values and sensor noise are synthetic placeholders.
"""

from __future__ import annotations

import statistics
from pathlib import Path

from planner.balance_planner import ABSOLUTE_BALANCE, FASTEST, BalancePlanner
from planner.formation import LAYOUTS, Payload, select_formation
from planner.hosmc_controller import HOSMC, PID, SMC, TurnScenario, simulate_turn
from planner.map_loader import load_map
from planner.sensor_fusion import CorridorScenario, simulate_corridor

MAPS = Path(__file__).resolve().parent.parent / "configs" / "maps"
QUERIES = (("sample_fab", "S1", "M2"), ("medium_fab", "A01", "T08BC"))
SOLVES = 50
SEEDS = range(20)


def formations() -> None:
    fab = load_map(MAPS / "sample_fab.json")
    print("## Formation, sample_fab S1 -> G1\n")
    print("| Load kg | Layout | Straight m | 90 deg m | Route m |\n|---:|---|---:|---:|---:|")
    for mass in (0.3, 2.0, 4.0):
        found = select_formation(fab, "S1", "G1", Payload(mass, 0.5, 0.5))
        robot = found.formation.robot
        print(f"| {mass} | {found.formation.layout} | {robot.required_width_m:.2f} | {robot.swept_diameter_m:.3f} "
              f"| {found.route.distance_m:.2f} |")


def balance() -> None:
    print(f"\n## Balance, 1x1, median of {SOLVES} solves\n")
    print("| Map | Mode | Route | Travel s | Peak lateral m/s2 | Peak tilt deg | Score | Solve ms |")
    print("|---|---|---|---:|---:|---:|---:|---:|")
    for name, start, goal in QUERIES:
        fab = load_map(MAPS / f"{name}.json")
        for mode in (FASTEST, ABSOLUTE_BALANCE):
            planner = BalancePlanner(fab, LAYOUTS[0], mode)
            plans = [planner.plan(start, goal) for _ in range(SOLVES)]
            p = plans[0]
            print(f"| {name} | {mode} | {'>'.join(p.path)} | {p.travel_time_s:.2f} | {p.peak_lateral_mps2:.3f} "
                  f"| {p.peak_tilt_deg:.2f} | {p.balance_score:.1f} | {statistics.median(x.solve_ms for x in plans):.3f} |")


def tray() -> None:
    print("\n## Tray controllers, default scenario (seed 41), then the range over 20 seeds\n")
    print("| Controller | Peak deg | Steady MAE deg | Recovery s | Torque variation Nm | Max lateral m "
          "| Peak deg range | Torque variation range |\n|---|---:|---:|---:|---:|---:|---:|---:|")
    for mode in (PID, SMC, HOSMC):
        r = simulate_turn(mode)
        runs = [simulate_turn(mode, TurnScenario(seed=seed)) for seed in SEEDS]
        peaks, variation = [x.peak_deg for x in runs], [x.tv_nm for x in runs]
        print(f"| {mode} | {r.peak_deg:.4f} | {r.steady_mae_deg:.4f} | {r.recovery_s:.3f} | {r.tv_nm:.2f} "
              f"| {r.max_lateral_m:.4f} | {min(peaks):.4f}-{max(peaks):.4f} | {min(variation):.2f}-{max(variation):.2f} |")


def corridor() -> None:
    print("\n## Corridor tracking through a wet patch, 1000 frames (seed 23), then the worst of 20 seeds\n")
    print("| Observation | True on route | Believed on route | Max true offset m | Max sigma m | Slip alarm ms "
          "| Worst true on route | Worst true offset m |\n|---|---:|---:|---:|---:|---:|---:|---:|")
    for fused in (False, True):
        r = simulate_corridor(fused)
        runs = [simulate_corridor(fused, CorridorScenario(seed=seed)) for seed in SEEDS]
        alarm = "-" if r.detection_ms is None else f"{r.detection_ms:.0f}"
        print(f"| {'wheel + gyro + scan' if fused else 'wheel only'} | {r.true_ratio:.1%} | {r.estimated_ratio:.1%} "
              f"| {r.max_true_m:.4f} | {r.max_sigma_m:.4f} | {alarm} | {min(x.true_ratio for x in runs):.1%} "
              f"| {max(x.max_true_m for x in runs):.4f} |")


if __name__ == "__main__":
    formations()
    balance()
    tray()
    corridor()
