"""Sampled active tray experiment. SI units internally, degrees in summaries.

A shallow turn is represented in the local lateral direction by a pulse
of reference acceleration. The small-angle plant includes the reaction of
the moving tray mass on a translating base. Calibrate inertia, spring,
damping, motor response and sensor spectra before interpreting these gains.
No stability or real-vehicle safety guarantee is inferred from replay.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from .balance_planner import G
from .hardware_dynamics import DRY_EPOXY, WET_EPOXY, _validate

PID, SMC, HOSMC = "PID", "SMC", "HOSMC"
TORQUE_NM = 1.2


def _clip(x: float, limit: float) -> float:
    return min(limit, max(-limit, x))


class SuperTwisting:
    """Sampled u = -lambda sqrt(|s|) sign(s) + v, dv/dt = -alpha sign(s).

    Use a linear sign boundary layer at the sensor noise scale to limit
    sample chatter. Bound the integral to available authority and freeze it
    if a further increment would drive an already saturated output outward.
    """

    def __init__(self, lam: float, alpha: float, layer: float, limit: float):
        _validate(positive=(lam, alpha, layer, limit))
        self.lam, self.alpha, self.layer, self.limit = lam, alpha, layer, limit
        self.v = 0.0

    def step(self, s: float, dt_s: float, feedforward: float = 0.0) -> float:
        _validate(positive=(dt_s,), signed=(s, feedforward))
        sign = _clip(s / self.layer, 1.0)
        raw = feedforward - self.lam * math.sqrt(abs(s)) * sign + self.v
        dv = -self.alpha * dt_s * sign
        if abs(raw) < self.limit or raw * dv < 0:
            self.v = _clip(self.v + dv, self.limit)
        return _clip(raw, self.limit)


class TrayController:
    """Positive roll needs negative torque. All variants use the same IMU.

    PID uses measured body rate and conditional integration. Nominal inertia
    ~0.045 kg m² gives ~40 rad/s natural frequency and ~0.85 damping before
    motor lag. The integral zero is slower to preserve damping. SMC and
    super-twisting share a 20/s surface pole. Allow ~4 sensor standard
    deviations for super-twisting and a wider 0.05 rad/s relay layer
    (roughly half a loaded full-torque sample) to reduce chatter.
    """

    def __init__(self, mode: str):
        if mode not in (PID, SMC, HOSMC):
            raise ValueError("unknown controller")
        self.mode = mode
        self.integral_nm = 0.0
        self.twisting = SuperTwisting(2.0, 10.0, 0.02, TORQUE_NM)

    def step(self, angle_rad: float, rate_rad_s: float, dt_s: float) -> float:
        _validate(positive=(dt_s,), signed=(angle_rad, rate_rad_s))
        if self.mode == PID:
            raw = -70 * angle_rad - 2.6 * rate_rad_s + self.integral_nm
            increment = -210 * angle_rad * dt_s
            if abs(raw) < TORQUE_NM or increment * raw < 0:
                self.integral_nm = _clip(self.integral_nm + increment, TORQUE_NM)
            return _clip(raw, TORQUE_NM)
        s = rate_rad_s + 20 * angle_rad
        if self.mode == SMC:
            return -TORQUE_NM * _clip(s / 0.05, 1.0)
        return self.twisting.step(s, dt_s)


@dataclass(frozen=True)
class TurnScenario:
    """A 12 kg base with a 1 kg sprung tray, then a centered load step.

    The added load arrives co-moving, without an impact. At 1.45 s the
    surface changes while lateral force is still demanded. Default 2.8 m/s²
    exceeds wet grip to exercise an unplanned skid, outside normal planning.
    """

    turn_mps2: float = 2.8
    wet_mu: float = WET_EPOXY
    loaded_kg: float = 0.5
    dt_s: float = 0.005
    seed: int = 41

    def __post_init__(self):
        _validate(positive=(self.dt_s, self.wet_mu), signed=(self.turn_mps2,),
                  nonnegative=(self.loaded_kg,))
        if self.dt_s > 0.01 or self.loaded_kg > 0.5 or type(self.seed) is not int:
            raise ValueError("use <=10 ms samples and the solo payload range with an integer seed")


@dataclass(frozen=True)
class TrayFrame:
    time_s: float  # end of integration step
    roll_rad: float
    rate_rad_s: float
    lateral_m: float
    lateral_rate_mps: float
    torque_nm: float
    target_nm: float
    payload_kg: float
    mu: float
    reference_mps2: float
    force_n: float
    skid: bool


@dataclass(frozen=True)
class TrayResult:
    mode: str
    peak_deg: float
    steady_mae_deg: float
    recovery_s: float | None
    tv_nm: float
    max_lateral_m: float
    frames: tuple[TrayFrame, ...]


def simulate_turn(mode: str, scenario: TurnScenario = TurnScenario()) -> TrayResult:
    """Use identical sensing, steering PD, traction clip and 12 ms motor lag.

    M a + b roll_dd = F, b a + I roll_dd = u - D roll_d - (K-bg) roll.
    Here b is the tray first mass moment above its pivot. The base tracks
    the path with e_dd = a - a_ref. Semi-implicit Euler integrates both.
    Recovery starts at pulse removal and ends on first entry into ±0.03°
    for the entire remaining record (at least 0.25 s), or None. Steady
    error is mean absolute roll over the last second. TV includes startup
    from zero and uses actual motor torque after lag and saturation.
    """
    controller = TrayController(mode)
    rng = random.Random(scenario.seed)
    dt = scenario.dt_s
    motor_fraction = 1 - math.exp(-dt / 0.012)
    roll = rate = lateral = velocity = torque = tv = 0.0
    frames = []
    turn_end = math.ceil(1.85 / dt)
    for i in range(math.ceil(5 / dt)):
        t = i * dt
        load = scenario.loaded_kg if t >= 1.2 else 0.0
        mass = 13.0 + load
        b = 0.12 + load * 0.20
        inertia = 0.03 + load * 0.20**2
        mu = scenario.wet_mu if t >= 1.45 else DRY_EPOXY
        reference = scenario.turn_mps2 if 1.0 <= t and i < turn_end else 0.0
        target = controller.step(roll + rng.gauss(0, 0.0002), rate + rng.gauss(0, 0.002), dt)
        previous = torque
        torque += motor_fraction * (target - torque)
        tv += abs(torque - previous)

        # Independent path sensors. A 4 rad/s lateral servo with ~0.9 damping.
        demand = (reference - 16 * (lateral + rng.gauss(0, 0.001))
                  - 7.2 * (velocity + rng.gauss(0, 0.003)))
        force = mass * _clip(demand, mu * G)
        moment = torque - 0.4 * rate - (7 - b * G) * roll
        roll_accel = (moment - b * force / mass) / (inertia - b * b / mass)
        accel = (force - b * roll_accel) / mass
        rate += dt * roll_accel
        roll += dt * rate
        velocity += dt * (accel - reference)
        lateral += dt * velocity
        frames.append(TrayFrame((i + 1) * dt, roll, rate, lateral, velocity, torque,
                                target, load, mu, reference, force, abs(demand) > mu * G))

    angles = [abs(math.degrees(f.roll_rad)) for f in frames]
    tail = angles[-math.ceil(1 / dt):]
    last_bad = max((i for i in range(turn_end, len(frames)) if angles[i] > 0.03),
                   default=turn_end - 1)
    first = last_bad + 1
    recovery = None
    if (len(frames) - first) * dt >= 0.25:
        recovery = frames[first].time_s - turn_end * dt
    return TrayResult(mode, max(angles), sum(tail) / len(tail), recovery, tv,
                      max(abs(f.lateral_m) for f in frames), tuple(frames))
