"""Small Gaussian tray policy and a standard-library PPO update."""

from __future__ import annotations

import math
from dataclasses import dataclass

INITIAL_WEIGHTS = (-0.25, -0.18, 0.0)
SIGMA = 0.22
GAMMA = 0.97
CLIP_RATIO = 0.20
LEARNING_RATE = 0.025
PPO_EPOCHS = 4


def features(angle_rad, rate_rad_s):
    return (math.tanh(angle_rad / 0.020), math.tanh(rate_rad_s / 0.40), 1.0)


def mean_action(weights, observation):
    return sum(weight * value for weight, value in zip(weights, observation))


@dataclass(frozen=True)
class Transition:
    observation: tuple[float, ...]
    latent_action: float
    old_mean: float
    reward: float


def _returns(episode):
    values = []
    discounted = 0.0
    for step in reversed(episode):
        discounted = step.reward + GAMMA * discounted
        values.append(discounted)
    return list(reversed(values))


def ppo_update(weights, episodes):
    """Full-batch clipped surrogate with a per-tick Monte Carlo baseline."""
    samples = []
    for returns_at_tick, steps_at_tick in zip(zip(*map(_returns, episodes)), zip(*episodes)):
        baseline = sum(returns_at_tick) / len(returns_at_tick)
        samples.extend((step, value - baseline) for step, value in zip(steps_at_tick, returns_at_tick))
    scale = math.sqrt(sum(advantage**2 for _, advantage in samples) / len(samples)) + 1e-8
    for _ in range(PPO_EPOCHS):
        gradient = [0.0] * len(weights)
        for step, advantage in samples:
            mean = mean_action(weights, step.observation)
            old_error = step.latent_action - step.old_mean
            error = step.latent_action - mean
            ratio = math.exp((old_error**2 - error**2) / (2 * SIGMA**2))
            if (advantage > 0 and ratio > 1 + CLIP_RATIO
                    or advantage < 0 and ratio < 1 - CLIP_RATIO):
                continue
            slope = ratio * (advantage / scale) * error / SIGMA**2
            for i, value in enumerate(step.observation):
                gradient[i] += slope * value
        weights = tuple(w + LEARNING_RATE * g / len(samples) for w, g in zip(weights, gradient))
    return weights
