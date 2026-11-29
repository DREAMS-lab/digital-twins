#!/usr/bin/env python3
"""Publish CoRAL CEM learning metrics for rqt_plot and echo.

Topics (latched, TRANSIENT_LOCAL):
  /coral/learn/status              std_msgs/String JSON
  /coral/learn/generation          std_msgs/Float64
  /coral/learn/episode             std_msgs/Float64
  /coral/learn/candidate           std_msgs/Float64
  /coral/learn/phase               std_msgs/Float64
  /coral/learn/sigma_mean          std_msgs/Float64
  /coral/learn/sigma_max           std_msgs/Float64
  /coral/learn/valid_rate          std_msgs/Float64
  /coral/learn/incumbent_complete  std_msgs/Float64
  /coral/learn/promo_wins          std_msgs/Float64
  /coral/learn/promo_blocks        std_msgs/Float64
  /coral/learn/promotions          std_msgs/Float64
  /coral/learn/mu                  std_msgs/Float64MultiArray  len 10
  /coral/learn/sigma               std_msgs/Float64MultiArray  len 10

rqt_plot example (ROS_DOMAIN_ID=84):
  ros2 run rqt_plot rqt_plot \\
    /coral/learn/sigma_mean /coral/learn/generation \\
    /coral/learn/incumbent_complete /coral/learn/promo_wins

THETA_NAMES order matches Table III (scaled mu/sigma in [0,1] / sigma units).
A future CEM runner constructs LearnPlotPublisher once and calls publish(state)
after each episode, generation update, or promotion block.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time
from dataclasses import asdict, dataclass, field
from typing import Any, Dict, List, Optional, Sequence

PHASE_IDLE = 0
PHASE_SAMPLE = 1
PHASE_FLY = 2
PHASE_UPDATE = 3
PHASE_PROMOTE = 4
PHASE_ANCHOR = 5

PHASE_NAMES = {
    PHASE_IDLE: "idle",
    PHASE_SAMPLE: "sample",
    PHASE_FLY: "fly",
    PHASE_UPDATE: "update",
    PHASE_PROMOTE: "promote",
    PHASE_ANCHOR: "anchor",
}

THETA_NAMES = (
    "chase",
    "glide",
    "flare",
    "capture",
    "aft",
    "kappa",
    "hoop_cruise",
    "gate_standoff",
    "tag_thrust",
    "turn_rate",
)
THETA_DIM = len(THETA_NAMES)

SCALAR_TOPICS = (
    ("generation", "generation"),
    ("episode", "episode"),
    ("candidate", "candidate"),
    ("phase", "phase"),
    ("sigma_mean", "sigma_mean"),
    ("sigma_max", "sigma_max"),
    ("valid_rate", "valid_rate"),
    ("incumbent_complete", "incumbent_complete"),
    ("promo_wins", "promo_wins"),
    ("promo_blocks", "promo_blocks"),
    ("promotions", "promotions"),
)

STATUS_TOPIC = "/coral/learn/status"
MU_TOPIC = "/coral/learn/mu"
SIGMA_TOPIC = "/coral/learn/sigma"
TOPIC_PREFIX = "/coral/learn"


def _finite(x: float, default: float = 0.0) -> float:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return default
    if math.isnan(v) or math.isinf(v):
        return default
    return v


def pad_theta(values: Optional[Sequence[float]], dim: int = THETA_DIM) -> List[float]:
    """Pad/truncate to dim; non-finite entries become 0.0."""
    out = [0.0] * dim
    if not values:
        return out
    for i, v in enumerate(values[:dim]):
        out[i] = _finite(v, 0.0)
    return out


def active_sigma_stats(
    sigma: Sequence[float], active: Optional[Sequence[int]] = None
) -> tuple[float, float]:
    """Mean and max of sigma over active dims (all dims if active is None/empty)."""
    if active:
        vals = [_finite(sigma[i], 0.0) for i in active if 0 <= i < len(sigma)]
    else:
        vals = [_finite(v, 0.0) for v in sigma]
    if not vals:
        return 0.0, 0.0
    return sum(vals) / len(vals), max(vals)


@dataclass
class LearnState:
    generation: float = 0.0
    episode: float = 0.0
    candidate: float = 0.0
    phase: float = float(PHASE_IDLE)
    sigma_mean: float = 0.0
    sigma_max: float = 0.0
    valid_rate: float = 0.0
    incumbent_complete: float = 0.0
    promo_wins: float = 0.0
    promo_blocks: float = 0.0
    promotions: float = 0.0
    mu: List[float] = field(default_factory=lambda: [0.0] * THETA_DIM)
    sigma: List[float] = field(default_factory=lambda: [0.0] * THETA_DIM)
    block: str = ""
    active_dims: List[int] = field(default_factory=list)
    episodes_since_promo: float = 0.0
    plan_hash: str = ""
    theta_hash: str = ""
    manifest_hash: str = ""
    note: str = ""

    def normalized(self) -> "LearnState":
        mu = pad_theta(self.mu)
        sigma = pad_theta(self.sigma)
        active = [int(i) for i in self.active_dims if 0 <= int(i) < THETA_DIM]
        if active or any(sigma):
            sigma_mean, sigma_max = active_sigma_stats(sigma, active or None)
        else:
            sigma_mean = _finite(self.sigma_mean)
            sigma_max = _finite(self.sigma_max)
        phase = int(_finite(self.phase))
        if phase not in PHASE_NAMES:
            phase = PHASE_IDLE
        return LearnState(
            generation=_finite(self.generation),
            episode=_finite(self.episode),
            candidate=_finite(self.candidate),
            phase=float(phase),
            sigma_mean=sigma_mean,
            sigma_max=sigma_max,
            valid_rate=max(0.0, min(1.0, _finite(self.valid_rate))),
            incumbent_complete=max(0.0, min(1.0, _finite(self.incumbent_complete))),
            promo_wins=_finite(self.promo_wins),
            promo_blocks=_finite(self.promo_blocks),
            promotions=_finite(self.promotions),
            mu=mu,
            sigma=sigma,
            block=str(self.block or ""),
            active_dims=active,
            episodes_since_promo=_finite(self.episodes_since_promo),
            plan_hash=str(self.plan_hash or ""),
            theta_hash=str(self.theta_hash or ""),
            manifest_hash=str(self.manifest_hash or ""),
            note=str(self.note or ""),
        )


def pack_status(state: LearnState) -> Dict[str, Any]:
    """JSON-serialisable status dict (pure; no ROS)."""
    s = state.normalized()
    phase = int(s.phase)
    return {
        "generation": s.generation,
        "episode": s.episode,
        "candidate": s.candidate,
        "phase": phase,
        "phase_name": PHASE_NAMES.get(phase, "idle"),
        "sigma_mean": s.sigma_mean,
        "sigma_max": s.sigma_max,
        "valid_rate": s.valid_rate,
        "incumbent_complete": s.incumbent_complete,
        "promo_wins": s.promo_wins,
        "promo_blocks": s.promo_blocks,
        "promotions": s.promotions,
        "episodes_since_promo": s.episodes_since_promo,
        "mu": list(s.mu),
        "sigma": list(s.sigma),
        "theta_names": list(THETA_NAMES),
        "block": s.block,
        "active_dims": list(s.active_dims),
        "plan_hash": s.plan_hash,
        "theta_hash": s.theta_hash,
        "manifest_hash": s.manifest_hash,
        "note": s.note,
    }


def pack_scalars(state: LearnState) -> Dict[str, float]:
    """Named Float64 payloads for rqt_plot (pure; no ROS)."""
    s = state.normalized()
    return {
        "generation": s.generation,
        "episode": s.episode,
        "candidate": s.candidate,
        "phase": s.phase,
        "sigma_mean": s.sigma_mean,
        "sigma_max": s.sigma_max,
        "valid_rate": s.valid_rate,
        "incumbent_complete": s.incumbent_complete,
        "promo_wins": s.promo_wins,
        "promo_blocks": s.promo_blocks,
        "promotions": s.promotions,
    }


def pack_mu_sigma(state: LearnState) -> tuple[List[float], List[float]]:
    s = state.normalized()
    return list(s.mu), list(s.sigma)


class LearnPlotPublisher:
    """Attach to any rclpy Node; publish LearnState on the /coral/learn topics."""

    def __init__(self, node):
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from std_msgs.msg import Float64, Float64MultiArray, MultiArrayDimension, String

        self._node = node
        self._Float64 = Float64
        self._Float64MultiArray = Float64MultiArray
        self._MultiArrayDimension = MultiArrayDimension
        self._String = String
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._status = node.create_publisher(String, STATUS_TOPIC, qos)
        self._scalars = {
            name: node.create_publisher(Float64, f"{TOPIC_PREFIX}/{name}", qos)
            for name, _ in SCALAR_TOPICS
        }
        self._mu = node.create_publisher(Float64MultiArray, MU_TOPIC, qos)
        self._sigma = node.create_publisher(Float64MultiArray, SIGMA_TOPIC, qos)
        self.last: Optional[LearnState] = None

    def _multi(self, values: Sequence[float]):
        msg = self._Float64MultiArray()
        dim = self._MultiArrayDimension()
        dim.label = "theta"
        dim.size = THETA_DIM
        dim.stride = THETA_DIM
        msg.layout.dim = [dim]
        msg.layout.data_offset = 0
        msg.data = [float(v) for v in values]
        return msg

    def publish(self, state: LearnState) -> LearnState:
        s = state.normalized()
        self.last = s
        status = self._String()
        status.data = json.dumps(pack_status(s), separators=(",", ":"))
        self._status.publish(status)
        for name, attr in SCALAR_TOPICS:
            msg = self._Float64()
            msg.data = float(getattr(s, attr))
            self._scalars[name].publish(msg)
        mu, sigma = pack_mu_sigma(s)
        self._mu.publish(self._multi(mu))
        self._sigma.publish(self._multi(sigma))
        return s

    def tick(self, **updates: Any) -> LearnState:
        """Merge keyword updates into the last state (or a fresh one) and publish."""
        base = asdict(self.last) if self.last is not None else asdict(LearnState())
        base.update(updates)
        return self.publish(LearnState(**base))


def _demo(period_s: float, steps: int) -> None:
    import rclpy
    from rclpy.node import Node

    os.environ.setdefault("ROS_DOMAIN_ID", "84")
    rclpy.init()
    node = Node("coral_learn_demo")
    pub = LearnPlotPublisher(node)
    # Active rendezvous block dims 0..5; hoop/approach held.
    sigma0 = [0.25] * 6 + [0.05] * 4
    mu0 = [0.5] * THETA_DIM
    state = LearnState(
        phase=float(PHASE_SAMPLE),
        block="rendezvous",
        active_dims=list(range(6)),
        mu=list(mu0),
        sigma=list(sigma0),
        note="demo",
    )
    try:
        for step in range(steps):
            gen = step // 8
            cand = step % 8
            phase = PHASE_FLY if cand < 6 else (PHASE_UPDATE if cand == 6 else PHASE_PROMOTE)
            # Collapse sigma over generations; promo staircase every 8 steps.
            shrink = 0.25 * (0.85 ** gen)
            sigma = [shrink] * 6 + [0.05] * 4
            mu = [0.5 + 0.02 * gen] * 6 + mu0[6:]
            wins = float(min(15, (step % 8) * 2)) if phase == PHASE_PROMOTE else 0.0
            blocks = float(min(20, (step % 8) * 3)) if phase >= PHASE_PROMOTE else 0.0
            state = LearnState(
                generation=float(gen),
                episode=float(step + 1),
                candidate=float(cand),
                phase=float(phase),
                valid_rate=min(1.0, 0.4 + 0.05 * gen),
                incumbent_complete=min(1.0, 0.5 + 0.03 * gen),
                promo_wins=wins,
                promo_blocks=blocks,
                promotions=float(gen // 3),
                episodes_since_promo=float(step % 24),
                mu=mu,
                sigma=sigma,
                block="rendezvous",
                active_dims=list(range(6)),
                note=f"demo step {step}",
            )
            pub.publish(state)
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(period_s)
        # Final idle latch so late rqt_plot still sees a sample.
        state.phase = float(PHASE_IDLE)
        state.note = "demo done"
        pub.publish(state)
        rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv: Optional[Sequence[str]] = None) -> None:
    p = argparse.ArgumentParser(description="CoRAL CEM learn topic publisher")
    p.add_argument(
        "--demo",
        action="store_true",
        help="publish a synthetic learning staircase for rqt_plot smoke",
    )
    p.add_argument("--period", type=float, default=0.5, help="demo period seconds")
    p.add_argument("--steps", type=int, default=40, help="demo steps")
    args = p.parse_args(argv)
    if args.demo:
        _demo(args.period, args.steps)
        return
    p.error("pass --demo to publish a synthetic staircase (CEM runner not wired yet)")


if __name__ == "__main__":
    main()
