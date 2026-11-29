"""Paper §order: total order over mission episodes (ROS-free)."""
from __future__ import annotations

from typing import Any, Dict, List, Optional, Sequence, Tuple

# Completed-stage ranks: detach, tag, hoop, latch.
STAGE_KEYS = ("detach", "tag", "hoop", "latch")


def stages_complete(summary: Dict[str, Any]) -> int:
    """How many of detach / tag / hoop / latch finished."""
    steps = {s.get("type"): s for s in (summary.get("steps") or []) if isinstance(s, dict)}
    n = 0
    dock = steps.get("dock")
    if dock and dock.get("ok"):
        n += 1
    approach = steps.get("approach_tag")
    if approach and approach.get("ok"):
        n += 1
    elif summary.get("short"):
        # Short rendezvous episode has no tag step; count as done for ranking span.
        pass
    hoop = steps.get("hoop")
    if hoop and hoop.get("ok"):
        n += 1
    if summary.get("latched") or (
        steps.get("rendezvous") and steps["rendezvous"].get("ok")
    ):
        n += 1
    return n


def weld_miss_m(summary: Dict[str, Any]) -> float:
    """Horizontal distance of final AUV pose to final boat pose (nest proxy)."""
    final = summary.get("final") or {}
    boat = final.get("boat_xyz")
    auv = final.get("auv_xyz")
    if not boat or not auv:
        return 1e6
    return float(((boat[0] - auv[0]) ** 2 + (boat[1] - auv[1]) ** 2) ** 0.5)


def unsafe(summary: Dict[str, Any]) -> bool:
    return bool(summary.get("collision") or summary.get("geofence") or summary.get("unsafe"))


def rank_key(summary: Dict[str, Any]) -> Tuple:
    """Lower is better (sort ascending). Matches paper §order."""
    bad = 1 if unsafe(summary) else 0
    stages = stages_complete(summary)
    latched = 1 if summary.get("latched") else 0
    miss = weld_miss_m(summary) if not latched else 0.0
    # Prefer shorter detach→latch among complete missions.
    dur = float(summary.get("mission_s") or summary.get("duration_s") or 1e9)
    if not latched:
        dur = 1e9
    return (bad, -stages, -latched, miss, dur)


def hoop_rank_key(summary: Dict[str, Any]) -> Tuple:
    """Hoop-only episodes (variant hoop): pass, no ring touch, closest approach, sim time.

    A pass that scraped the tube ranks below every clean pass, however fast.
    Verdicts written before ``ring_touch_n`` existed count as untouched.
    """
    bad = 1 if unsafe(summary) else 0
    stages = stages_complete(summary)
    passed = 1 if summary.get("hoop_pass") else 0
    verdict = summary.get("hoop_verdict") or {}
    touched = 1 if int(verdict.get("ring_touch_n") or 0) > 0 else 0
    miss = 0.0 if passed else float(verdict.get("real_miss_m") or 1e6)
    sim_s = summary.get("hoop_sim_s")
    dur = float(sim_s) if passed and sim_s is not None else 1e9
    return (bad, -stages, -passed, touched, miss, dur)


def key_for(summary: Dict[str, Any]) -> Tuple:
    return hoop_rank_key(summary) if summary.get("variant") == "hoop" else rank_key(summary)


def better(a: Dict[str, Any], b: Dict[str, Any]) -> bool:
    """True if episode a outranks episode b."""
    return key_for(a) < key_for(b)


def paired_mean_rank(episodes: Sequence[Sequence[Dict[str, Any]]]) -> List[float]:
    """episodes[c][j]: candidate c on initial condition j (None if not flown).

    Candidates are ranked against each other on each j separately, so a hard
    start costs every candidate alike; returns each candidate's mean rank.
    """
    n = len(episodes)
    n_ic = max((len(e) for e in episodes), default=0)
    ranks: List[List[int]] = [[] for _ in range(n)]
    for j in range(n_ic):
        pool = [(c, episodes[c][j] if j < len(episodes[c]) else None) for c in range(n)]
        missing = {"result": "no_summary", "unsafe": False}
        ordered = sorted(pool, key=lambda cs: key_for(cs[1] or missing))
        for pos, (c, _s) in enumerate(ordered):
            ranks[c].append(pos + 1)
    return [sum(r) / len(r) if r else 1e9 for r in ranks]


def mean_rank(summaries: Sequence[Dict[str, Any]], pool: Sequence[Dict[str, Any]]) -> float:
    """Mean of one-based ranks of each summary inside pool (lower better)."""
    if not summaries:
        return 1e9
    ordered = sorted(pool, key=key_for)
    ranks = []
    for s in summaries:
        for i, o in enumerate(ordered):
            if o is s or o.get("id") == s.get("id"):
                ranks.append(i + 1)
                break
        else:
            ranks.append(len(ordered) + 1)
    return sum(ranks) / len(ranks)


def sign_test_p(wins: int, m: int) -> float:
    """Pr[Bin(m, 1/2) >= wins] under the null (exact two-sided upper tail)."""
    if m <= 0:
        return 1.0
    # Exact binomial sum.
    from math import comb
    total = 0.0
    for k in range(wins, m + 1):
        total += comb(m, k)
    return total / (2 ** m)
