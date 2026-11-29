#!/usr/bin/env python3
"""Paired hoop check: incumbent vs challenger on shared starts (hoop_cem_host.sh MODE=paired).

Per start, the challenger wins if episode_rank.better(challenger, incumbent).
Equal keys (for example both missed with no verdict) are ties and leave the
sign test. Writes OUT/paired_report.json.
"""
import glob
import json
import os
import statistics
import sys

OUT = sys.argv[1] if len(sys.argv) > 1 else "/root/log/coral_hoop_paired_g01_20261129"
sys.path.insert(0, "/root/udrone_boat/experiments")
import episode_rank as er  # noqa: E402


def load(arm):
    eps = {}
    for p in glob.glob(os.path.join(OUT, arm, "ic_*", "summary.json")):
        j = int(os.path.basename(os.path.dirname(p)).split("_")[-1])
        eps[j] = json.load(open(p))
    return eps


inc, chal = load("incumbent"), load("challenger")
rows, wins, losses, ties, diffs = [], 0, 0, 0, []
for j in sorted(set(inc) | set(chal)):
    a, b = chal.get(j), inc.get(j)
    if a is None or b is None:
        rows.append({"ic": j, "missing": "challenger" if a is None else "incumbent"})
        continue
    ka, kb = er.key_for(a), er.key_for(b)
    out = "win" if ka < kb else ("loss" if kb < ka else "tie")
    wins += out == "win"
    losses += out == "loss"
    ties += out == "tie"
    sa, sb = a.get("hoop_sim_s"), b.get("hoop_sim_s")
    if a.get("hoop_pass") and b.get("hoop_pass") and sa is not None and sb is not None:
        diffs.append(float(sa) - float(sb))
    rows.append({
        "ic": j, "phase_s": b.get("ic_phase_s"), "outcome": out,
        "chal": {"pass": a.get("hoop_pass"), "sim_s": sa, "key": list(ka)},
        "inc": {"pass": b.get("hoop_pass"), "sim_s": sb, "key": list(kb)},
    })

m = wins + losses
rep = {
    "out": OUT, "pairs": len(rows), "wins": wins, "losses": losses, "ties": ties, "m": m,
    "sign_test_p": er.sign_test_p(wins, m),
    "pass": {"challenger": sum(1 for s in chal.values() if s.get("hoop_pass")),
             "incumbent": sum(1 for s in inc.values() if s.get("hoop_pass"))},
    "sim_s_diff_both_passed": {
        "n": len(diffs),
        "mean": statistics.mean(diffs) if diffs else None,
        "median": statistics.median(diffs) if diffs else None,
    },
    "rows": rows,
}
json.dump(rep, open(os.path.join(OUT, "paired_report.json"), "w"), indent=2)

for r in rows:
    if "missing" in r:
        print(f"ic {r['ic']:02d} missing {r['missing']}")
        continue
    print(f"ic {r['ic']:02d} phase {r['phase_s']}  chal pass={r['chal']['pass']} sim_s={r['chal']['sim_s']}"
          f"  inc pass={r['inc']['pass']} sim_s={r['inc']['sim_s']}  -> {r['outcome']}")
print(f"challenger W={wins} L={losses} T={ties} of m={m}  p={rep['sign_test_p']:.3f}  "
      f"passes chal {rep['pass']['challenger']} inc {rep['pass']['incumbent']}  "
      f"sim_s diff (chal-inc, both passed) {rep['sim_s_diff_both_passed']}")
