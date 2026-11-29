#!/usr/bin/env bash
docker exec digital-twin-aquatic python3 - <<'PY'
import json, glob, os, statistics
ROOT="/root/log/coral_hoop_cem_v2_20261129"
g=json.load(open(f"{ROOT}/generation_00.json"))
print("elite_ids", g["elite_ids"])
print("ordered", g.get("ordered"))
print("mu_next", {k: round(v,3) if isinstance(v,float) else v for k,v in g["mu_next"].items()})
# per candidate mean sim_s and min clearance (from earlier scan style)
HOOP=(6.0,0.0,-4.626); OUTER=0.545; TUBE=0.045; HULL=0.1016
def clr(pos):
    along=pos[0]-HOOP[0]; rad=((pos[1]-HOOP[1])**2+(pos[2]-HOOP[2])**2)**0.5
    return ((along**2+(rad-OUTER)**2)**0.5)-TUBE-HULL
for i in range(8):
    sims=[]; clrs=[]; misses=[]
    for ep in sorted(glob.glob(f"{ROOT}/candidate_{i:02d}/ic_*")):
        s=json.load(open(f"{ep}/summary.json"))
        v=json.load(open(f"{ep}/hoop_verdict.json"))
        sims.append(s.get("hoop_sim_s"))
        misses.append(v.get("real_miss_m"))
        best=9
        for t in glob.glob(f"{ep}/runs/*/traj.csv"):
            lines=open(t).read().splitlines()
            if not lines: continue
            h=lines[0].split(","); 
            try: ix,iy,iz=h.index("x"),h.index("y"),h.index("z")
            except: continue
            for ln in lines[1:]:
                p=ln.split(",")
                try: pos=(float(p[ix]),float(p[iy]),float(p[iz]))
                except: continue
                if abs(pos[0]-6)>1.2: continue
                best=min(best, clr(pos))
        clrs.append(best)
    print(f"c{i}: sim mean={statistics.mean(sims):.0f} "
          f"rmiss mean={statistics.mean(misses):.3f} "
          f"clr min={min(clrs):+.3f} med={statistics.median(clrs):+.3f} "
          f"hits={sum(1 for c in clrs if c<0)}")
print("\n== post-campaign punch code (mtime after HOOP_DONE) already has ring_touch in verdict")
print("sample from /tmp/coral_hoop.log last VERDICT ring fields above")
# compare abort threshold vs hull clear
print("HULL_CLEAR_M=0.28  PUNCH_ABORT_M=0.26  post-nose abort radial>0.45")
print("free opening radius ~0.455; hull half-diagonal ~0.157; scrape starts ~ radial 0.30")
PY
