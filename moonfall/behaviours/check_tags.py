#!/usr/bin/env python3
"""Check tag navigation against ground truth on one camera frame.

Projects each detected tag's corners from the true relative pose under every
corner ordering, reports which ordering matches OpenCV's detections
(CORNER_SIGNS[id] in moonfall_vision must be that one), then compares the PnP
fix with truth. usage: check_tags.py [up|fwd] [out.png]
"""
import itertools
import sys
import time

import cv2
import numpy as np

from moonfall_common import Truth, qrot
from moonfall_vision import CAMERAS, CORNER_SIGNS, DIST, TagCamera, tag_corners


def qmat(q):
    return np.column_stack([qrot(q, e) for e in np.eye(3)])


def main():
    spec = CAMERAS[sys.argv[1] if len(sys.argv) > 1 else "up"]
    truth = Truth(["moonfall_station_0", "moonfall_dreams_1"])
    cam = TagCamera(spec)
    t0 = time.time()
    while (cam.last_gray is None or truth.get("moonfall_dreams_1") is None) and time.time() - t0 < 20:
        time.sleep(0.1)
    time.sleep(0.5)
    ss, cs = truth.get("moonfall_station_0"), truth.get("moonfall_dreams_1")
    gray, dets = cam.last_gray, cam.last_dets
    R_wb, R_ws = qmat(cs["q"]), qmat(ss["q"])
    R_bs = R_wb.T @ R_ws
    t_bs = R_wb.T @ (ss["p"] - cs["p"])
    R_os = spec.R.T @ R_bs
    t_os = spec.R.T @ (t_bs - spec.pos)
    rv, _ = cv2.Rodrigues(R_os)
    print(f"{spec.name} camera; detected ids:", sorted(dets))
    for tid, img in dets.items():
        best = None
        for o in itertools.permutations(CORNER_SIGNS[tid].tolist()):
            o = np.array(o)
            proj, _ = cv2.projectPoints(tag_corners(tid, o), rv, t_os, spec.K, DIST)
            e = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
            if best is None or e < best[0]:
                best = (e, o)
        cur, _ = cv2.projectPoints(tag_corners(tid), rv, t_os, spec.K, DIST)
        e_cur = float(np.sqrt(np.mean(np.sum((cur.reshape(-1, 2) - img) ** 2, axis=1))))
        print(f"tag {tid}: best order {best[1].tolist()} err {best[0]:.2f} px; current order err {e_cur:.2f} px")
    fix = cam.latest()
    if fix:
        yaw_t = np.degrees(np.arctan2(R_bs[1, 0], R_bs[0, 0]))
        yaw_v = np.degrees(np.arctan2(fix["R"][1, 0], fix["R"][0, 0]))
        print("truth  t_body_station", np.round(t_bs, 4), "yaw", round(yaw_t, 2))
        print("vision t_body_station", np.round(fix["p"], 4), "yaw", round(yaw_v, 2),
              "reproj", round(fix["err"], 2), "ids", fix["ids"])
    if len(sys.argv) > 2:
        cv2.imwrite(sys.argv[2], gray)


if __name__ == "__main__":
    main()
