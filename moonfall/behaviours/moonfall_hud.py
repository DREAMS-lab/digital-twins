"""HUD debug image for the chaser's active camera (published as sensor_msgs/Image):
the forward camera on the approach, the up camera from the hand-over on.

Draws, on the camera frame:
  - detected AprilTags (green outline, id), tags expected but not seen (grey)
  - the docking port and nest as the estimate sees them (cyan) and as Gazebo
    has them (magenta ghost), so estimate error is visible in pixels
  - the station's +x axis (spin phase) from the estimate
  - a panel: stage, stand-off, estimate vs truth errors, yaw and rate errors,
    tag fix (ids, reprojection, age), and the chaser's force/torque commands
"""
import cv2
import numpy as np

from moonfall_vision import DIST, HEIGHT, PLATE_Z, TAGS, UP, WIDTH, tag_corners

CYAN = (255, 220, 0)
MAGENTA = (255, 0, 255)
GREEN = (0, 230, 0)
GREY = (140, 140, 140)
YELLOW = (0, 220, 255)
RED = (0, 0, 255)
WHITE = (255, 255, 255)
PANEL_W = 300


def label(img, text, at, color=WHITE, scale=0.45):
    cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, at, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def project(points_station, R_bs, t_bs, cam=UP):
    """Station-frame points -> pixels, given the station pose in the chaser body."""
    R_os = cam.R.T @ R_bs
    t_os = cam.R.T @ (t_bs - cam.pos)
    pts = np.atleast_2d(points_station) @ R_os.T + t_os
    if np.any(pts[:, 2] <= 0.01):
        return None
    rv, _ = cv2.Rodrigues(R_os)
    px, _ = cv2.projectPoints(np.atleast_2d(points_station).astype(np.float64), rv, t_os, cam.K, DIST)
    return px.reshape(-1, 2)


def _pt(p):
    return int(round(p[0])), int(round(p[1]))


def draw_pose(img, R_bs, t_bs, color, d, ghost=False, cam=UP):
    port = project(np.array([[0.0, 0.0, PLATE_Z]]), R_bs, t_bs, cam)
    if port is None:
        return
    c = _pt(port[0])
    r = 14
    if ghost:
        cv2.circle(img, c, r, color, 1, cv2.LINE_AA)
    else:
        cv2.line(img, (c[0] - r, c[1]), (c[0] + r, c[1]), color, 1, cv2.LINE_AA)
        cv2.line(img, (c[0], c[1] - r), (c[0], c[1] + r), color, 1, cv2.LINE_AA)
        xa = project(np.array([[0.0, 0.0, PLATE_Z], [0.12, 0.0, PLATE_Z]]), R_bs, t_bs, cam)
        if xa is not None:
            cv2.arrowedLine(img, _pt(xa[0]), _pt(xa[1]), YELLOW, 1, cv2.LINE_AA, tipLength=0.25)
        for tid in TAGS:
            q = project(tag_corners(tid), R_bs, t_bs, cam)
            if q is not None:
                cv2.polylines(img, [q.astype(np.int32)], True, color, 1, cv2.LINE_AA)


def bar(img, x, y, w, value, limit, color, text):
    cv2.rectangle(img, (x, y), (x + w, y + 8), (60, 60, 60), 1)
    mid = x + w // 2
    end = int(mid + np.clip(value / limit, -1, 1) * w / 2)
    cv2.rectangle(img, (min(mid, end), y + 1), (max(mid, end), y + 7), color, -1)
    label(img, text, (x + w + 6, y + 8), scale=0.38)


def zoom_inset(cam, pose, half=50, scale=2, spec=UP):
    """2x inset of the annotated frame around the docking port (top right), when it is small."""
    if pose is None:
        return
    port = project(np.array([[0.0, 0.0, PLATE_Z]]), *pose, spec)
    if port is None or np.linalg.norm(pose[1]) < 0.6:
        return
    cx = int(np.clip(port[0][0], half, WIDTH - half))
    cy = int(np.clip(port[0][1], half, HEIGHT - half))
    crop = cam[cy - half:cy + half, cx - half:cx + half].copy()
    big = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    h, w = big.shape[:2]
    x0, y0 = WIDTH - w - 6, 6
    cam[y0:y0 + h, x0:x0 + w] = big
    cv2.rectangle(cam, (x0, y0), (x0 + w, y0 + h), GREY, 1)
    cv2.rectangle(cam, (cx - half, cy - half), (cx + half, cy + half), GREY, 1)
    label(cam, f"port x{scale}", (x0 + 6, y0 + h - 8), GREY)


def render(gray, dets, est, truth_rel, status, spec=UP):
    """gray: spec's frame; dets: {id: 4x2 corners}; est / truth_rel: (R_bs, t_bs) or None."""
    cam = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR) if gray is not None else np.zeros((HEIGHT, WIDTH, 3), np.uint8)
    for tid, c in dets.items():
        cv2.polylines(cam, [c.astype(np.int32)], True, GREEN, 2, cv2.LINE_AA)
        label(cam, f"id {tid}", _pt(c[0] + [-4, -6]), GREEN)
    if truth_rel is not None:
        draw_pose(cam, *truth_rel, MAGENTA, status.get("d", 0), ghost=True, cam=spec)
    if est is not None:
        draw_pose(cam, *est, CYAN, status.get("d", 0), cam=spec)
    zoom_inset(cam, est if est is not None else truth_rel, spec=spec)
    cv2.circle(cam, (WIDTH // 2, HEIGHT // 2), 3, WHITE, 1)
    label(cam, f"{spec.name} camera", (8, 18))
    label(cam, "+ estimate", (8, HEIGHT - 26), CYAN)
    label(cam, "o truth", (8, HEIGHT - 10), MAGENTA)

    panel = np.full((HEIGHT, PANEL_W, 3), 18, np.uint8)
    y = 22

    def line(text, color=WHITE, scale=0.45, step=19):
        nonlocal y
        label(panel, text, (10, y), color, scale)
        y += step

    line("moonfall-dreams  approach + axial dock", YELLOW, 0.5, 24)
    line(f"guidance  {status.get('mode', '?')}")
    line(f"stage  {status.get('stage', '?')}", GREEN if status.get("stage") == "docked" else WHITE)
    if status.get("range") is not None:
        line(f"t {status.get('t', 0):6.1f} s   range {status['range']:.2f} m")
    else:
        line(f"t {status.get('t', 0):6.1f} s   stand-off {status.get('d', 0):.2f} m")
    post = status.get("post")
    line(f"stack rate {post['post_rate_dps']:.2f} deg/s" if post else
         f"spin cmd {status.get('spin', 0):+.1f} deg/s", step=26)
    e, et = status.get("e_pos"), status.get("e_truth")
    if post:
        line("stack displacement  LVLH (m)", GREY, 0.42)
        line("   " + "  ".join(f"{n:+.2f}" for n in post["post_displacement"]))
        line(f"waypoint error {post['post_truth_err']:.3f} m")
        line(f"stack speed {post['post_truth_speed']:.3f} m/s", step=26)
    elif status.get("range") is not None:
        line("approach", GREY, 0.42)
        line(f"   carrot error {100 * (e or 0):5.1f} cm", RED if (e or 0) > 0.3 else WHITE)
        line(f"   to hold (truth) {et or 0:5.2f} m", step=45)
    else:
        line("axis error  est / truth", GREY, 0.42)
        cm = [v * 100 if v is not None else float("nan") for v in (e, et)]
        line(f"   {cm[0]:5.1f} / {cm[1]:5.1f} cm", RED if (e or 0) > 0.05 else WHITE)
        line(f"yaw err {status.get('e_yaw', float('nan')):+6.1f} deg", step=19)
        line(f"rate err {status.get('rate_err', float('nan')):5.1f} deg/s", step=26)
    line("tag fix", GREY, 0.42)
    ids = status.get("tags") or []
    age = status.get("fix_age")
    line(f"   ids {ids if ids else '-'}", GREEN if ids else RED)
    rp = status.get("reproj")
    line(f"   reproj {rp:.2f} px" if rp is not None else "   reproj -")
    line(f"   age {age:.2f} s" if age is not None else "   age -",
         RED if age is not None and age > 0.5 else WHITE, step=26)
    line("chaser command (body)", GREY, 0.42, 16)
    f, tq = status.get("force", np.zeros(3)), status.get("torque", np.zeros(3))
    for i, a in enumerate("xyz"):
        bar(panel, 12, y, 150, f[i], 1.0, CYAN, f"F{a} {f[i]:+.2f} N")
        y += 15
    for i, a in enumerate("xyz"):
        bar(panel, 12, y, 150, tq[i], 0.05, YELLOW, f"T{a} {tq[i] * 1000:+.1f} mNm")
        y += 15
    y += 8
    line(f"latch  {status.get('dock', '')}", GREEN if status.get("dock") == "attached" else GREY)
    return np.hstack([cam, panel])
