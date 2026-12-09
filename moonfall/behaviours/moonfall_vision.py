"""Tag navigation for the chaser's cameras: station pose relative to the chaser.

The station's belly plate carries AprilTag 36h11 ids 10 (0.14 m, centre) and
11, 12 (0.05 m, opposite corners), facing down the docking axis; the up camera
sees them from the hold and the close. Tag 13 (0.25 m) is the approach beacon on
the station's -x face, tilted 35 deg down; the forward camera sees it once per
spin turn on the way in. Every frame, all detected corners go into one PnP
against their station-frame positions; with a single tag the planar (IPPE)
solutions are both tried and the one whose station +z lies nearest the hint
(where the chaser expects the docking axis, in its own body) wins.

Frames: station and chaser bodies are FLU; each camera link looks along its own
+x; OpenCV's optical frame has z forward, x right, y down.
"""
import os
import threading

import numpy as np

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import cv2  # noqa: E402
from gz.msgs10.image_pb2 import Image  # noqa: E402

WIDTH, HEIGHT = 640, 480
DIST = np.zeros(5)


def r_body_opt(pitch_up):
    """Optical axes in the chaser body for a camera on the body x-z plane, pitched up from +x."""
    s, c = np.sin(pitch_up), np.cos(pitch_up)
    return np.array([[0.0, s, c],
                     [-1.0, 0.0, 0.0],
                     [0.0, -c, s]])


class Camera:
    def __init__(self, name, link, sensor, hfov, pos, pitch_up):
        self.name, self.link, self.sensor = name, link, sensor
        fx = (WIDTH / 2) / np.tan(hfov / 2)
        self.K = np.array([[fx, 0, WIDTH / 2], [0, fx, HEIGHT / 2], [0, 0, 1.0]])
        self.pos = np.array(pos, dtype=float)
        self.R = r_body_opt(pitch_up)

    def topic(self, model="moonfall_dreams_1", world="lunar_orbit"):
        return f"/world/{world}/model/{model}/link/{self.link}/sensor/{self.sensor}/image"


# Mounts as in mk_models.py.
UP = Camera("up", "camera_link", "up_camera", 1.6, (-0.06, 0.0, 0.075), np.pi / 2)
FWD = Camera("fwd", "fwd_camera_link", "fwd_camera", 1.0, (0.09, 0.0, 0.03), 0.43633)
CAMERAS = {c.name: c for c in (UP, FWD)}
# The up camera's constants under their old names.
K, CAM_POS, R_BODY_OPT = UP.K, UP.pos, UP.R

PLATE_Z = -0.051
SIDE_PITCH = -2.18166


def _side_axes():
    """Tag 13's in-plane axes (columns x, y) and face normal (z) in the station frame."""
    s, c = np.sin(SIDE_PITCH), np.cos(SIDE_PITCH)
    R_vis = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return R_vis


# id -> (centre in the station frame, tag axes in the station frame, edge length).
# Belly tags lie in the plate (axes = the station's); the side tag's are its visual's.
TAGS = {10: (np.array([0.0, 0.0, PLATE_Z]), np.eye(3), 0.14),
        11: (np.array([0.11, 0.11, PLATE_Z]), np.eye(3), 0.05),
        12: (np.array([-0.11, -0.11, PLATE_Z]), np.eye(3), 0.05),
        13: (np.array([-0.26, 0.0, 0.03]), _side_axes(), 0.25)}
BELLY = (10, 11, 12)
SIDE = 13
# Tag-axis offsets of OpenCV's corner order (TL, TR, BR, BL), in half-edges; set
# from ground-truth frames by check_tags.py.
CORNER_SIGNS = {10: np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], dtype=float)}
CORNER_SIGNS[11] = CORNER_SIGNS[12] = CORNER_SIGNS[10]
CORNER_SIGNS[13] = np.array([[-1, 1], [1, 1], [1, -1], [-1, -1]], dtype=float)


def tag_corners(tag_id, signs=None):
    c, R, s = TAGS[tag_id]
    signs = CORNER_SIGNS[tag_id] if signs is None else signs
    return np.array([c + R[:, 0] * sx * s / 2 + R[:, 1] * sy * s / 2 for sx, sy in signs])


def to_gray(msg):
    img = np.frombuffer(msg.data, dtype=np.uint8)
    if img.size == msg.width * msg.height * 3:
        return cv2.cvtColor(img.reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2GRAY)
    return img.reshape(msg.height, msg.width)


def make_detector():
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), params)


def detect(detector, gray):
    corners, ids, _ = detector.detectMarkers(gray)
    out = {}
    if ids is not None:
        for c, i in zip(corners, ids.ravel()):
            if int(i) in TAGS:
                out[int(i)] = c.reshape(4, 2).astype(np.float64)
    return out


def body_from_opt(cam, R_opt, t_opt):
    """Station pose in the chaser body from the station pose in the camera's optical frame."""
    return cam.R @ R_opt, cam.R @ t_opt.ravel() + cam.pos


def _reproj(cam, obj, img, R_opt, t_opt):
    rv, _ = cv2.Rodrigues(R_opt)
    proj, _ = cv2.projectPoints(obj, rv, t_opt, cam.K, DIST)
    return float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))


def solve(dets, cam=UP, z_hint=(0.0, 0.0, 1.0)):
    """(R_body_station, t_body_station, reprojection px, ids) or None."""
    if not dets:
        return None
    obj = np.vstack([tag_corners(i) for i in dets])
    img = np.vstack([dets[i] for i in dets])
    if len(dets) == 1:
        tid = next(iter(dets))
        c, R_tag, _ = TAGS[tid]
        local = (obj - c) @ R_tag
        local[:, 2] = 0.0
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(local, img, cam.K, DIST, flags=cv2.SOLVEPNP_IPPE)
        best = None
        for rv, tv in zip(rvecs, tvecs):
            R_opt_tag, _ = cv2.Rodrigues(rv)
            R_opt = R_opt_tag @ R_tag.T
            t_opt = tv.ravel() - R_opt @ c
            R, t = body_from_opt(cam, R_opt, t_opt)
            tilt = np.degrees(np.arccos(np.clip(R[:, 2] @ np.asarray(z_hint), -1, 1)))
            err = _reproj(cam, obj, img, R_opt, t_opt)
            score = tilt + 5.0 * err
            if best is None or score < best[0]:
                best = (score, R, t, err)
        return best[1], best[2], best[3], list(dets)
    ok, rv, tv = cv2.solvePnP(obj, img, cam.K, DIST, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None
    rv, tv = cv2.solvePnPRefineLM(obj, img, cam.K, DIST, rv, tv)
    R_opt, _ = cv2.Rodrigues(rv)
    err = _reproj(cam, obj, img, R_opt, tv.ravel())
    R, t = body_from_opt(cam, R_opt, tv.ravel())
    return R, t, err, list(dets)


class TagCamera:
    """Subscribes to one camera and keeps the latest relative-pose fix.

    The callback only parks the newest frame; a worker thread decodes and
    detects, dropping frames it cannot keep up with. The camera has its own
    transport node so that other subscribers (truth) never queue behind it.
    z_hint (body frame) can be updated by the user as its attitude changes."""

    def __init__(self, cam=UP, model="moonfall_dreams_1"):
        from gz.transport13 import Node as GzNode
        self.cam = cam
        self.detector = make_detector()
        self.lock = threading.Lock()
        self.fix = None
        self.frames = 0
        self.last_gray = None
        self.last_dets = {}
        self.z_hint = np.array([0.0, 0.0, 1.0])
        self.pending = None
        self.wake = threading.Event()
        self.closed = threading.Event()
        self.node = GzNode()
        self.topic = cam.topic(model)
        self.node.subscribe(Image, self.topic, self._cb)
        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()

    def close(self):
        self.closed.set()
        self.wake.set()
        self.node.unsubscribe(self.topic)
        self.worker.join()

    def _cb(self, msg):
        self.pending = msg
        self.wake.set()

    def _work(self):
        while True:
            self.wake.wait()
            self.wake.clear()
            if self.closed.is_set():
                return
            msg, self.pending = self.pending, None
            if msg is None:
                continue
            gray = to_gray(msg)
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            dets = detect(self.detector, gray)
            sol = solve(dets, self.cam, self.z_hint)
            with self.lock:
                self.frames += 1
                self.last_gray = gray
                self.last_dets = dets
                if sol is not None:
                    R, p, err, ids = sol
                    self.fix = {"t": t, "R": R, "p": p, "err": err, "ids": ids, "cam": self.cam.name}

    def latest(self):
        with self.lock:
            return self.fix
