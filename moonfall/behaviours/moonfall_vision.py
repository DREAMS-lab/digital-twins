"""Tag navigation for the chaser's up camera: station pose relative to the chaser.

The station's belly plate carries AprilTag 36h11 ids 10 (0.14 m, centre) and
11, 12 (0.05 m, opposite corners), facing down the docking axis. Every frame,
all detected corners go into one PnP against their station-frame positions;
with a single tag the planar (IPPE) solutions are both tried and the one that
keeps the chaser most nearly upright relative to the station wins.

Frames: station and chaser bodies are FLU; the camera link looks along body
+z; OpenCV's optical frame has z forward, x right, y down.
"""
import os
import threading

import numpy as np

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import cv2  # noqa: E402
from gz.msgs10.image_pb2 import Image  # noqa: E402

WIDTH, HEIGHT, HFOV = 640, 480, 1.6
FX = (WIDTH / 2) / np.tan(HFOV / 2)
K = np.array([[FX, 0, WIDTH / 2], [0, FX, HEIGHT / 2], [0, 0, 1.0]])
DIST = np.zeros(5)
# Camera link in the chaser body: (-0.06, 0, 0.075), pitched to look up.
CAM_POS = np.array([-0.06, 0.0, 0.075])
R_BODY_OPT = np.array([[0.0, 1.0, 0.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, 0.0, 1.0]])
PLATE_Z = -0.051
# id -> (centre x, y in the station frame, edge length)
TAGS = {10: (0.0, 0.0, 0.14), 11: (0.11, 0.11, 0.05), 12: (-0.11, -0.11, 0.05)}
# Station-frame offsets of OpenCV's corner order (TL, TR, BR, BL), in half-edges;
# set from a ground-truth frame by check_tags.py.
CORNER_SIGNS = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], dtype=float)


def topic(model="moonfall_dreams_1", world="lunar_orbit"):
    return f"/world/{world}/model/{model}/link/camera_link/sensor/up_camera/image"


def tag_corners(tag_id, signs=None):
    x, y, s = TAGS[tag_id]
    signs = CORNER_SIGNS if signs is None else signs
    return np.array([[x + sx * s / 2, y + sy * s / 2, PLATE_Z] for sx, sy in signs])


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


def body_from_opt(rvec, tvec):
    """Station pose in the chaser body from the station pose in the optical frame."""
    R_opt, _ = cv2.Rodrigues(rvec)
    R = R_BODY_OPT @ R_opt
    t = R_BODY_OPT @ tvec.ravel() + CAM_POS
    return R, t


def solve(dets):
    """(R_body_station, t_body_station, reprojection px, ids) or None."""
    if not dets:
        return None
    obj = np.vstack([tag_corners(i) for i in dets])
    img = np.vstack([dets[i] for i in dets])
    if len(dets) == 1:
        tid = next(iter(dets))
        x, y, s = TAGS[tid]
        local = obj - [x, y, PLATE_Z]
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(local, img, K, DIST, flags=cv2.SOLVEPNP_IPPE)
        best = None
        for rv, tv in zip(rvecs, tvecs):
            R_opt, _ = cv2.Rodrigues(rv)
            tv = tv.ravel() + R_opt @ np.array([-x, -y, -PLATE_Z])
            R, t = body_from_opt(rv, tv)
            tilt = np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))
            proj, _ = cv2.projectPoints(obj, rv, tv, K, DIST)
            err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
            score = tilt + 5.0 * err
            if best is None or score < best[0]:
                best = (score, R, t, err)
        return best[1], best[2], best[3], list(dets)
    ok, rv, tv = cv2.solvePnP(obj, img, K, DIST, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None
    rv, tv = cv2.solvePnPRefineLM(obj, img, K, DIST, rv, tv)
    proj, _ = cv2.projectPoints(obj, rv, tv, K, DIST)
    err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
    R, t = body_from_opt(rv, tv)
    return R, t, err, list(dets)


class TagCamera:
    """Subscribes to the up camera and keeps the latest relative-pose fix.

    The callback only parks the newest frame; a worker thread decodes and
    detects, dropping frames it cannot keep up with. The camera has its own
    transport node so that other subscribers (truth) never queue behind it."""

    def __init__(self, model="moonfall_dreams_1"):
        from gz.transport13 import Node as GzNode
        self.detector = make_detector()
        self.lock = threading.Lock()
        self.fix = None
        self.frames = 0
        self.last_gray = None
        self.last_dets = {}
        self.pending = None
        self.wake = threading.Event()
        self.node = GzNode()
        self.node.subscribe(Image, topic(model), self._cb)
        threading.Thread(target=self._work, daemon=True).start()

    def _cb(self, msg):
        self.pending = msg
        self.wake.set()

    def _work(self):
        while True:
            self.wake.wait()
            self.wake.clear()
            msg, self.pending = self.pending, None
            if msg is None:
                continue
            gray = to_gray(msg)
            t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            dets = detect(self.detector, gray)
            sol = solve(dets)
            with self.lock:
                self.frames += 1
                self.last_gray = gray
                self.last_dets = dets
                if sol is not None:
                    R, p, err, ids = sol
                    self.fix = {"t": t, "R": R, "p": p, "err": err, "ids": ids}

    def latest(self):
        with self.lock:
            return self.fix
