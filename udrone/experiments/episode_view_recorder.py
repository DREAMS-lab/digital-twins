#!/usr/bin/env python3
"""Record Gazebo viewport + HUD frames during an episode (timestamped).

Writes under <out>/views/:
  gz/fXXXXXX.png     Gazebo Sim window via ImageMagick import
  hud/fXXXXXX.jpg    /tmp/xudrone_hud.jpg (same pixels rqt image_view shows)
  manifest.csv       t_wall,t_rel,i,gz,hud

Sync later with campaign_synced_gif.py against states.csv (same t_wall).
"""
from __future__ import annotations

import csv
import os
import re
import shutil
import subprocess
import threading
import time
from typing import Optional


HUD_JPG = os.environ.get("UDRONE_HUD_JPG", "/tmp/xudrone_hud.jpg")
DISPLAY = os.environ.get("DISPLAY", ":1.0")
GZ_TITLE_RE = re.compile(r'"(Gazebo Sim)"', re.I)


def find_gz_window_id(display: str = DISPLAY) -> Optional[str]:
    """Return X11 window id (0x…) for the Gazebo Sim client, or None."""
    env = {**os.environ, "DISPLAY": display}
    try:
        out = subprocess.check_output(
            ["xwininfo", "-root", "-tree"],
            env=env, stderr=subprocess.DEVNULL, text=True, timeout=5,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    # Prefer the named "Gazebo Sim" child (real client), not the 1x1 owner.
    best = None
    for line in out.splitlines():
        if "Gazebo Sim" not in line and "gz-sim-gui" not in line:
            continue
        m = re.search(r"(0x[0-9a-fA-F]+)", line)
        if not m:
            continue
        # Skip tiny owner windows.
        size = re.search(r"\s(\d+)x(\d+)\+", line)
        if size and int(size.group(1)) < 200:
            continue
        best = m.group(1)
        if "Gazebo Sim" in line:
            return best
    return best


class ViewRecorder:
    """Background grabber. Call start() after t0 is known; stop() at episode end."""

    def __init__(
        self,
        out_dir: str,
        t0: Optional[float] = None,
        hz: float = 2.0,
        display: str = DISPLAY,
        hud_jpg: str = HUD_JPG,
    ):
        self.out_dir = out_dir
        self.gz_dir = os.path.join(out_dir, "gz")
        self.hud_dir = os.path.join(out_dir, "hud")
        self.manifest_path = os.path.join(out_dir, "manifest.csv")
        self.t0 = time.time() if t0 is None else float(t0)
        self.period = 1.0 / max(0.2, float(hz))
        self.display = display
        self.hud_jpg = hud_jpg
        self._stop = False
        self._thread = None
        self.frames = 0
        self.gz_ok = 0
        self.hud_ok = 0
        self.gz_wid = None
        os.makedirs(self.gz_dir, exist_ok=True)
        os.makedirs(self.hud_dir, exist_ok=True)

    def start(self):
        self.gz_wid = find_gz_window_id(self.display)
        self._f = open(self.manifest_path, "w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(["i", "t_wall", "t_rel", "gz", "hud", "gz_ok", "hud_ok"])
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop = True
        if self._thread is not None:
            self._thread.join(timeout=max(2.0, self.period + 1.0))
        try:
            self._f.flush()
            self._f.close()
        except Exception:
            pass
        return {
            "frames": self.frames,
            "gz_ok": self.gz_ok,
            "hud_ok": self.hud_ok,
            "gz_window": self.gz_wid,
            "dir": self.out_dir,
        }

    def _crop_gz_viewport(self, path: str) -> None:
        """Keep the 3D view; drop the dark right-hand entity/plugin dock."""
        try:
            from PIL import Image
            im = Image.open(path)
            w, h = im.size
            # Gazebo Sim: OpenGL view is left; Entity Tree / plugins sit right.
            keep_w = max(int(w * 0.68), min(w, int(h * 1.35)))
            if keep_w < w:
                im.crop((0, 0, keep_w, h)).save(path)
        except Exception:
            pass

    def _grab_gz(self, path: str) -> bool:
        env = {**os.environ, "DISPLAY": self.display}
        wid = self.gz_wid or find_gz_window_id(self.display)
        if wid:
            self.gz_wid = wid
            cmd = ["import", "-window", wid, path]
        else:
            # Fallback: whole VNC desktop.
            cmd = ["import", "-window", "root", path]
        try:
            subprocess.run(
                cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                timeout=8, check=False,
            )
            ok = os.path.isfile(path) and os.path.getsize(path) > 1000
            if ok:
                self._crop_gz_viewport(path)
            return ok
        except (OSError, subprocess.SubprocessError):
            return False

    def _grab_hud(self, path: str) -> bool:
        src = self.hud_jpg
        if not os.path.isfile(src):
            return False
        try:
            # Atomic-ish: copy then rename if we want; shutil.copy is enough.
            shutil.copy2(src, path)
            return os.path.getsize(path) > 500
        except OSError:
            return False

    def _run(self):
        next_t = time.time()
        while not self._stop:
            now = time.time()
            if now < next_t:
                time.sleep(min(0.05, next_t - now))
                continue
            next_t = now + self.period
            i = self.frames
            gz_name = f"f{i:06d}.png"
            hud_name = f"f{i:06d}.jpg"
            gz_path = os.path.join(self.gz_dir, gz_name)
            hud_path = os.path.join(self.hud_dir, hud_name)
            g_ok = self._grab_gz(gz_path)
            h_ok = self._grab_hud(hud_path)
            if g_ok:
                self.gz_ok += 1
            else:
                try:
                    if os.path.isfile(gz_path):
                        os.remove(gz_path)
                except OSError:
                    pass
                gz_name = ""
            if h_ok:
                self.hud_ok += 1
            else:
                try:
                    if os.path.isfile(hud_path):
                        os.remove(hud_path)
                except OSError:
                    pass
                hud_name = ""
            self._w.writerow([
                i, f"{now:.3f}", f"{now - self.t0:.3f}",
                gz_name, hud_name, int(g_ok), int(h_ok),
            ])
            if i % 10 == 0:
                self._f.flush()
            self.frames += 1


def main():
    import argparse
    p = argparse.ArgumentParser(description="Smoke-test view recorder for a few seconds")
    p.add_argument("--out", default="/tmp/view_recorder_smoke")
    p.add_argument("--seconds", type=float, default=5.0)
    p.add_argument("--hz", type=float, default=2.0)
    args = p.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rec = ViewRecorder(args.out, hz=args.hz)
    rec.start()
    print(f"recording gz_wid={rec.gz_wid} for {args.seconds}s", flush=True)
    time.sleep(args.seconds)
    info = rec.stop()
    print(info, flush=True)


if __name__ == "__main__":
    main()
