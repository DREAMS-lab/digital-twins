import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as S

import numpy as np
from PIL import Image

from capture_pair import Matcher, write_pair


def header(t, frame="camera"):
    return S(stamp=S(sec=2, nanosec=t), frame_id=frame)


def rgb(m, t, seq, frame="camera"):
    # BGR and one byte of row padding: stored PNG must be RGB, without padding.
    msg = S(header=header(t, frame), width=1, height=1, encoding="bgr8",
            step=4, data=bytes((4, 9, 20, 107)))
    m.image(msg, {"publication_sequence_number": seq})


def packet(m, s, e, i, dt=(), *, key="camera", reset=False, truncated=False):
    n = len(dt)
    m.event(S(header=header(s, key), end_stamp=header(e).stamp, sample_index=i, width=1, height=1,
              x=np.zeros(n, np.uint16), y=np.zeros(n, np.uint16), polarity=np.ones(n, np.uint8),
              dt_ns=np.asarray(dt, np.uint32), reset=reset, truncated=truncated))


class CaptureTests(unittest.TestCase):
    def test_strict_window_and_next_packet_zero_offset(self):
        m = Matcher()
        rgb(m, 10, 4)
        rgb(m, 20, 5)
        packet(m, 6, 14, 33, (3, 4, 5, 8))
        packet(m, 14, 20, 34, (0, 6))
        self.assertIsNone(m.take())
        packet(m, 20, 27, 35, (0, 1))
        a, b, d = m.take()
        np.testing.assert_array_equal(d["t_ns"], 2_000_000_000 + np.array([11, 14, 14, 20, 20]))
        for field, dtype in (("t_ns", np.int64), ("x", np.uint16), ("y", np.uint16), ("polarity", np.uint8)):
            self.assertEqual(d[field].dtype, dtype)
        with tempfile.TemporaryDirectory() as tmp:
            dest = Path(tmp) / "new"
            write_pair(dest, a, b, d)
            for name in ("rgb0.png", "rgb1.png"):
                with Image.open(dest / name) as png:
                    self.assertEqual(png.getpixel((0, 0)), (20, 9, 4))
            with np.load(dest / "events.npz", allow_pickle=False) as archive:
                np.testing.assert_array_equal(archive["rgb_publication_sequence"], [4, 5])
            with self.assertRaises(FileExistsError):
                write_pair(dest, a, b, d)

    def test_empty_interval(self):
        m = Matcher()
        packet(m, 2, 23, 1)
        rgb(m, 9, 8)
        rgb(m, 12, 9)
        self.assertEqual(m.take()[2]["t_ns"].size, 0)

    def test_reject_incomplete_intervals(self):
        for name in ("index", "stamp", "truncated", "reset", "frame", "rgb_seq"):
            with self.subTest(name=name):
                m = Matcher()
                packet(m, 0, 12, 1)
                rgb(m, 8, 41)
                rgb(m, 20, 43 if name == "rgb_seq" else 42)
                packet(m, 13 if name == "stamp" else 12, 24, 3 if name == "index" else 2,
                       key="other" if name == "frame" else "camera",
                       truncated=name == "truncated", reset=name == "reset")
                self.assertIsNone(m.take())

    def test_bounds_and_recovery(self):
        m = Matcher()
        m.MAX_EVENTS = 4
        m.MAX_PACKETS = 3
        for i in range(10):
            packet(m, i, i+1, 100+i, (0, 1))
        self.assertEqual((len(m.packets), m.count), (2, 4))
        for i in range(10, 20):
            packet(m, i, i+1, 100+i)
        self.assertEqual((len(m.packets), m.count), (3, 0))
        rgb(m, 17, 100)
        rgb(m, 18, 101)
        self.assertIsNotNone(m.take())


if __name__ == "__main__":
    unittest.main()
