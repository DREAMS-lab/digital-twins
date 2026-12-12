#!/usr/bin/env python3
"""Print the path to a fresh, complete Gazebo resource overlay for this session."""
import argparse
from pathlib import Path
import shutil
import tempfile

from gimbal_profile import generate


def prepare(stock, parent=None, rate_hz=120):
    stock = Path(stock).resolve(strict=True)
    if not (stock / "model.config").is_file() or not (stock / "model.sdf").is_file():
        raise ValueError("expected a PX4 gimbal resource directory with model.config and model.sdf")
    root = Path(tempfile.mkdtemp(prefix="kestrel-evk4-", dir=parent)).resolve()
    try:
        dest = root / "gimbal"
        generate(stock / "model.sdf", dest / "model.sdf", rate_hz)
        for resource in stock.iterdir():
            if resource.name != "model.sdf":
                (dest / resource.name).symlink_to(resource)
        return root
    except BaseException:
        shutil.rmtree(root)
        raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("gimbal", type=Path)
    parser.add_argument("--parent", type=Path, help="existing directory for the new overlay (default: system temp)")
    parser.add_argument("--rate-hz", type=float, default=120)
    args = parser.parse_args()
    print(prepare(args.gimbal, args.parent, args.rate_hz))
