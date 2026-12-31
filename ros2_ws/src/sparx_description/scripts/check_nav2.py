#!/usr/bin/env python3
"""Compare the outlines typed into a Nav2 file with SparX's outline from CAD.

    python3 check_nav2.py path/to/nav2.yaml

Prints the margin on each edge. Fails if an outline is smaller than SparX, has
less than 5 mm to spare, or has more than 25 mm. Reads only.
"""
from pathlib import Path
import sys

import yaml

LEAST, MOST = 0.005, 0.025  # m. The front margin grows by up to 8 mm with the tensioner.
EDGES = ("front", "rear", "left", "right")


def edges(points):
    xs, ys = zip(*points)
    return dict(front=max(xs), rear=-min(xs), left=max(ys), right=-min(ys))


def outlines(node, path=""):
    """Every copy of the outline: the costmaps' and the Collision Monitor's Approach."""
    if isinstance(node, dict):
        for key, value in node.items():
            here = path + "/" + str(key)
            if isinstance(value, str) and (key == "footprint" or here.endswith("/Approach/points")):
                yield here, yaml.safe_load(value)
            else:
                yield from outlines(value, here)


def margins(nav2, shape):
    robot = edges(shape["footprint"])
    return {path: {k: edges(points)[k] - robot[k] for k in EDGES} for path, points in outlines(nav2)}


def problems(nav2, shape):
    found = margins(nav2, shape)
    if not found:
        return ["No footprint in this file"]
    return ["{} {} margin is {:.1f} mm".format(path, edge, value * 1000)
            for path, each in found.items() for edge, value in each.items()
            if not LEAST - 1e-9 <= value <= MOST + 1e-9]


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    nav2 = yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8"))
    shape = yaml.safe_load((Path(__file__).resolve().parents[1] / "config/shape.yaml").read_text(encoding="utf-8"))
    for path, each in margins(nav2, shape).items():
        print(path, ", ".join("{} {:.1f} mm".format(k, v * 1000) for k, v in each.items()))
    if problems(nav2, shape):
        sys.exit("\n".join(problems(nav2, shape)))
