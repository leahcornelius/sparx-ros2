#!/usr/bin/env python3
"""Compare the robot's live fixed frames with this package. Listens only.

Source ROS and set the robot's domain first. Stop Studio's live map, which
repeats the fixed frames. Fails if a frame is missing, more than 1 mm or 0.1
degrees out, or published twice.
"""
import json
import math
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage
import yaml

import generate_description as gen

LISTEN = 8.0  # s. Fixed frames are resent to every new listener.


def rows(q):
    return [[1 - 2 * (q.y**2 + q.z**2), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
            [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x**2 + q.z**2), 2 * (q.y * q.z - q.x * q.w)],
            [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x**2 + q.y**2)]]


def main():
    want = gen.build(json.loads((gen.PACKAGE / "cad_export/cad_geometry.json").read_text()),
                     yaml.safe_load((gen.PACKAGE / "config/cad_mapping.yaml").read_text()),
                     yaml.safe_load((gen.PACKAGE / "config/tensioner.yaml").read_text()))["frames"]
    heard = {}
    rclpy.init()
    node = rclpy.create_node("sparx_model_check")
    node.create_subscription(
        TFMessage, "/tf_static",
        lambda m: [heard.setdefault(t.child_frame_id, []).append(t) for t in m.transforms],
        QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.monotonic() + LISTEN
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()

    good = True
    for child, (parent, pose) in want.items():
        found = heard.get(child, [])
        if len(found) != 1:
            print("FAIL {}: published {} times, not once".format(child, len(found)))
            good = False
            continue
        t = found[0]
        p = t.transform.translation
        away = math.dist((p.x, p.y, p.z), pose[1]) * 1000
        both = gen.compose(gen.inverse(pose), (rows(t.transform.rotation), [0.0] * 3))[0]
        angle = math.degrees(math.acos(max(-1, min(1, (sum(both[i][i] for i in range(3)) - 1) / 2))))
        ok = t.header.frame_id == parent and away <= 1 and angle <= 0.1
        good &= ok
        print("{} {} -> {}: {:.2f} mm, {:.3f} degrees out".format(
            "ok  " if ok else "FAIL", t.header.frame_id, child, away, angle))
    sys.exit(0 if good else 1)


if __name__ == "__main__":
    main()
