"""Checks SparX's ROS model against the CAD tables Leah agreed on 31 December 2026.

The numbers typed here were worked out separately from the exporter. If the head
is redesigned, update the camera and lidar rows with the new intended positions.
The xacro checks are skipped where xacro is not installed.
"""
import copy
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

PACKAGE = Path(__file__).resolve().parents[1] / "ros2_ws/src/sparx_description"
sys.path.insert(0, str(PACKAGE / "scripts"))
import check_nav2  # noqa: E402
import generate_description as gen  # noqa: E402

MANIFEST = json.loads((PACKAGE / "cad_export/cad_geometry.json").read_text(encoding="utf-8"))
MAPPING = yaml.safe_load((PACKAGE / "config/cad_mapping.yaml").read_text(encoding="utf-8"))
ZERO = {"left_mm": 0, "right_mm": 0}
YAW = 0.0037  # The head is turned 0.21 degrees left of the base plate.

# From base_footprint: x, y, z in metres, then yaw. All are level.
EXPECTED = {
    "base_link": (0, 0, 0.0491, 0),
    "chassis_front": (0.0970, 0, 0.0374, 0),
    "track_front": (0.1398, 0, 0, 0),
    "laser_frame": (0.0225, 0, 0.5695, YAW - math.pi),
    "camera_link": (0.0561, 0.0251, 0.4908, YAW),
}


def build(tensioner=ZERO, manifest=MANIFEST):
    return gen.build(manifest, MAPPING, tensioner)


def from_footprint(frames):
    """Each frame's pose in base_footprint, from {child: (parent, pose)}."""
    def walk(name):
        if name == "base_footprint":
            return gen.IDENTITY, [0.0] * 3
        parent, pose = frames[name]
        return gen.compose(walk(parent), pose)
    return {name: walk(name) for name in frames}


def tilted_camera(degrees):
    """The export as it would be with the camera pitched down about its own lens."""
    manifest = copy.deepcopy(MANIFEST)
    pose = manifest["components"]["camera"]["pose"]
    rows, position = [r[:3] for r in pose], [r[3] for r in pose]
    a = math.radians(degrees)
    # About component x (SparX's left): forward (z) turns towards down (-y).
    down = [[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]]
    turned, _ = gen.compose((rows, [0.0] * 3), (down, [0.0] * 3))
    lens = MAPPING["camera"]["depth_lens"]
    before, after = gen.apply((rows, position), lens), gen.apply((turned, position), lens)
    position = [p + b - c for p, b, c in zip(position, before, after)]
    manifest["components"]["camera"]["pose"] = [r + [p] for r, p in zip(turned, position)]
    return manifest


class ModelTest(unittest.TestCase):
    def close(self, pose, expected, distance=0.001, angle=math.radians(0.1)):
        for got, want in zip(pose[1], expected[:3]):
            self.assertAlmostEqual(got, want, delta=distance)
        roll, pitch, yaw = gen.rpy(pose[0])
        self.assertAlmostEqual(roll, 0, delta=angle)
        self.assertAlmostEqual(pitch, 0, delta=angle)
        turn = (yaw - expected[3] + math.pi) % math.tau - math.pi
        self.assertAlmostEqual(turn, 0, delta=angle)

    def test_frames_match_the_table(self):
        poses = from_footprint(build()["frames"])
        for name, expected in EXPECTED.items():
            with self.subTest(name):
                self.close(poses[name], expected)

    def test_distances_from_the_plate(self):
        floor = MANIFEST["floor_z"]
        for name, point, behind, left, height in (
                ("camera", "front_glass", 36.5, 0.1, 490.8), ("camera", "depth_lens", 40.9, 25.1, 490.8),
                ("lidar", "scan_centre", 74.5, 0.0, 569.5)):
            x, y, z = gen.sensor(MANIFEST, MAPPING, name, point)[1]
            with self.subTest(point):
                self.assertAlmostEqual(-x * 1000, behind, delta=1)
                self.assertAlmostEqual(y * 1000, left, delta=1)
                self.assertAlmostEqual((z - floor) * 1000, height, delta=1)
        self.assertAlmostEqual(-floor * 1000, 37.4, delta=1)

    def test_head_link_is_on_the_neck_axis(self):
        head = from_footprint(build()["frames"])["head_link"]
        lidar = from_footprint(build()["frames"])["laser_frame"]
        self.assertAlmostEqual(head[1][0] - lidar[1][0], 0.004, delta=0.001)
        self.assertAlmostEqual(head[1][1] - lidar[1][1], 0, delta=0.001)

    def test_20_degree_camera_points_down(self):
        poses = from_footprint(build(manifest=tilted_camera(20))["frames"])
        forward = [row[0] for row in poses["camera_link"][0]]
        self.assertAlmostEqual(forward[2], -math.sin(math.radians(20)), delta=0.001)
        self.assertAlmostEqual(gen.rpy(poses["camera_link"][0])[1], math.radians(20), delta=0.001)
        # Nothing else moves, and the head stays upright.
        self.close(poses["laser_frame"], EXPECTED["laser_frame"])
        self.assertAlmostEqual(gen.rpy(poses["head_link"][0])[1], 0, delta=0.001)
        for got, want in zip(poses["camera_link"][1], EXPECTED["camera_link"]):
            self.assertAlmostEqual(got, want, delta=0.001)

    def test_tensioner(self):
        for left, right, back in ((0, 0, 0), (8, 8, 8), (8, 0, 0), (0, 8, 0), (3, 5, 3)):
            with self.subTest(left=left, right=right):
                model = build({"left_mm": left, "right_mm": right})
                x = 0.1398 - back / 1000
                self.assertAlmostEqual(model["frames"]["track_front"][1][1][0], x, delta=0.001)
                xs = [p[0] for p in model["shape"]["footprint"]]
                self.assertAlmostEqual(max(xs), x, delta=0.001)
                self.assertAlmostEqual(min(xs), -0.193, delta=0.001)  # The rear stays put.

    def test_tensioner_rejects(self):
        for bad in (-0.1, 8.1, float("nan"), "3", None, True):
            for side in ZERO:
                with self.subTest(side=side, bad=bad), self.assertRaises(ValueError):
                    build({**ZERO, side: bad})
        for bad in (None, {}, {"left_mm": 0}, {**ZERO, "middle_mm": 0}):
            with self.subTest(bad), self.assertRaises(ValueError):
                build(bad)

    def test_shape(self):
        shape = build()["shape"]
        (front, half), _, (rear, _), _ = shape["footprint"]
        self.assertAlmostEqual(front - rear, 0.333, delta=0.001)
        self.assertAlmostEqual(2 * half, 0.284, delta=0.002)
        self.assertAlmostEqual(shape["height"], 0.581, delta=0.001)

    def test_bad_exports_stop(self):
        def spoil(change):
            manifest = copy.deepcopy(MANIFEST)
            change(manifest)
            return manifest
        for name, change in {
                "old schema": lambda m: m.update(schema_version=1),
                "wrong design": lambda m: m.update(design="Complete Assembly"),
                "part outside": lambda m: m.update(solids_outside_boxes=["Aerial"]),
                "camera missing": lambda m: m["components"].pop("camera"),
                "track front is not treads": lambda m: m["tracks"]["left"].update(tread_front_x=0.03)}.items():
            with self.subTest(name), self.assertRaises((ValueError, KeyError)):
                build(manifest=spoil(change))

    def test_generated_files_are_current(self):
        tensioner = yaml.safe_load((PACKAGE / "config/tensioner.yaml").read_text(encoding="utf-8"))
        model = build(tensioner)
        for name, want in (("urdf/generated_geometry.xacro", gen.render_xacro(model, MANIFEST)),
                           ("config/shape.yaml", gen.render_shape(model["shape"]))):
            self.assertEqual((PACKAGE / name).read_text(encoding="utf-8"), want, name)


class Nav2Test(unittest.TestCase):
    SHAPE = {"footprint": [[0.14, 0.141], [0.14, -0.141], [-0.193, -0.141], [-0.193, 0.141]]}

    def outline(self, front, rear, half):
        points = str([[front, half], [front, -half], [-rear, -half], [-rear, half]])
        return {"local_costmap": {"ros__parameters": {"footprint": points}}}

    def test_outline_check(self):
        self.assertEqual(check_nav2.problems(self.outline(0.150, 0.203, 0.151), self.SHAPE), [])
        for bad in ((0.130, 0.203, 0.151), (0.150, 0.190, 0.151), (0.150, 0.203, 0.142), (0.2, 0.203, 0.151)):
            with self.subTest(bad):
                self.assertTrue(check_nav2.problems(self.outline(*bad), self.SHAPE))
        self.assertTrue(check_nav2.problems({}, self.SHAPE))


def xacro_command():
    try:
        import ament_index_python  # noqa: F401
    except ImportError:
        return None
    return os.environ.get("XACRO") or shutil.which("xacro")


@unittest.skipUnless(xacro_command(), "xacro is not installed")
class XacroTest(unittest.TestCase):
    """Runs the real file, as the launch does."""

    def expand(self, tensioner=ZERO):
        with tempfile.TemporaryDirectory() as folder:
            prefix = Path(folder)
            index = prefix / "share/ament_index/resource_index/packages"
            index.mkdir(parents=True)
            (index / "sparx_description").touch()
            (prefix / "share/sparx_description").symlink_to(PACKAGE)
            settings = prefix / "tensioner.yaml"
            settings.write_text(yaml.safe_dump(tensioner), encoding="utf-8")
            env = dict(os.environ, AMENT_PREFIX_PATH="{}:{}".format(prefix, os.environ.get("AMENT_PREFIX_PATH", "")))
            return subprocess.run(
                [xacro_command(), str(PACKAGE / "urdf/sparx.urdf.xacro"), "tensioner_file:=" + str(settings)],
                env=env, capture_output=True, text=True, timeout=30)

    def tree(self, tensioner=ZERO):
        result = self.expand(tensioner)
        self.assertEqual(result.returncode, 0, result.stderr)
        return ET.fromstring(result.stdout)

    def frames(self, robot):
        found = {}
        for joint in robot.findall("joint"):
            self.assertEqual(joint.get("type"), "fixed")
            origin = joint.find("origin")
            xyz, rpy = ([float(v) for v in origin.get(k).split()] for k in ("xyz", "rpy"))
            child = joint.find("child").get("link")
            self.assertNotIn(child, found, "two parents")
            found[child] = joint.find("parent").get("link"), (gen.rotation(*rpy), xyz)
        return found

    def test_urdf_matches_the_model(self):
        robot = self.tree()
        frames = self.frames(robot)
        links = [link.get("name") for link in robot.findall("link")]
        self.assertEqual(len(links), len(set(links)))
        self.assertEqual(set(links), set(frames) | {"base_footprint"})
        self.assertFalse([name for name in links if "optical" in name or name.startswith("camera_") and name != "camera_link"])
        want = from_footprint(build()["frames"])
        for name, (rows, position) in from_footprint(frames).items():
            for a, b in zip(position + sum(rows, []), want[name][1] + sum(want[name][0], [])):
                self.assertAlmostEqual(a, b, delta=2e-5, msg=name)

    def outline(self, robot, kind):
        """[[lo, hi] x 3] round all boxes, in base_footprint."""
        poses = from_footprint(self.frames(robot))
        points = []
        for link in robot.findall("link"):
            for shape in link.findall(kind):
                origin = shape.find("origin")
                xyz, rpy = ([float(v) for v in origin.get(k).split()] for k in ("xyz", "rpy"))
                pose = gen.compose(poses[link.get("name")], (gen.rotation(*rpy), xyz))
                size = [float(v) for v in shape.find("geometry/box").get("size").split()]
                points += [gen.apply(pose, [a * size[0] / 2, b * size[1] / 2, c * size[2] / 2])
                           for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]
        return [[min(p[i] for p in points), max(p[i] for p in points)] for i in range(3)]

    def test_boxes_match_the_outline_with_the_tensioner(self):
        for left, right in ((0, 0), (8, 8), (8, 0), (0, 8)):
            with self.subTest(left=left, right=right):
                setting = {"left_mm": left, "right_mm": right}
                robot, shape = self.tree(setting), build(setting)["shape"]
                (front, half), _, (rear, _), _ = shape["footprint"]
                for kind in ("visual", "collision"):
                    x, y, z = self.outline(robot, kind)
                    for got, want in zip(x + y + z, [rear, front, -half, half, 0, shape["height"]]):
                        self.assertAlmostEqual(got, want, delta=2e-4)
                self.assertAlmostEqual(self.frames(robot)["track_front"][1][1][0], front, delta=2e-4)

    def test_bad_tensioner_stops_the_launch(self):
        for bad in ({**ZERO, "left_mm": 8.5}, {**ZERO, "right_mm": -1}, {**ZERO, "left_mm": float("nan")},
                    {**ZERO, "left_mm": "forward"}, {"left_mm": 0}):
            with self.subTest(bad):
                result = self.expand(bad)
                self.assertNotEqual(result.returncode, 0)


if __name__ == "__main__":
    unittest.main()
