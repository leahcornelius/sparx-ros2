#!/usr/bin/env python3
"""Turn the CAD export into SparX's fixed frames, boxes and outline.

Reads cad_export/cad_geometry.json, config/cad_mapping.yaml and
config/tensioner.yaml. Writes urdf/generated_geometry.xacro and
config/shape.yaml. Give --check to compare without writing.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
TENSIONER_RANGE_MM = 8.0
HEADING_TOLERANCE = math.radians(0.1)  # Between the camera and the lidar.
NOISE = 1e-5  # Metres or radians. Smaller values are rounding left by CAD.
SIDES = ("left", "right")


# Rigid transforms as (3x3 rows, position) ----------------------------------

def dot(a, b):
    return sum(p * q for p, q in zip(a, b))


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def unit(a):
    size = math.sqrt(dot(a, a))
    if size < 1e-6:
        raise ValueError("A direction in the CAD export has no length")
    return [v / size for v in a]


def transpose(rows):
    return [list(column) for column in zip(*rows)]


def apply(transform, point):
    rows, position = transform
    return [dot(row, point) + p for row, p in zip(rows, position)]


def compose(a, b):
    columns = transpose(b[0])
    return [[dot(row, c) for c in columns] for row in a[0]], apply(a, b[1])


def inverse(transform):
    rows = transpose(transform[0])
    return rows, [-dot(row, transform[1]) for row in rows]


def rotation(roll=0.0, pitch=0.0, yaw=0.0):
    """ROS fixed-axis roll, pitch, yaw. Positive pitch points the nose down."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def rpy(rows):
    pitch = math.asin(max(-1.0, min(1.0, -rows[2][0])))
    if abs(math.cos(pitch)) < 1e-6:
        raise ValueError("A frame points straight up or down, which roll/pitch/yaw cannot describe")
    return [math.atan2(rows[2][1], rows[2][2]), pitch, math.atan2(rows[1][0], rows[0][0])]


IDENTITY = rotation()


# Inputs --------------------------------------------------------------------

def read_tensioner(values):
    """The left and right tensioner positions in mm, or an error."""
    if not isinstance(values, dict) or set(values) != {"left_mm", "right_mm"}:
        raise ValueError("The tensioner file needs exactly left_mm and right_mm")
    for name, value in values.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not 0 <= value <= TENSIONER_RANGE_MM:
            raise ValueError("{} must be a number from 0 to 8, not {!r}".format(name, value))
    return {side: float(values[side + "_mm"]) for side in SIDES}


def sensor(manifest, mapping, name, point):
    """A sensor's measuring point, with its axes turned to forward, left, up."""
    pose = manifest["components"][name]["pose"]
    component = [row[:3] for row in pose], [row[3] for row in pose]
    axes = mapping[name]["axes"]
    columns = [["xyz".index(axes[way]) == i for i in range(3)] for way in ("forward", "left", "up")]
    rows = transpose([[float(v) for v in column] for column in columns])
    if dot(cross(*columns[:2]), columns[2]) != 1:
        raise ValueError("The {} axes in the mapping are not right-handed".format(name))
    return compose(component, (rows, mapping[name][point]))


# The model -----------------------------------------------------------------

def build(manifest, mapping, tensioner_values):
    """Frames, boxes and outline. Poses are parent -> child in metres."""
    if manifest.get("schema_version") != 2 or mapping.get("schema_version") != 2:
        raise ValueError("The CAD export and the mapping must both be schema version 2")
    if manifest["design"] != mapping["design"]:
        raise ValueError("The CAD export is from {!r}, not {!r}".format(
            manifest["design"], mapping["design"]))
    if manifest["solids_outside_boxes"]:
        raise ValueError("Parts stick out of every box: " + "; ".join(manifest["solids_outside_boxes"][:10]))
    tensioner = read_tensioner(tensioner_values)

    # Everything in the export is measured from chassis_front.
    behind, floor = mapping["base"]["footprint_behind_face"], manifest["floor_z"]
    footprint = IDENTITY, [-behind, 0.0, floor]
    base = IDENTITY, [-behind, 0.0, mapping["base"]["link_above_face_centre"]]

    camera = sensor(manifest, mapping, "camera", "depth_lens")
    scan = sensor(manifest, mapping, "lidar", "scan_centre")
    turn = rpy(scan[0])[2] - rpy(camera[0])[2]
    if abs(turn) > HEADING_TOLERANCE:
        raise ValueError("The camera and lidar headings differ by {:.2f} degrees in CAD".format(
            math.degrees(turn)))
    laser = compose(scan, (rotation(yaw=math.radians(mapping["lidar"]["scan_yaw_deg"])), [0.0] * 3))

    # head_link: on the neck axis, facing where the camera faces.
    up = unit(manifest["neck"]["axis"])
    facing = [row[0] for row in camera[0]]
    lean = dot(facing, up)
    forward = unit([f - lean * u for f, u in zip(facing, up)])
    head = transpose([forward, cross(up, forward), up]), manifest["neck"]["point"]

    fronts = {side: manifest["tracks"][side]["tread_front_x"] - tensioner[side] / 1000 for side in SIDES}
    fully_forward = {side: manifest["tracks"][side]["tread_front_x"] for side in SIDES}

    def between(parent, child):
        return compose(inverse(parent), child)

    frames = {
        "base_link": ("base_footprint", between(footprint, base)),
        "chassis_front": ("base_link", between(base, (IDENTITY, [0.0] * 3))),
        "track_front": ("base_footprint", (IDENTITY, [behind + max(fronts.values()), 0.0, 0.0])),
        "head_link": ("base_link", between(base, head)),
        "laser_frame": ("head_link", between(head, laser)),
        "camera_link": ("head_link", between(head, camera)),
    }

    boxes, corners = {}, []
    for name, box in sorted(manifest["boxes"].items()):
        side = name[6:] if name.startswith("track_") else None
        if side and abs(box[0][1] - fully_forward[side]) > 0.0005:
            raise ValueError("The front of {} is not its treads, so the tensioner cannot move it".format(name))
        link, frame = ("head_link", head) if name == "head" else ("base_link", base)
        centre = IDENTITY, [(lo + hi) / 2 for lo, hi in box]
        boxes[name] = {"link": link, "size": [hi - lo for lo, hi in box],
                       "pose": between(frame, centre), "side": side}
        corners.append([[box[0][0], fronts[side] if side else box[0][1]], box[1], box[2]])
    front = max(c[0][1] for c in corners) + behind
    rear = min(c[0][0] for c in corners) + behind
    half = max(abs(v) for c in corners for v in c[1])
    shape = {
        "design_version": manifest["design_version"],
        "tensioner_mm": {side: tensioner[side] for side in SIDES},
        "footprint": [[round(x, 4), round(y, 4)] for x, y in
                      ((front, half), (front, -half), (rear, -half), (rear, half))],
        "height": round(max(c[2][1] for c in corners) - floor, 4),
    }
    return {"frames": frames, "boxes": boxes, "shape": shape,
            "fully_forward": {side: behind + x for side, x in fully_forward.items()}}


# Output --------------------------------------------------------------------

def text(values):
    return " ".join("{:.6f}".format(0.0 if abs(v) < NOISE else v).rstrip("0").rstrip(".")
                    for v in values)


def origin(pose):
    return 'xyz="{}" rpy="{}"'.format(text(pose[1]), text(rpy(pose[0])))


def render_xacro(model, manifest):
    lines = ['<?xml version="1.0"?>',
             "<!-- Generated by scripts/generate_description.py from {} v{}. Do not edit. -->".format(
                 manifest["design"], manifest["design_version"]),
             '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="sparx_generated">',
             '  <link name="base_footprint"/>']
    for child, (parent, pose) in model["frames"].items():
        boxes = [(n, b) for n, b in model["boxes"].items() if b["link"] == child]
        lines.append('  <link name="{}"{}>'.format(child, "" if boxes else "/"))
        for name, box in boxes:
            back = ' back="${{{}_back}}"'.format(box["side"]) if box["side"] else ""
            lines.append('    <xacro:box name="{}" size="{}" {}{}/>'.format(
                name, text(box["size"]), origin(box["pose"]), back))
        if boxes:
            lines.append("  </link>")
        place = origin(pose)
        if child == "track_front":
            # Whichever side reaches further forward. The side fronts are from CAD.
            place = 'xyz="${{max({})}} 0 0" rpy="0 0 0"'.format(", ".join(
                "{} - {}_back".format(text([model["fully_forward"][s]]), s) for s in SIDES))
        lines += ['  <joint name="{}_to_{}" type="fixed">'.format(parent, child),
                  '    <parent link="{}"/><child link="{}"/>'.format(parent, child),
                  "    <origin {}/>".format(place), "  </joint>"]
    return "\n".join(lines + ["</robot>", ""])


def render_shape(shape):
    return ("# Generated by scripts/generate_description.py. Do not edit.\n"
            "# SparX's outline seen from above and their height, in metres, with no margin.\n"
            "# x and y are the same in base_footprint and base_link. Height is above the floor.\n"
            + yaml.safe_dump(shape, sort_keys=False, default_flow_style=None))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="fail if the generated files are out of date")
    args = parser.parse_args()
    manifest = json.loads((PACKAGE / "cad_export/cad_geometry.json").read_text(encoding="utf-8"))
    mapping = yaml.safe_load((PACKAGE / "config/cad_mapping.yaml").read_text(encoding="utf-8"))
    tensioner = yaml.safe_load((PACKAGE / "config/tensioner.yaml").read_text(encoding="utf-8"))
    model = build(manifest, mapping, tensioner)
    stale = []
    for name, content in (("urdf/generated_geometry.xacro", render_xacro(model, manifest)),
                          ("config/shape.yaml", render_shape(model["shape"]))):
        path = PACKAGE / name
        if args.check:
            if not path.exists() or path.read_text(encoding="utf-8") != content:
                stale.append(name)
        else:
            path.write_text(content, encoding="utf-8", newline="\n")
            print("Wrote", path)
    if manifest["design_had_unsaved_changes"]:
        print("WARNING: the CAD export was made with unsaved changes in Fusion", file=sys.stderr)
    if stale:
        sys.exit("Out of date, run generate_description.py: " + ", ".join(stale))


if __name__ == "__main__":
    main()
