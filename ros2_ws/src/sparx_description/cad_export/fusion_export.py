"""Measure SparX from the open Hybrid design. Read only: changes nothing in CAD.

Run inside Fusion with ``SparX Rebuild - Hybrid`` active. Writes
``cad_geometry.json`` next to this file. The same design always gives the same
file, so ``git diff`` shows exactly what an edit to the CAD changed.

Every length in the manifest is in metres and every pose is in the
``chassis_front`` frame: origin at the centre of the base plate's front face,
x forward out of the face, y left, z up out of the plate. The Fusion root axes
are never used as robot axes, because the whole robot sits slightly tilted in
them.

A missing part, a missing datum or a visible solid that no group claims stops
the export with a message. Nothing is guessed.
"""
import json
import math
import os

import adsk.core
import adsk.fusion

SCHEMA_VERSION = 2
EXPECTED_DESIGN = "SparX Rebuild - Hybrid"

PLATE = "Base plate:1"
DATUM = "ROS_chassis_front"
HEAD = "Face:1"
CAMERA = HEAD + "+Head:1+Electronics:1+Gemini 355 asm:1+Gemini 335:1"
LIDAR = HEAD + "+Head:1+Electronics:1+Lidar ASm:1+RPLIDAR C1:1"
NECK_JOINT = "Revolute 14"

# The CAD component called "Right Side" is on SparX's left. The export checks.
SIDES = {
    "left": ("Right Side:1", "Track Pieces (R):1",
             ("DC Motor (R):1", "Gearbox (R):1", "Fasteners (R):1")),
    "right": ("Left Side (Mirror):1", "Track Pieces (R)(Mirror):1",
              ("DC Motor (R)(Mirror):1", "Gearbox (R)(Mirror):1",
               "Fasteners (R)(Mirror):1")),
}

# Box name -> the parts that set its size. "path/" means only the bodies owned
# directly by that component, not its children.
GROUPS = {
    "base": (PLATE, "Rear bumper:1", "Battery Pack:1", "Battery Pack Receiver:1"),
    "body_lower": ("Body Frame V3:1/", "Body Frame V3:1+Cross ring:1",
                   "Body Frame V3:1+Waist Frame:1",
                   "Electronics V2:1+PSU Tray:1", "Electronics V2:1+Bay 2:1"),
    "body_upper": ("Body Frame V3:1+Abdomen frame:1", "Body Frame V3:1+Sholders (1):1",
                   "Body Frame V3:1+SBC-01 Side Fixtures:1",
                   "Body Frame V3:1+SBC-01 Front Fixtures:1",
                   "Electronics V2:1+Bay 3:1"),
    "head": (HEAD,),
}

# Top level parts that are not SparX as built. Anything else must be in a group.
IGNORED = ("Body Frame V1:1", "Face v2:1")

COVER_TOLERANCE = 0.0005
CONTACT_TOLERANCE = 0.0005


def dot(a, b):
    return sum(p * q for p, q in zip(a, b))


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def unit(a):
    size = math.sqrt(dot(a, a))
    return [v / size for v in a]


def merge(boxes):
    """Smallest box round several ``[[lo, hi], [lo, hi], [lo, hi]]`` boxes."""
    return [[min(b[i][0] for b in boxes), max(b[i][1] for b in boxes)] for i in range(3)]


def uncovered(box, covers):
    """Parts of ``box`` outside every cover, as a list of smaller boxes."""
    left = [box]
    for cover in covers:
        remaining = []
        for piece in left:
            if any(piece[i][1] <= cover[i][0] or piece[i][0] >= cover[i][1] for i in range(3)):
                remaining.append(piece)
                continue
            core = [list(axis) for axis in piece]
            for i in range(3):
                if core[i][0] < cover[i][0]:
                    cut = [list(axis) for axis in core]
                    cut[i][1] = cover[i][0]
                    remaining.append(cut)
                    core[i][0] = cover[i][0]
                if core[i][1] > cover[i][1]:
                    cut = [list(axis) for axis in core]
                    cut[i][0] = cover[i][1]
                    remaining.append(cut)
                    core[i][1] = cover[i][1]
        left = remaining
    return left


def tidy(value, digits=6):
    if isinstance(value, dict):
        return {key: tidy(item, digits) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [tidy(item, digits) for item in value]
    if isinstance(value, float):
        return round(value, digits) + 0.0
    return value


class Exporter:
    def __init__(self, app, design):
        self.root = design.rootComponent
        self.measure = app.measureManager
        self.missing = []
        self.origin = None
        self.axes = None
        self._vectors = None

    # Finding things -----------------------------------------------------

    def find(self, path):
        occurrence = None
        for name in path.split("+"):
            children = occurrence.childOccurrences if occurrence else self.root.occurrences
            occurrence = next((o for o in children if o.name == name), None)
            if occurrence is None:
                self.missing.append("part " + path)
                return None
        return occurrence

    def stop_if_missing(self):
        if self.missing:
            raise RuntimeError("Not in this design: " + "; ".join(sorted(set(self.missing))))

    # The datum ----------------------------------------------------------

    def read_datum(self):
        plate = self.find(PLATE)
        self.stop_if_missing()
        datum = plate.component.jointOrigins.itemByName(DATUM)
        if datum is None:
            raise RuntimeError("Joint origin {} is missing from {}".format(DATUM, PLATE))
        face = adsk.fusion.BRepFace.cast(datum.geometry.entityOne)
        if face is None or not isinstance(face.geometry, adsk.core.Plane):
            raise RuntimeError(DATUM + " is not attached to a flat face")
        if face.assemblyContext is None:
            face = face.createForAssemblyContext(plate)
        ok, normal = face.evaluator.getNormalAtPoint(face.pointOnFace)
        if not ok:
            raise RuntimeError("Could not read the direction of the datum face")
        centre = face.centroid
        # The joint origin must still sit on the centre of its face.
        placed = datum.geometry.origin
        if centre.distanceTo(placed) > 0.001:
            raise RuntimeError(DATUM + " is no longer at the centre of its face")
        for offset in (datum.offsetX, datum.offsetY, datum.offsetZ):
            if offset is not None and abs(offset.value) > 1e-6:
                raise RuntimeError(DATUM + " has an offset; it must be on the face centre")

        forward = unit(normal.asArray())
        matrix = plate.transform2
        plate_up = unit([matrix.getCell(i, 2) for i in range(3)])
        lean = dot(forward, plate_up)
        if abs(lean) > math.sin(math.radians(0.02)):
            raise RuntimeError("The datum face is not square to the base plate")
        up = unit([u - lean * f for u, f in zip(plate_up, forward)])
        self.origin = list(centre.asArray())
        self.axes = [forward, cross(up, forward), up]
        self._vectors = [adsk.core.Vector3D.create(*axis) for axis in self.axes]
        if merge([box for _, box in self.solids(plate)])[0][1] > 0.0005:
            raise RuntimeError("The base plate sticks out in front of its own datum face")

    def point(self, point):
        offset = [p - o for p, o in zip(point, self.origin)]
        return [dot(offset, axis) * 0.01 for axis in self.axes]

    def direction(self, vector):
        return [dot(vector, axis) for axis in self.axes]

    def pose(self, occurrence):
        """Component frame in the chassis_front frame, as 3x4 rows in metres."""
        matrix = occurrence.transform2
        columns = [self.direction([matrix.getCell(r, c) for r in range(3)]) for c in range(3)]
        position = self.point([matrix.getCell(r, 3) for r in range(3)])
        return [[columns[c][r] for c in range(3)] + [position[r]] for r in range(3)]

    # Measuring ----------------------------------------------------------

    def solids(self, occurrence, own_only=False):
        """Every normally visible solid, as (name, box).

        The visibility of ``occurrence`` itself is ignored, so hiding the head
        while working does not change the export. Hidden parts inside it stay out.
        """
        found = []
        if occurrence.component.isBodiesFolderLightBulbOn:
            for body in occurrence.bRepBodies:
                if body.isSolid and body.isLightBulbOn:
                    found.append((occurrence.fullPathName + "/" + body.name, self.box(body)))
        if not own_only:
            for child in occurrence.childOccurrences or []:
                if child.isLightBulbOn:
                    found += self.solids(child)
        return found

    def box(self, body):
        forward, left, _ = self._vectors
        bounds = self.measure.getOrientedBoundingBox(body, forward, left)
        centre = self.point(bounds.centerPoint.asArray())
        half = [bounds.length * 0.005, bounds.width * 0.005, bounds.height * 0.005]
        return [[c - h, c + h] for c, h in zip(centre, half)]

    def group(self, paths):
        found = []
        for path in paths:
            occurrence = self.find(path.rstrip("/"))
            if occurrence:
                solids = self.solids(occurrence, own_only=path.endswith("/"))
                if not solids:
                    self.missing.append("visible solid in " + path)
                found += solids
        return found


def side_parts(exporter, side):
    """Split one drive side into parts that size the track box and the rest."""
    path, treads_name, inside = SIDES[side]
    outer, inner, treads = [], [], []
    occurrence = exporter.find(path)
    names = [child.name for child in occurrence.childOccurrences] if occurrence else []
    for name in (treads_name,) + inside:
        if name not in names:
            exporter.missing.append("part {}+{}".format(path, name))
    exporter.stop_if_missing()
    for child in occurrence.childOccurrences:
        if not child.isLightBulbOn:
            continue
        solids = exporter.solids(child)
        (inner if child.name in inside else outer).extend(solids)
        if child.name == treads_name:
            treads = solids
    if not treads:
        raise RuntimeError("No visible treads in " + path)
    return outer, inner, treads


def build_manifest(app):
    design = adsk.fusion.Design.cast(app.activeProduct)
    if not design:
        raise RuntimeError("No active Fusion design")
    if design.rootComponent.name != EXPECTED_DESIGN:
        raise RuntimeError("Expected {!r} to be active, found {!r}".format(
            EXPECTED_DESIGN, design.rootComponent.name))
    exporter = Exporter(app, design)
    exporter.read_datum()

    camera, lidar = exporter.find(CAMERA), exporter.find(LIDAR)
    joint = design.rootComponent.joints.itemByName(NECK_JOINT)
    if joint is None:
        exporter.missing.append("joint " + NECK_JOINT)
    ignored = [name for name in IGNORED
               if any(o.name == name for o in design.rootComponent.occurrences)]
    exporter.stop_if_missing()

    # Neck: a line, from the joint's fixed half.
    fixed = joint.geometryOrOriginTwo
    fixed = getattr(fixed, "geometry", fixed) if hasattr(fixed, "geometry") else fixed
    axis = unit(exporter.direction(fixed.primaryAxisVector.asArray()))
    if axis[2] < 0:
        axis = [-v for v in axis]
    neck = {"joint": NECK_JOINT, "point": exporter.point(fixed.origin.asArray()), "axis": axis}

    # Sizes.
    boxes, solids, floor_heights, tracks = {}, [], {}, {}
    for side in SIDES:
        outer, inner, treads = side_parts(exporter, side)
        box = merge([b for _, b in outer])
        middle = (box[1][0] + box[1][1]) / 2
        if (side == "left") != (middle > 0):
            raise RuntimeError("{} is not on SparX's {}".format(SIDES[side][0], side))
        boxes["track_" + side] = box
        solids += outer + inner
        floor_heights[side] = treads
    floor = min(b[2][0] for treads in floor_heights.values() for _, b in treads)
    for side, treads in floor_heights.items():
        touching = [b for _, b in treads if b[2][0] < floor + CONTACT_TOLERANCE]
        everything = merge([b for _, b in treads])
        ground = merge(touching)
        tracks[side] = {
            "tread_front_x": everything[0][1],
            "tread_rear_x": everything[0][0],
            "contact_bodies": len(touching),
            "contact_x": ground[0],
            "contact_height_spread": max(b[2][0] for b in touching) - min(b[2][0] for b in touching),
        }
    for name, paths in GROUPS.items():
        found = exporter.group(paths)
        exporter.stop_if_missing()
        boxes[name] = merge([b for _, b in found])
        solids += found

    # Every visible solid must belong to exactly one group.
    claimed = [name for name, _ in solids]
    visible = []
    for occurrence in design.rootComponent.occurrences:
        if occurrence.name not in ignored:
            visible += [name for name, _ in exporter.solids(occurrence)]
    visible += ["/" + b.name for b in design.rootComponent.bRepBodies
                if b.isSolid and b.isLightBulbOn]
    if sorted(claimed) != sorted(visible):
        extra = sorted(set(visible) - set(claimed))
        raise RuntimeError("Visible parts that no box group claims (or claims twice): "
                           + "; ".join(extra[:10] or ["a part is claimed twice"]))

    # And must be inside the boxes, not only counted.
    grown = [[[lo - COVER_TOLERANCE, hi + COVER_TOLERANCE] for lo, hi in box]
             for box in boxes.values()]
    outside = sorted({name for name, box in solids if uncovered(box, grown)})

    return tidy({
        "schema_version": SCHEMA_VERSION,
        "design": design.rootComponent.name,
        "design_version": app.activeDocument.dataFile.versionNumber,
        "design_had_unsaved_changes": app.activeDocument.isModified,
        "length_unit": "m",
        "frame": "chassis_front: centre of the base plate front face, x forward, y left, z up",
        "datum": {
            "part": PLATE,
            "joint_origin": DATUM,
            "origin_in_fusion_root": [v * 0.01 for v in exporter.origin],
            "axes_in_fusion_root": exporter.axes,
        },
        "components": {
            "camera": {"path": CAMERA, "pose": exporter.pose(camera)},
            "lidar": {"path": LIDAR, "pose": exporter.pose(lidar)},
        },
        "neck": neck,
        "floor_z": floor,
        "tracks": tracks,
        "boxes": boxes,
        "solids_measured": len(solids),
        "solids_outside_boxes": outside,
    }, 9)


def run(_context: str):
    manifest = build_manifest(adsk.core.Application.get())
    here = os.path.dirname(os.path.abspath(globals().get("__file__", "")))
    output = os.path.join(here, "cad_geometry.json")
    if not globals().get("__file__"):
        raise RuntimeError("Run this file from its path, see README.md, so it knows where to write")
    with open(output, "w", encoding="utf-8", newline="\n") as handle:
        json.dump(manifest, handle, indent=2, sort_keys=True)
        handle.write("\n")
    print("Wrote " + output)
    print("Solids measured: {solids_measured}, outside boxes: {solids_outside_boxes}".format(**manifest))
    if manifest["design_had_unsaved_changes"]:
        print("WARNING: the design has unsaved changes, so this is not exactly version {}".format(
            manifest["design_version"]))
