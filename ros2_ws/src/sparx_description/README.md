# SparX ROS 2 description

SparX's fixed frames and a simple body shape, measured from the Fusion design `SparX Rebuild - Hybrid`. The CAD is the authority for where the sensors are. Nothing here is adjusted by hand.

```text
map -> odom -> base_footprint -> base_link -> chassis_front
                       |             └-> head_link -> laser_frame
                       |                          └-> camera_link -> Orbbec driver's frames
                       └-> track_front
```

This package owns everything from `base_footprint` down to `laser_frame` and `camera_link`. Mapping and odometry own what is above, the Orbbec driver owns what is below `camera_link`.

| Frame | Where it is |
|---|---|
| `base_footprint` | On the floor, on the centreline, 97.0 mm behind the base plate's front face. SparX turns about here |
| `base_link` | Directly above `base_footprint`, 49 mm up |
| `chassis_front` | Centre of the base plate's front face. Everything is measured from it |
| `track_front` | Floor level, at the front of whichever track reaches further forward |
| `head_link` | On the neck's turning axis, facing the way the camera faces. Fixed for now |
| `laser_frame` | The lidar's scan centre. Its x axis points backwards, as the scan's zero angle does |
| `camera_link` | The depth lens (left imager). The driver adds the colour lens and the optical frames |

Boxes for the tracks, base, body and head are in the URDF as `visual` and `collision`. They have no frames of their own.

## After changing the CAD

1. In Fusion, open `SparX Rebuild - Hybrid` and save it. Unsaved changes are exported too, with a warning.
2. Run [fusion_export.py](cad_export/fusion_export.py) from its path. In a Fusion Python script or through the Fusion connector:

   ```python
   import runpy
   def run(context):
       runpy.run_path(r"C:\path\to\sparx_description\cad_export\fusion_export.py")["run"](context)
   ```

   It only reads the design. It writes `cad_geometry.json`, and stops with a message if a part, joint or datum is missing, or if a visible part belongs to no box. Hiding the head in the view makes no difference.
3. Run the generator, then the tests, from the repository root on a machine with ROS 2 Jazzy and xacro:

   ```bash
   source /opt/ros/jazzy/setup.bash
   python3 ros2_ws/src/sparx_description/scripts/generate_description.py
   python3 -B -m unittest discover -s deployment -p test_description.py
   ```

4. Read `git diff`. It shows exactly what moved.
5. If the lidar or camera moved, update the places in SparX Studio that keep their own copy: `LASER` in `sparx_control/plant.py`, `MOUNT` in `sparx_control/depth_camera.py`, the frames in `web/src/Inspector.tsx`, and `ORIGIN`, `HEIGHT` and `EYE` in `follow/`. Then read the camera calibration again, because it saves the camera position too. Everything else reads the positions live.

**After the head redesign**, first update the names at the top of the exporter: `HEAD`, `CAMERA`, `LIDAR`, `NECK_JOINT`, and `IGNORED` (which lists `Face v2:1` as not part of SparX yet). Then follow the steps above, and put the new intended camera and lidar positions in `EXPECTED` and `test_distances_from_the_plate` in the test. A camera 20° down shows as a pitch of +0.349 on `camera_link`. `laser_frame` and `head_link` stay level. The test checks this with a made-up camera already.

## Settings

- [cad_mapping.yaml](config/cad_mapping.yaml): where the base frames go, and where the lens and scan centre sit inside the camera and lidar.
- [tensioner.yaml](config/tensioner.yaml): see below.
- `urdf/generated_geometry.xacro` and `config/shape.yaml` are generated. Do not edit them.

### Track tensioner

Set `left_mm` and `right_mm` to how far each front wheel's bolt has moved back from the front end of its slot, 0 to 8 mm. 0 is as drawn in CAD. Rerun the generator so `shape.yaml` follows, rebuild, then restart `sparx-description`. The values are read only at startup, and anything outside 0 to 8 stops it from starting.

### Outline for Nav2

Nav2 does not read the boxes. `config/shape.yaml` has the outline seen from above with no margin, the height and the tensioner values used. Compare a Nav2 file with it:

```bash
python3 ros2_ws/src/sparx_description/scripts/check_nav2.py path/to/nav2.yaml
```

## Build and check

```bash
colcon build --symlink-install --packages-select sparx_description
source install/setup.bash
xacro install/sparx_description/share/sparx_description/urdf/sparx.urdf.xacro > /tmp/sparx.urdf
check_urdf /tmp/sparx.urdf
ros2 launch sparx_description description.launch.py
```

`scripts/check_live_tf.py` compares the frames being published with this package. To put it on the robot, follow [the Pi 3 steps](../../../deployment/DESCRIPTION_INSTALL.md).
