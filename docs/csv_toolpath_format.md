# Slicer Toolpath Format

This package adds a file-driven waypoint layer on top of the existing UR3
MoveIt 2 simulation. The preferred format is layered JSON, with CSV and
simple slicer-style G-code kept as compatibility formats.

## Host-to-VM workflow

If the slicer runs outside VMware, export the toolpath into a folder shared with
the VM. VMware shared folders are commonly mounted inside Ubuntu under:

```bash
/mnt/hgfs/<shared-folder-name>
```

The ROS launch can read directly from that path:

```bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py \
  csv_file:=/mnt/hgfs/toolpaths/part.gcode \
  execute:=true
```

The launch argument `csv_file` is kept for backwards compatibility, but it can
point to `.csv`, `.json`, `.gcode`, `.gco`, or `.nc` files.

## Layered JSON format

Layered JSON is recommended for slicer integration because it can store layers,
metadata, process values, and tool orientation cleanly.

Run a JSON toolpath:

```bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py \
  use_json:=true \
  json_file:=/path/to/layered_toolpath.json
```

Minimal structure:

```json
{
  "schema": "ur3_toolpath_sim.layered_toolpath.v1",
  "metadata": {
    "frame_id": "base_link",
    "position_units": "mm",
    "orientation_units": "rad",
    "position_offset_xyz": [0.25, 0.0, 0.20],
    "default_orientation_rpy": [0.0, 1.570796326795, 0.0]
  },
  "layers": [
    {
      "index": 0,
      "z": 0.0,
      "orientation_rpy": [0.0, 1.570796326795, 0.0],
      "points": [
        {"position": [0.0, 0.0, 0.0], "speed": 0.2, "extrude": 0.0},
        {"position": [20.0, 0.0, 0.0], "speed": 0.2, "extrude": 0.2}
      ]
    }
  ]
}
```

Each point can be either an object or a compact list:

```json
{"position": [x, y, z], "orientation_rpy": [roll, pitch, yaw], "speed": 0.2, "extrude": 1.0}
```

or:

```json
[x, y, z]
```

If a point has no orientation, the layer orientation is used. If the layer has
no orientation, `metadata.default_orientation_rpy` is used.

You can also explicitly prompt the launch to use G-code:

```bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py \
  use_gcode:=true \
  gcode_file:=/mnt/hgfs/toolpaths/part.gcode
```

## CSV format

Required columns:

- `x`, `y`, `z`: target end-effector position.

Orientation can be provided in either form:

- `roll`, `pitch`, `yaw`: Euler angles, using `orientation_units` from the node parameters.
- `qx`, `qy`, `qz`, `qw`: quaternion orientation.

Optional columns:

- `frame_id`: overrides the default planning frame for a row.
- `speed`: MoveIt velocity scaling for that row, clamped to `0.01` through `1.0`.
- `extrude`: process metadata for future print-head control. It is parsed but not yet sent to hardware.

Example:

```csv
x,y,z,roll,pitch,yaw,speed,extrude
0.250,0.000,0.220,0.0,1.5708,0.0,0.20,0.0
0.280,0.050,0.220,0.0,1.5708,0.0,0.20,1.0
```

CSV positions are interpreted as metres by default. If your slicer or
post-processor exports CSV in millimetres, set this in
`config/csv_waypoint_executor.yaml`:

```yaml
position_units: mm
```

## G-code format

The G-code parser reads `G0` and `G1` motion commands with `X`, `Y`, and `Z`
coordinates. Slicer G-code is interpreted in millimetres by default.

Example:

```gcode
G90
G1 X0.0 Y0.0 Z0.0 A0.0 B90.0 C0.0 F1200 E0.0
G1 X20.0 Y0.0 Z0.0 A0.0 B90.0 C0.0 F1200 E0.2
```

Optional `A`, `B`, and `C` values are interpreted as tool roll, pitch, and yaw
angles in degrees. Standard 3-axis slicer G-code can omit them, in which case
the parser keeps the default tool orientation.

The default tool orientation is configured as:

```yaml
default_orientation_rpy: [0.0, 1.570796326795, 0.0]
```

This is the current convention used in the package for a TCP facing directly
downward. If a G-code line contains `A`, `B`, or `C`, those values override the
default orientation from that line onward.

The `E` value is parsed as process metadata for future extrusion or print-head
control, but it is not currently sent to hardware.

## Coordinate placement

Slicer coordinates usually describe positions on a printer bed, not robot
coordinates. After unit conversion, the executor applies `position_offset_xyz`
from `config/csv_waypoint_executor.yaml`.

For example:

```yaml
position_offset_xyz: [0.25, -0.10, 0.18]
```

This places slicer coordinate `(0, 0, 0)` at `(0.25, -0.10, 0.18)` in the
robot `base_link` frame.

The executor defaults to the current robot names from the existing MoveIt
configuration:

- MoveIt group: `arm`
- End-effector link: `link_6`
- Planning frame: `base_link`

By default, the launch file runs in plan-only mode:

```bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py
```

Execution can be enabled explicitly:

```bash
ros2 launch ur3_toolpath_sim csv_toolpath_sim.launch.py execute:=true
```
