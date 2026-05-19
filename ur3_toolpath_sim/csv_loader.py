import csv
import json
import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

from geometry_msgs.msg import PoseStamped, Quaternion


REQUIRED_POSITION_COLUMNS = ("x", "y", "z")
RPY_COLUMNS = ("roll", "pitch", "yaw")
QUATERNION_COLUMNS = ("qx", "qy", "qz", "qw")
GCODE_MOVE_COMMANDS = {"G0", "G00", "G1", "G01"}


@dataclass(frozen=True)
class ToolpathPoint:
    pose: PoseStamped
    speed: float | None = None
    extrude: float | None = None


def quaternion_from_euler(roll: float, pitch: float, yaw: float) -> Quaternion:
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    return Quaternion(
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy,
        w=cr * cp * cy + sr * sp * sy,
    )


def load_toolpath_csv(
    csv_file: str | Path,
    default_frame_id: str,
    orientation_units: str = "rad",
    position_units: str = "m",
    position_offset_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    default_orientation_rpy: tuple[float, float, float] = (0.0, math.pi / 2.0, 0.0),
) -> list[ToolpathPoint]:
    path = Path(csv_file).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f"CSV toolpath file does not exist: {path}")

    with path.open("r", newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(_without_comment_lines(stream))
        if not reader.fieldnames:
            raise ValueError(f"CSV file has no header row: {path}")

        fieldnames = {name.strip() for name in reader.fieldnames if name}
        _validate_headers(fieldnames)

        points = []
        for row_number, row in enumerate(reader, start=2):
            if _is_empty_row(row):
                continue
            points.append(
                _row_to_toolpath_point(
                    row=row,
                    row_number=row_number,
                    default_frame_id=default_frame_id,
                    orientation_units=orientation_units,
                    position_units=position_units,
                    position_offset_xyz=position_offset_xyz,
                    default_orientation_rpy=default_orientation_rpy,
                )
            )

    if not points:
        raise ValueError(f"CSV file contains no waypoint rows: {path}")
    return points


def load_toolpath_file(
    toolpath_file: str | Path,
    default_frame_id: str,
    orientation_units: str = "rad",
    position_units: str = "m",
    position_offset_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    gcode_position_units: str = "mm",
    default_orientation_rpy: tuple[float, float, float] = (0.0, math.pi / 2.0, 0.0),
) -> list[ToolpathPoint]:
    path = Path(toolpath_file).expanduser()
    suffix = path.suffix.lower()
    if suffix == ".json":
        return load_toolpath_json(
            path,
            default_frame_id=default_frame_id,
            orientation_units=orientation_units,
            position_units=position_units,
            position_offset_xyz=position_offset_xyz,
            default_orientation_rpy=default_orientation_rpy,
        )
    if suffix in {".gcode", ".gco", ".nc"}:
        return load_toolpath_gcode(
            path,
            default_frame_id=default_frame_id,
            position_units=gcode_position_units,
            position_offset_xyz=position_offset_xyz,
            default_orientation_rpy=default_orientation_rpy,
        )
    return load_toolpath_csv(
        path,
        default_frame_id=default_frame_id,
        orientation_units=orientation_units,
        position_units=position_units,
        position_offset_xyz=position_offset_xyz,
        default_orientation_rpy=default_orientation_rpy,
    )


def load_toolpath_json(
    json_file: str | Path,
    default_frame_id: str,
    orientation_units: str = "rad",
    position_units: str = "m",
    position_offset_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    default_orientation_rpy: tuple[float, float, float] = (0.0, math.pi / 2.0, 0.0),
) -> list[ToolpathPoint]:
    path = Path(json_file).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f"JSON toolpath file does not exist: {path}")

    with path.open("r", encoding="utf-8") as stream:
        document = json.load(stream)

    if isinstance(document, list):
        document = {"points": document}
    if not isinstance(document, dict):
        raise ValueError("JSON toolpath root must be an object or a list of points")

    metadata = document.get("metadata", {})
    frame_id = document.get("frame_id", metadata.get("frame_id", default_frame_id))
    doc_position_units = document.get(
        "position_units",
        document.get("coordinate_units", metadata.get("position_units", metadata.get("coordinate_units", position_units))),
    )
    doc_orientation_units = document.get("orientation_units", metadata.get("orientation_units", orientation_units))
    doc_offset = tuple(document.get("position_offset_xyz", metadata.get("position_offset_xyz", position_offset_xyz)))
    doc_default_orientation = tuple(
        document.get("default_orientation_rpy", metadata.get("default_orientation_rpy", default_orientation_rpy))
    )

    if len(doc_offset) != 3:
        raise ValueError("JSON position_offset_xyz must contain exactly three values")
    if len(doc_default_orientation) != 3:
        raise ValueError("JSON default_orientation_rpy must contain exactly three values")

    raw_layers = document.get("layers")
    if raw_layers is None:
        raw_layers = [{"index": 0, "points": document.get("points", [])}]
    if not isinstance(raw_layers, list):
        raise ValueError("JSON 'layers' must be a list")

    points: list[ToolpathPoint] = []
    for layer_index, layer in enumerate(raw_layers):
        if not isinstance(layer, dict):
            raise ValueError(f"JSON layer {layer_index} must be an object")
        layer_points = layer.get("points", [])
        if not isinstance(layer_points, list):
            raise ValueError(f"JSON layer {layer_index} field 'points' must be a list")
        layer_orientation = tuple(layer.get("orientation_rpy", doc_default_orientation))
        if len(layer_orientation) != 3:
            raise ValueError(f"JSON layer {layer_index} orientation_rpy must contain three values")
        for point_index, raw_point in enumerate(layer_points):
            points.append(
                _json_point_to_toolpath_point(
                    raw_point=raw_point,
                    layer_index=layer_index,
                    point_index=point_index,
                    default_frame_id=str(frame_id),
                    position_units=str(layer.get("position_units", doc_position_units)),
                    orientation_units=str(layer.get("orientation_units", doc_orientation_units)),
                    position_offset_xyz=tuple(float(value) for value in doc_offset),
                    default_orientation_rpy=tuple(float(value) for value in layer_orientation),
                )
            )

    if not points:
        raise ValueError(f"JSON file contains no toolpath points: {path}")
    return points


def load_toolpath_gcode(
    gcode_file: str | Path,
    default_frame_id: str,
    position_units: str = "mm",
    position_offset_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    default_orientation_rpy: tuple[float, float, float] = (0.0, math.pi / 2.0, 0.0),
) -> list[ToolpathPoint]:
    path = Path(gcode_file).expanduser()
    if not path.is_file():
        raise FileNotFoundError(f"G-code toolpath file does not exist: {path}")

    scale = _position_scale(position_units)
    absolute_positioning = True
    current = {
        "X": 0.0,
        "Y": 0.0,
        "Z": 0.0,
        "E": 0.0,
        "A": math.degrees(default_orientation_rpy[0]),
        "B": math.degrees(default_orientation_rpy[1]),
        "C": math.degrees(default_orientation_rpy[2]),
    }
    points: list[ToolpathPoint] = []

    with path.open("r", encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, start=1):
            words = _gcode_words(line)
            if not words:
                continue

            command = _gcode_command(words)
            if command == "G90":
                absolute_positioning = True
                continue
            if command == "G91":
                absolute_positioning = False
                continue
            if command not in GCODE_MOVE_COMMANDS:
                continue

            has_motion_axis = any(axis in words for axis in ("X", "Y", "Z"))
            if not has_motion_axis:
                continue

            for axis in ("X", "Y", "Z", "E", "A", "B", "C"):
                if axis not in words:
                    continue
                value = _gcode_float(words[axis], line_number, axis)
                if absolute_positioning or axis in ("A", "B", "C"):
                    current[axis] = value
                else:
                    current[axis] += value

            points.append(
                _gcode_point_to_toolpath_point(
                    current=current,
                    scale=scale,
                    default_frame_id=default_frame_id,
                    position_offset_xyz=position_offset_xyz,
                    feed_rate=words.get("F"),
                    line_number=line_number,
                )
            )

    if not points:
        raise ValueError(f"G-code file contains no G0/G1 XYZ motion rows: {path}")
    return points


def _json_point_to_toolpath_point(
    raw_point,
    layer_index: int,
    point_index: int,
    default_frame_id: str,
    position_units: str,
    orientation_units: str,
    position_offset_xyz: tuple[float, float, float],
    default_orientation_rpy: tuple[float, float, float],
) -> ToolpathPoint:
    pose = PoseStamped()
    pose.header.frame_id = default_frame_id
    scale = _position_scale(position_units)

    speed = None
    extrude = None
    orientation_rpy = default_orientation_rpy
    quaternion = None

    if isinstance(raw_point, list):
        if len(raw_point) < 3:
            raise ValueError(f"JSON layer {layer_index} point {point_index} list must contain at least x,y,z")
        xyz = raw_point[:3]
    elif isinstance(raw_point, dict):
        if "position" in raw_point:
            xyz = raw_point["position"]
        else:
            xyz = [raw_point.get("x"), raw_point.get("y"), raw_point.get("z")]
        speed = raw_point.get("speed")
        extrude = raw_point.get("extrude", raw_point.get("e"))
        if "orientation_rpy" in raw_point:
            orientation_rpy = tuple(raw_point["orientation_rpy"])
        elif all(key in raw_point for key in ("roll", "pitch", "yaw")):
            orientation_rpy = (raw_point["roll"], raw_point["pitch"], raw_point["yaw"])
        if "quaternion" in raw_point:
            quaternion = raw_point["quaternion"]
        elif all(key in raw_point for key in ("qx", "qy", "qz", "qw")):
            quaternion = [raw_point["qx"], raw_point["qy"], raw_point["qz"], raw_point["qw"]]
    else:
        raise ValueError(f"JSON layer {layer_index} point {point_index} must be a list or object")

    if len(xyz) != 3 or any(value is None for value in xyz):
        raise ValueError(f"JSON layer {layer_index} point {point_index} must contain x,y,z")

    pose.pose.position.x = float(xyz[0]) * scale + position_offset_xyz[0]
    pose.pose.position.y = float(xyz[1]) * scale + position_offset_xyz[1]
    pose.pose.position.z = float(xyz[2]) * scale + position_offset_xyz[2]

    if quaternion is not None:
        if len(quaternion) != 4:
            raise ValueError(f"JSON layer {layer_index} point {point_index} quaternion must contain four values")
        pose.pose.orientation = Quaternion(
            x=float(quaternion[0]),
            y=float(quaternion[1]),
            z=float(quaternion[2]),
            w=float(quaternion[3]),
        )
    else:
        if len(orientation_rpy) != 3:
            raise ValueError(f"JSON layer {layer_index} point {point_index} orientation_rpy must contain three values")
        roll, pitch, yaw = (float(value) for value in orientation_rpy)
        if orientation_units == "deg":
            roll = math.radians(roll)
            pitch = math.radians(pitch)
            yaw = math.radians(yaw)
        elif orientation_units != "rad":
            raise ValueError("orientation_units must be 'rad' or 'deg'")
        pose.pose.orientation = quaternion_from_euler(roll, pitch, yaw)

    return ToolpathPoint(
        pose=pose,
        speed=None if speed is None else float(speed),
        extrude=None if extrude is None else float(extrude),
    )


def _without_comment_lines(stream: Iterable[str]) -> Iterable[str]:
    for line in stream:
        stripped = line.lstrip()
        if stripped.startswith("#") or not stripped:
            continue
        yield line


def _validate_headers(fieldnames: set[str]) -> None:
    missing = [name for name in REQUIRED_POSITION_COLUMNS if name not in fieldnames]
    if missing:
        raise ValueError(f"CSV is missing required columns: {', '.join(missing)}")

    has_rpy = all(name in fieldnames for name in RPY_COLUMNS)
    has_quaternion = all(name in fieldnames for name in QUATERNION_COLUMNS)
    if has_rpy and has_quaternion:
        raise ValueError("CSV must use either roll/pitch/yaw or qx/qy/qz/qw, not both")

    partial_rpy = any(name in fieldnames for name in RPY_COLUMNS) and not has_rpy
    partial_quaternion = any(name in fieldnames for name in QUATERNION_COLUMNS) and not has_quaternion
    if partial_rpy:
        raise ValueError("CSV orientation requires all roll, pitch, and yaw columns")
    if partial_quaternion:
        raise ValueError("CSV quaternion orientation requires all qx, qy, qz, and qw columns")


def _row_to_toolpath_point(
    row: dict[str, str],
    row_number: int,
    default_frame_id: str,
    orientation_units: str,
    position_units: str,
    position_offset_xyz: tuple[float, float, float],
    default_orientation_rpy: tuple[float, float, float],
) -> ToolpathPoint:
    scale = _position_scale(position_units)
    pose = PoseStamped()
    pose.header.frame_id = _optional_string(row, "frame_id") or default_frame_id
    pose.pose.position.x = _required_float(row, "x", row_number) * scale + position_offset_xyz[0]
    pose.pose.position.y = _required_float(row, "y", row_number) * scale + position_offset_xyz[1]
    pose.pose.position.z = _required_float(row, "z", row_number) * scale + position_offset_xyz[2]

    if _has_values(row, RPY_COLUMNS):
        roll = _required_float(row, "roll", row_number)
        pitch = _required_float(row, "pitch", row_number)
        yaw = _required_float(row, "yaw", row_number)
        if orientation_units == "deg":
            roll = math.radians(roll)
            pitch = math.radians(pitch)
            yaw = math.radians(yaw)
        elif orientation_units != "rad":
            raise ValueError("orientation_units must be 'rad' or 'deg'")
        pose.pose.orientation = quaternion_from_euler(roll, pitch, yaw)
    elif _has_values(row, QUATERNION_COLUMNS):
        pose.pose.orientation = Quaternion(
            x=_required_float(row, "qx", row_number),
            y=_required_float(row, "qy", row_number),
            z=_required_float(row, "qz", row_number),
            w=_required_float(row, "qw", row_number),
        )
    else:
        pose.pose.orientation = quaternion_from_euler(*default_orientation_rpy)

    return ToolpathPoint(
        pose=pose,
        speed=_optional_float(row, "speed", row_number),
        extrude=_optional_float(row, "extrude", row_number),
    )


def _gcode_point_to_toolpath_point(
    current: dict[str, float],
    scale: float,
    default_frame_id: str,
    position_offset_xyz: tuple[float, float, float],
    feed_rate: str | None,
    line_number: int,
) -> ToolpathPoint:
    pose = PoseStamped()
    pose.header.frame_id = default_frame_id
    pose.pose.position.x = current["X"] * scale + position_offset_xyz[0]
    pose.pose.position.y = current["Y"] * scale + position_offset_xyz[1]
    pose.pose.position.z = current["Z"] * scale + position_offset_xyz[2]

    # A/B/C are interpreted as roll/pitch/yaw in degrees for slicers or post-processors
    # that export tool angles as extra rotary axes. Standard 3-axis G-code can omit them.
    pose.pose.orientation = quaternion_from_euler(
        math.radians(current["A"]),
        math.radians(current["B"]),
        math.radians(current["C"]),
    )

    return ToolpathPoint(
        pose=pose,
        speed=None,
        extrude=current.get("E"),
    )


def _gcode_words(line: str) -> dict[str, str]:
    command_part = line.split(";", 1)[0].strip()
    if not command_part:
        return {}
    words = {}
    for match in re.finditer(r"([A-Za-z])\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+))", command_part):
        letter = match.group(1).upper()
        words[letter] = match.group(2)
    return words


def _gcode_command(words: dict[str, str]) -> str | None:
    if "G" not in words:
        return None
    value = words["G"]
    try:
        return f"G{int(float(value)):02d}"
    except ValueError:
        return None


def _gcode_float(value: str, line_number: int, key: str) -> float:
    try:
        return float(value)
    except ValueError as exc:
        raise ValueError(f"G-code line {line_number} has invalid value for '{key}': {value}") from exc


def _position_scale(position_units: str) -> float:
    if position_units == "m":
        return 1.0
    if position_units == "mm":
        return 0.001
    raise ValueError("position_units must be 'm' or 'mm'")


def _required_float(row: dict[str, str], key: str, row_number: int) -> float:
    value = row.get(key)
    if value is None or value.strip() == "":
        raise ValueError(f"CSV row {row_number} is missing value for '{key}'")
    try:
        return float(value)
    except ValueError as exc:
        raise ValueError(f"CSV row {row_number} has invalid float for '{key}': {value}") from exc


def _optional_float(row: dict[str, str], key: str, row_number: int) -> float | None:
    value = row.get(key)
    if value is None or value.strip() == "":
        return None
    try:
        return float(value)
    except ValueError as exc:
        raise ValueError(f"CSV row {row_number} has invalid float for '{key}': {value}") from exc


def _optional_string(row: dict[str, str], key: str) -> str | None:
    value = row.get(key)
    if value is None or value.strip() == "":
        return None
    return value.strip()


def _has_values(row: dict[str, str], keys: tuple[str, ...]) -> bool:
    return all(row.get(key, "").strip() != "" for key in keys)


def _is_empty_row(row: dict[str, str]) -> bool:
    return all(value is None or value.strip() == "" for value in row.values())
