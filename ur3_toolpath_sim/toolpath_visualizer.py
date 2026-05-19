import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from ur3_toolpath_sim.csv_loader import load_toolpath_file, quaternion_from_euler


class ToolpathVisualizer(Node):
    def __init__(self) -> None:
        super().__init__("toolpath_visualizer")

        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("publish_mesh", True)
        self.declare_parameter("mesh_file", "")
        self.declare_parameter("mesh_position_xyz", [0.25, 0.0, 0.20])
        self.declare_parameter("mesh_orientation_rpy", [0.0, 0.0, 0.0])
        self.declare_parameter("mesh_scale_xyz", [0.001, 0.001, 0.001])
        self.declare_parameter("mesh_color_rgba", [0.7, 0.7, 0.75, 0.35])

        self.declare_parameter("toolpath_file", "")
        self.declare_parameter("json_file", "")
        self.declare_parameter("use_json", False)
        self.declare_parameter("gcode_file", "")
        self.declare_parameter("use_gcode", False)
        self.declare_parameter("publish_point_cloud", True)
        self.declare_parameter("slicer_output_dir", "/home/sasg/SlicerProgram/outputs")
        self.declare_parameter("use_latest_slicer_output", False)
        self.declare_parameter("position_units", "mm")
        self.declare_parameter("gcode_position_units", "mm")
        self.declare_parameter("position_offset_xyz", [0.25, 0.0, 0.20])
        self.declare_parameter("default_orientation_rpy", [0.0, 1.570796326795, 0.0])
        self.declare_parameter("point_stride", 25)

        self.marker_pub = self.create_publisher(Marker, "visualization_marker", 10)
        self.cloud_pub = self.create_publisher(PointCloud2, "slicer_point_cloud", 10)
        self.timer = self.create_timer(1.0, self._publish)

        self.mesh_marker = self._build_mesh_marker()
        self.point_cloud = self._build_point_cloud()

    def _publish(self) -> None:
        stamp = self.get_clock().now().to_msg()
        if self.mesh_marker is not None:
            self.mesh_marker.header.stamp = stamp
            self.marker_pub.publish(self.mesh_marker)
        if self.point_cloud is not None:
            self.point_cloud.header.stamp = stamp
            self.cloud_pub.publish(self.point_cloud)

    def _build_mesh_marker(self) -> Marker | None:
        if not bool(self.get_parameter("publish_mesh").value):
            self.get_logger().info("STL marker disabled.")
            return None
        mesh_file = str(self.get_parameter("mesh_file").value).strip()
        if not mesh_file:
            self.get_logger().info("No mesh_file set; STL marker disabled.")
            return None

        marker = Marker()
        marker.header.frame_id = str(self.get_parameter("frame_id").value)
        marker.ns = "slicer_mesh"
        marker.id = 1
        marker.type = Marker.MESH_RESOURCE
        marker.action = Marker.ADD
        marker.mesh_resource = self._mesh_resource(mesh_file)
        marker.mesh_use_embedded_materials = False

        position = self._float_list("mesh_position_xyz", 3)
        orientation = self._float_list("mesh_orientation_rpy", 3)
        scale = self._float_list("mesh_scale_xyz", 3)
        color = self._float_list("mesh_color_rgba", 4)

        marker.pose.position.x = position[0]
        marker.pose.position.y = position[1]
        marker.pose.position.z = position[2]
        marker.pose.orientation = quaternion_from_euler(*orientation)
        marker.scale.x = scale[0]
        marker.scale.y = scale[1]
        marker.scale.z = scale[2]
        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = color[3]

        self.get_logger().info(f"Publishing STL marker: {marker.mesh_resource}")
        return marker

    def _build_point_cloud(self) -> PointCloud2 | None:
        if not bool(self.get_parameter("publish_point_cloud").value):
            self.get_logger().info("Slicer point cloud disabled.")
            return None
        toolpath_file = self._resolve_toolpath_file()
        if not toolpath_file:
            self.get_logger().info("No toolpath_file set; slicer point cloud disabled.")
            return None

        try:
            points = load_toolpath_file(
                toolpath_file=toolpath_file,
                default_frame_id=str(self.get_parameter("frame_id").value),
                position_units=str(self.get_parameter("position_units").value),
                position_offset_xyz=tuple(self._float_list("position_offset_xyz", 3)),
                gcode_position_units=str(self.get_parameter("gcode_position_units").value),
                default_orientation_rpy=tuple(self._float_list("default_orientation_rpy", 3)),
            )
        except Exception as exc:
            self.get_logger().error(f"Could not load point cloud toolpath: {exc}")
            return None

        stride = max(1, int(self.get_parameter("point_stride").value))
        sampled = points[::stride]
        xyz = [
            (
                float(point.pose.pose.position.x),
                float(point.pose.pose.position.y),
                float(point.pose.pose.position.z),
            )
            for point in sampled
        ]

        self.get_logger().info(
            f"Publishing slicer point cloud from {toolpath_file}: {len(xyz)} point(s) "
            f"sampled from {len(points)}."
        )
        return self._xyz_to_point_cloud(xyz)

    def _resolve_toolpath_file(self) -> str:
        if bool(self.get_parameter("use_json").value):
            json_file = str(self.get_parameter("json_file").value).strip()
            if json_file:
                self.get_logger().info(f"Using prompted JSON file for point cloud: {json_file}")
                return json_file
            self.get_logger().warn("use_json is true, but json_file is empty")
        if bool(self.get_parameter("use_gcode").value):
            gcode_file = str(self.get_parameter("gcode_file").value).strip()
            if gcode_file:
                self.get_logger().info(f"Using prompted G-code file for point cloud: {gcode_file}")
                return gcode_file
            self.get_logger().warn("use_gcode is true, but gcode_file is empty")
        if bool(self.get_parameter("use_latest_slicer_output").value):
            output_dir = Path(str(self.get_parameter("slicer_output_dir").value)).expanduser()
            candidates = sorted(output_dir.glob("shell_points_*.csv"), key=lambda path: path.stat().st_mtime)
            if candidates:
                latest = candidates[-1]
                self.get_logger().info(f"Using latest slicer output for point cloud: {latest}")
                return str(latest)
            self.get_logger().warn(f"No shell_points_*.csv files found in {output_dir}")
        return str(self.get_parameter("toolpath_file").value).strip()

    def _xyz_to_point_cloud(self, xyz: list[tuple[float, float, float]]) -> PointCloud2:
        cloud = PointCloud2()
        cloud.header = Header()
        cloud.header.frame_id = str(self.get_parameter("frame_id").value)
        cloud.height = 1
        cloud.width = len(xyz)
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_dense = True

        import struct

        cloud.data = b"".join(struct.pack("<fff", *point) for point in xyz)
        return cloud

    def _mesh_resource(self, mesh_file: str) -> str:
        if mesh_file.startswith("package://") or mesh_file.startswith("file://"):
            return mesh_file
        return "file://" + str(Path(mesh_file).expanduser().resolve())

    def _float_list(self, parameter_name: str, length: int) -> list[float]:
        values = self.get_parameter(parameter_name).value
        if len(values) != length:
            raise ValueError(f"{parameter_name} must contain exactly {length} values")
        return [float(value) for value in values]


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ToolpathVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
