import sys
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    MotionPlanRequest,
    OrientationConstraint,
    PositionConstraint,
)
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformException, TransformListener

from ur3_toolpath_sim.csv_loader import ToolpathPoint, load_toolpath_file


class CsvWaypointExecutor(Node):
    def __init__(self) -> None:
        super().__init__("csv_waypoint_executor")

        self.declare_parameter("csv_file", "")
        self.declare_parameter("json_file", "")
        self.declare_parameter("use_json", False)
        self.declare_parameter("gcode_file", "")
        self.declare_parameter("use_gcode", False)
        self.declare_parameter("slicer_output_dir", "/home/sasg/SlicerProgram/outputs")
        self.declare_parameter("use_latest_slicer_output", False)
        self.declare_parameter("group_name", "arm")
        self.declare_parameter("ee_link", "tcp_link")
        self.declare_parameter("planning_frame", "base_link")
        self.declare_parameter("move_group_action", "move_action")
        self.declare_parameter("execute", False)
        self.declare_parameter("position_tolerance", 0.01)
        self.declare_parameter("orientation_tolerance", 0.10)
        self.declare_parameter("planning_time", 10.0)
        self.declare_parameter("planning_attempts", 5)
        self.declare_parameter("velocity_scaling", 0.2)
        self.declare_parameter("acceleration_scaling", 0.2)
        self.declare_parameter("orientation_units", "rad")
        self.declare_parameter("position_units", "m")
        self.declare_parameter("gcode_position_units", "mm")
        self.declare_parameter("position_offset_xyz", [0.0, 0.0, 0.0])
        self.declare_parameter("default_orientation_rpy", [0.0, 1.570796326795, 0.0])
        self.declare_parameter("use_current_orientation", False)
        self.declare_parameter("max_waypoints", 100)
        self.declare_parameter("waypoint_stride", 1)

        action_name = self.get_parameter("move_group_action").value
        self.move_group_client = ActionClient(self, MoveGroup, action_name)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def run(self) -> bool:
        csv_file = self._resolve_toolpath_file()
        if not csv_file:
            self.get_logger().error(
                "Parameter 'csv_file' must point to a toolpath file, or set "
                "'use_latest_slicer_output:=true'."
            )
            return False

        try:
            points = load_toolpath_file(
                toolpath_file=csv_file,
                default_frame_id=self.get_parameter("planning_frame").value,
                orientation_units=self.get_parameter("orientation_units").value,
                position_units=self.get_parameter("position_units").value,
                position_offset_xyz=self._position_offset_xyz(),
                gcode_position_units=self.get_parameter("gcode_position_units").value,
                default_orientation_rpy=self._default_orientation_rpy(),
            )
        except Exception as exc:
            self.get_logger().error(f"Could not load toolpath file: {exc}")
            return False

        if bool(self.get_parameter("use_current_orientation").value):
            current_orientation = self._current_tcp_orientation()
            for point in points:
                point.pose.pose.orientation = current_orientation
            self.get_logger().info(
                "Using current TCP orientation from TF for all waypoints. "
                "Stored JSON/G-code orientations are ignored for this run."
            )

        original_count = len(points)
        points = self._sample_points(points)
        if len(points) != original_count:
            self.get_logger().warn(
                f"Loaded {original_count} waypoint(s), using {len(points)} after sampling. "
                "Tune max_waypoints/waypoint_stride for denser paths."
            )

        execute = bool(self.get_parameter("execute").value)
        mode = "execute" if execute else "plan-only"
        self.get_logger().info(f"Loaded {len(points)} waypoint(s) from {csv_file}. Running in {mode} mode.")

        action_name = self.get_parameter("move_group_action").value
        self.get_logger().info(f"Waiting for MoveIt MoveGroup action server '{action_name}'...")
        if not self.move_group_client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error(
                f"MoveIt action server '{action_name}' was not available. "
                "Run 'ros2 action list' and set the 'move_group_action' parameter to the listed MoveGroup action."
            )
            return False

        for index, point in enumerate(points, start=1):
            if not self._send_waypoint(index, len(points), point, execute):
                return False

        self.get_logger().info("Toolpath processing completed.")
        return True

    def _resolve_toolpath_file(self) -> str:
        if bool(self.get_parameter("use_json").value):
            json_file = str(self.get_parameter("json_file").value).strip()
            if not json_file:
                raise FileNotFoundError("use_json is true, but json_file is empty")
            self.get_logger().info(f"Using prompted JSON file: {json_file}")
            return json_file
        if bool(self.get_parameter("use_gcode").value):
            gcode_file = str(self.get_parameter("gcode_file").value).strip()
            if not gcode_file:
                raise FileNotFoundError("use_gcode is true, but gcode_file is empty")
            self.get_logger().info(f"Using prompted G-code file: {gcode_file}")
            return gcode_file
        if bool(self.get_parameter("use_latest_slicer_output").value):
            output_dir = Path(str(self.get_parameter("slicer_output_dir").value)).expanduser()
            candidates = sorted(output_dir.glob("shell_points_*.csv"), key=lambda path: path.stat().st_mtime)
            if not candidates:
                raise FileNotFoundError(f"No shell_points_*.csv files found in slicer output dir: {output_dir}")
            latest = candidates[-1]
            self.get_logger().info(f"Using latest slicer output: {latest}")
            return str(latest)
        return str(self.get_parameter("csv_file").value)

    def _position_offset_xyz(self) -> tuple[float, float, float]:
        value = self.get_parameter("position_offset_xyz").value
        if len(value) != 3:
            raise ValueError("position_offset_xyz must contain exactly three values: [x, y, z]")
        return (float(value[0]), float(value[1]), float(value[2]))

    def _default_orientation_rpy(self) -> tuple[float, float, float]:
        value = self.get_parameter("default_orientation_rpy").value
        if len(value) != 3:
            raise ValueError("default_orientation_rpy must contain exactly three values: [roll, pitch, yaw]")
        return (float(value[0]), float(value[1]), float(value[2]))

    def _current_tcp_orientation(self):
        planning_frame = str(self.get_parameter("planning_frame").value)
        ee_link = str(self.get_parameter("ee_link").value)
        try:
            transform = self.tf_buffer.lookup_transform(
                planning_frame,
                ee_link,
                rclpy.time.Time(),
                timeout=Duration(seconds=3.0),
            )
        except TransformException as exc:
            raise RuntimeError(
                f"Could not read current TCP orientation from TF {planning_frame} -> {ee_link}: {exc}"
            ) from exc
        return transform.transform.rotation

    def _sample_points(self, points: list[ToolpathPoint]) -> list[ToolpathPoint]:
        stride = max(1, int(self.get_parameter("waypoint_stride").value))
        max_waypoints = int(self.get_parameter("max_waypoints").value)

        sampled = points[::stride]
        if max_waypoints > 0 and len(sampled) > max_waypoints:
            if max_waypoints == 1:
                return [sampled[0]]
            step = (len(sampled) - 1) / float(max_waypoints - 1)
            return [sampled[round(i * step)] for i in range(max_waypoints)]
        return sampled

    def _send_waypoint(self, index: int, total: int, point: ToolpathPoint, execute: bool) -> bool:
        pose = point.pose.pose
        self.get_logger().info(
            "Planning waypoint "
            f"{index}/{total}: x={pose.position.x:.3f}, y={pose.position.y:.3f}, z={pose.position.z:.3f}"
        )

        goal = MoveGroup.Goal()
        goal.request = self._build_motion_plan_request(point)
        goal.planning_options.plan_only = not execute
        goal.planning_options.look_around = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2

        send_future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f"MoveGroup rejected waypoint {index}.")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped_result = result_future.result()
        if wrapped_result is None:
            self.get_logger().error(f"MoveGroup returned no result for waypoint {index}.")
            return False

        result = wrapped_result.result
        if result.error_code.val != result.error_code.SUCCESS:
            self.get_logger().error(
                f"Waypoint {index} failed with MoveIt error code {result.error_code.val}."
            )
            return False

        action = "Executed" if execute else "Planned"
        self.get_logger().info(f"{action} waypoint {index}/{total} successfully.")
        return True

    def _build_motion_plan_request(self, point: ToolpathPoint) -> MotionPlanRequest:
        request = MotionPlanRequest()
        request.group_name = self.get_parameter("group_name").value
        request.num_planning_attempts = int(self.get_parameter("planning_attempts").value)
        request.allowed_planning_time = float(self.get_parameter("planning_time").value)
        request.max_velocity_scaling_factor = self._velocity_scaling(point)
        request.max_acceleration_scaling_factor = float(self.get_parameter("acceleration_scaling").value)
        request.goal_constraints = [self._build_goal_constraints(point)]
        return request

    def _build_goal_constraints(self, point: ToolpathPoint) -> Constraints:
        constraints = Constraints()
        constraints.position_constraints.append(self._build_position_constraint(point))
        constraints.orientation_constraints.append(self._build_orientation_constraint(point))
        return constraints

    def _build_position_constraint(self, point: ToolpathPoint) -> PositionConstraint:
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = [float(self.get_parameter("position_tolerance").value)]

        region = BoundingVolume()
        region.primitives = [primitive]
        region.primitive_poses = [point.pose.pose]

        constraint = PositionConstraint()
        constraint.header.frame_id = point.pose.header.frame_id
        constraint.link_name = self.get_parameter("ee_link").value
        constraint.constraint_region = region
        constraint.weight = 1.0
        return constraint

    def _build_orientation_constraint(self, point: ToolpathPoint) -> OrientationConstraint:
        tolerance = float(self.get_parameter("orientation_tolerance").value)
        constraint = OrientationConstraint()
        constraint.header.frame_id = point.pose.header.frame_id
        constraint.link_name = self.get_parameter("ee_link").value
        constraint.orientation = point.pose.pose.orientation
        constraint.absolute_x_axis_tolerance = tolerance
        constraint.absolute_y_axis_tolerance = tolerance
        constraint.absolute_z_axis_tolerance = tolerance
        constraint.weight = 1.0
        return constraint

    def _velocity_scaling(self, point: ToolpathPoint) -> float:
        if point.speed is None:
            return float(self.get_parameter("velocity_scaling").value)
        return max(0.01, min(float(point.speed), 1.0))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CsvWaypointExecutor()
    success = False
    try:
        success = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if not success:
        sys.exit(1)


if __name__ == "__main__":
    main()
