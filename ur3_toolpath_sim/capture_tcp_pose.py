import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


def euler_from_quaternion(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class CaptureTcpPose(Node):
    def __init__(self) -> None:
        super().__init__("capture_tcp_pose")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("tcp_frame", "tcp_link")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(0.5, self.capture_once)

    def capture_once(self) -> None:
        base_frame = str(self.get_parameter("base_frame").value)
        tcp_frame = str(self.get_parameter("tcp_frame").value)
        try:
            transform = self.tf_buffer.lookup_transform(
                base_frame,
                tcp_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=1.0),
            )
        except TransformException as exc:
            self.get_logger().warn(f"Waiting for transform {base_frame} -> {tcp_frame}: {exc}")
            return

        t = transform.transform.translation
        q = transform.transform.rotation
        roll, pitch, yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)

        print()
        print("Captured TCP pose:")
        print(f"position_xyz: [{t.x:.9f}, {t.y:.9f}, {t.z:.9f}]")
        print(f"orientation_rpy: [{roll:.12f}, {pitch:.12f}, {yaw:.12f}]")
        print(f"quaternion: [{q.x:.12f}, {q.y:.12f}, {q.z:.12f}, {q.w:.12f}]")
        print()
        print("JSON point example:")
        print(
            "  {"
            f"\"position\": [{t.x:.9f}, {t.y:.9f}, {t.z:.9f}], "
            f"\"orientation_rpy\": [{roll:.12f}, {pitch:.12f}, {yaw:.12f}]"
            "}"
        )
        rclpy.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CaptureTcpPose()
    try:
        rclpy.spin(node)
    finally:
        if rclpy.ok():
            node.destroy_node()


if __name__ == "__main__":
    main()
