#!/usr/bin/env python3

import math
import time
import rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from topic_tools_interfaces.srv import MuxSelect


def quaternion_from_yaw(yaw):
    # roll = pitch = 0
    qx = 0.0
    qy = 0.0
    qz = math.sin(yaw / 2.0)
    qw = math.cos(yaw / 2.0)
    return qx, qy, qz, qw


def _wait_for_future(node, future, timeout_sec: float, *, spin_timeout_sec: float = 0.1) -> bool:
    """Spin the node until the future is done or timeout occurs.

    Uses wall-clock time so it still works when /clock isn't publishing.
    """
    if timeout_sec is None:
        while rclpy.ok() and not future.done():
            rclpy.spin_once(node, timeout_sec=spin_timeout_sec)
        return future.done()

    deadline = time.monotonic() + float(timeout_sec)
    while rclpy.ok() and not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=spin_timeout_sec)
    return future.done()


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _angle_diff(a: float, b: float) -> float:
    """Smallest signed difference a-b in [-pi, pi]."""
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def wait_until_pose_reached(
    node,
    namespace: str,
    goal_x: float,
    goal_y: float,
    goal_yaw: float,
    *,
    timeout_sec: float = 180.0,
    odom_timeout_sec: float = 20.0,
    xy_tolerance: float = 0.25,
    yaw_tolerance: float = 0.35,
    spin_timeout_sec: float = 0.1,
) -> bool:
    ns = namespace.strip("/")
    candidate_topics = [
        f"/{ns}/measurement/odom",
        f"/{ns}/odom",
    ]

    state = {"odom": None, "topic": None}

    def _cb(msg: Odometry, *, topic: str) -> None:
        state["odom"] = msg
        state["topic"] = topic

    for topic in candidate_topics:
        node.create_subscription(
            Odometry,
            topic,
            lambda m, t=topic: _cb(m, topic=t),
            10,
        )

    start = time.monotonic()
    while rclpy.ok() and state["odom"] is None and (time.monotonic() - start) < odom_timeout_sec:
        rclpy.spin_once(node, timeout_sec=spin_timeout_sec)

    if state["odom"] is None:
        node.get_logger().error(
            f"[{namespace}] No odometry received after {odom_timeout_sec:.1f}s on {candidate_topics}"
        )
        return False

    node.get_logger().info(
        f"[{namespace}] Waiting for pose reach using odom '{state['topic']}' "
        f"(xy_tol={xy_tolerance:.2f}m, yaw_tol={yaw_tolerance:.2f}rad, timeout={timeout_sec:.1f}s)"
    )

    deadline = time.monotonic() + float(timeout_sec)
    last_log = 0.0
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=spin_timeout_sec)
        odom = state["odom"]
        if odom is None:
            continue

        px = odom.pose.pose.position.x
        py = odom.pose.pose.position.y
        q = odom.pose.pose.orientation
        yaw = _yaw_from_quaternion(q.x, q.y, q.z, q.w)

        dist = math.hypot(float(goal_x) - float(px), float(goal_y) - float(py))
        yaw_err = abs(_angle_diff(float(goal_yaw), float(yaw)))

        if dist <= xy_tolerance and yaw_err <= yaw_tolerance:
            node.get_logger().info(
                f"[{namespace}] Pose reached: dist={dist:.2f}m, yaw_err={yaw_err:.2f}rad"
            )
            return True

        now = time.monotonic()
        if now - last_log >= 1.0:
            last_log = now
            node.get_logger().info(
                f"[{namespace}] Still moving: dist={dist:.2f}m, yaw_err={yaw_err:.2f}rad"
            )

    node.get_logger().error(f"[{namespace}] Timed out waiting to reach pose.")
    return False


def select_position_mux(node, namespace: str, *, timeout_sec: float = 5.0) -> bool:
    """Select the position command input on the force mux for a given vessel namespace."""
    service_name = f"{namespace.rstrip('/')}/force_mux/select"
    client = node.create_client(MuxSelect, service_name)
    if not client.wait_for_service(timeout_sec=timeout_sec):
        node.get_logger().error(
            f"[{namespace}] MuxSelect service '{service_name}' not available after {timeout_sec:.1f}s"
        )
        return False

    req = MuxSelect.Request()
    req.topic = "control/force/command/position"
    fut = client.call_async(req)
    if not _wait_for_future(node, fut, timeout_sec):
        node.get_logger().error(
            f"[{namespace}] Timed out calling mux select '{service_name}'"
        )
        return False

    if fut.result() is None:
        node.get_logger().error(f"[{namespace}] No response from mux select service")
        return False

    node.get_logger().info(
        f"[{namespace}] Force mux selected '{req.topic}'"
    )
    return True


def send_initial_goal(
    node,
    namespace,
    x,
    y,
    yaw,
    *,
    server_timeout_sec: float = 20.0,
    goal_timeout_sec: float = 10.0,
    result_timeout_sec: float = 180.0,
    reach_timeout_sec: float = 180.0,
    xy_tolerance: float = 0.25,
    yaw_tolerance: float = 0.35,
):
    action_name = f"{namespace.rstrip('/')}/navigate_to_pose"
    node.get_logger().info(f"[{namespace}] Waiting for action server '{action_name}'...")
    action_client = ActionClient(node, NavigateToPose, action_name)

    if not action_client.wait_for_server(timeout_sec=server_timeout_sec):
        node.get_logger().error(
            f"[{namespace}] Action server not available after {server_timeout_sec:.1f}s."
        )
        return False

    # Ensure the controller mux is set to accept position commands.
    # Without this, the vessel may ignore position/nav goals.
    if not select_position_mux(node, namespace, timeout_sec=5.0):
        return False

    qx, qy, qz, qw = quaternion_from_yaw(yaw)

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = "world"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = float(x)
    goal.pose.pose.position.y = float(y)
    goal.pose.pose.position.z = 0.0
    goal.pose.pose.orientation.x = qx
    goal.pose.pose.orientation.y = qy
    goal.pose.pose.orientation.z = qz
    goal.pose.pose.orientation.w = qw

    node.get_logger().info(
        f"[{namespace}] Sending initial position: x={x}, y={y}, yaw={yaw:.5f}"
    )

    future_goal = action_client.send_goal_async(goal)
    if not _wait_for_future(node, future_goal, goal_timeout_sec):
        node.get_logger().error(
            f"[{namespace}] Timed out after {goal_timeout_sec:.1f}s waiting for goal response."
        )
        return False
    goal_handle = future_goal.result()

    if not goal_handle or not goal_handle.accepted:
        node.get_logger().error(f"[{namespace}] Goal rejected.")
        return False

    node.get_logger().info(
        f"[{namespace}] Goal accepted. Waiting for result (timeout={result_timeout_sec:.1f}s)..."
    )
    future_result = goal_handle.get_result_async()
    if not _wait_for_future(node, future_result, result_timeout_sec):
        node.get_logger().error(
            f"[{namespace}] Timed out after {result_timeout_sec:.1f}s waiting for result; canceling goal."
        )
        cancel_fut = goal_handle.cancel_goal_async()
        _wait_for_future(node, cancel_fut, 5.0)
        return False
    result = future_result.result()

    if result is None:
        node.get_logger().error(f"[{namespace}] No result received.")
        return False

    node.get_logger().info(f"[{namespace}] Result received: {result.result}")
    return wait_until_pose_reached(
        node,
        namespace,
        x,
        y,
        yaw,
        timeout_sec=reach_timeout_sec,
        xy_tolerance=xy_tolerance,
        yaw_tolerance=yaw_tolerance,
    )


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node("initial_positions_client")

    # Desired initial positions (world frame)
    voyager = {"ns": "/voyager", "x": 5.0, "y": -1.0, "yaw": math.pi}        

    # config #1
    drillship = {"ns": "/drillship", "x": -2.5, "y": 1.5, "yaw": -math.pi / 20}

    # config #3
    # drillship = {"ns": "/drillship", "x": -2.5, "y": -1.0, "yaw": 0.2}

    ok_drillship = send_initial_goal(node, drillship["ns"], drillship["x"], drillship["y"], drillship["yaw"])
    ok_voyager = send_initial_goal(node, voyager["ns"], voyager["x"], voyager["y"], voyager["yaw"])

    if ok_voyager and ok_drillship:
        node.get_logger().info("All initial position commands completed.")
    else:
        node.get_logger().warn("One or more initial position commands failed.")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()