
import dataclasses
import enum
import typing
from rclpy.node import Node
import std_msgs.msg
import nav_msgs.msg
import geometry_msgs.msg
from tf_transformations import euler_from_quaternion


class EncounterType(enum.Enum):
    NONE = 0
    HEAD_ON = 1
    CROSSING = 2


class ExperimentState(enum.Enum):
    INITIALIZING = 1
    RUNNING = 2
    MANEUVERING = 3
    DONE = 4
    FAILED = 5
    CLEANUP = 6


@dataclasses.dataclass
class ExperimentParameters:
    param_pred_horizon: float = None
    param_dt: float = None
    param_time_turning: float = None
    param_time_parallel: float = None
    param_min_turning_angle: float = None
    param_s_dot_max: float = None
    param_s_ddot_max: float = None
    param_d_dot_max: float = None
    param_r_ego: float = None
    param_t_h: float = None
    param_acceptance_radius: float = None


@dataclasses.dataclass
class ExperimentData:
    ego_state: nav_msgs.msg.Odometry = None
    other_state: nav_msgs.msg.Odometry = None
    param_pred_horizon: float = None
    param_dt: float = None
    param_time_turning: float = None
    param_time_parallel: float = None
    param_min_turning_angle: float = None
    param_s_dot_max: float = None
    param_s_ddot_max: float = None
    param_d_dot_max: float = None
    param_r_ego: float = None
    param_t_h: float = None
    param_acceptance_radius: float = None
    robustness_crossing_low: float = None
    robustness_crossing_high: float = None
    robustness_crossing_t_low: float = None
    robustness_crossing_t_high: float = None
    robustness_head_on_low: float = None
    robustness_head_on_high: float = None
    robustness_head_on_t_low: float = None
    robustness_head_on_t_high: float = None
    robustness_crossing_phi: float = None
    robustness_head_on_phi: float = None
    waypoints = None
    encounters: list = None
    experiment_state: ExperimentState = None


class LoggingNode:
    def __init__(self, node: Node, ego_vessel_name: str = "voyager", other_vessel_name: str = "drillship"):

        self.node = node

        node.log_pubs = {}

        node.log_pubs['experiment_state'] = node.create_publisher(
            std_msgs.msg.Int32,
            'log/experiment_state', 10)

        node.log_pubs['ego'] = node.create_publisher(
            nav_msgs.msg.Odometry,
            'log/ego_state', 10)

        node.log_pubs['other'] = node.create_publisher(
            nav_msgs.msg.Odometry,
            'log/other_state', 10)

        node.log_pubs['encounters'] = node.create_publisher(
            std_msgs.msg.Int32MultiArray,
            'log/encounters', 10)

        node.log_pubs['robustness_crossing_low'] = node.create_publisher(
            std_msgs.msg.Float64,
            'log/robustness/crossing/low', 10)
        node.log_pubs['robustness_crossing_high'] = node.create_publisher(
            std_msgs.msg.Float64,
            'log/robustness/crossing/high', 10)
        node.log_pubs['robustness_crossing_t_high'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/robustness/crossing/t_high', 10)
        node.log_pubs['robustness_crossing_t_low'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/robustness/crossing/t_low', 10)

        node.log_pubs['robustness_head_on_low'] = node.create_publisher(
            std_msgs.msg.Float64,
            'log/robustness/head_on/low', 10)
        node.log_pubs['robustness_head_on_high'] = node.create_publisher(
            std_msgs.msg.Float64,
            'log/robustness/head_on/high', 10)
        node.log_pubs['robustness_headon_t_high'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/robustness/head_on/t_high', 10)
        node.log_pubs['robustness_headon_t_low'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/robustness/head_on/t_low', 10)

        node.log_pubs['waypoints'] = node.create_publisher(
            geometry_msgs.msg.Polygon,
            'log/waypoints', 10)

        node.log_pubs['param_pred_horizon'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/pred_horizon', 10)
        node.log_pubs['param_dt'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/dt', 10)
        node.log_pubs['param_time_turning'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/time_turning', 10)
        node.log_pubs['param_time_parallel'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/time_parallel', 10)
        node.log_pubs['param_min_turning_angle'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/min_turning_angle', 10)
        node.log_pubs['param_s_dot_max'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/s_dot_max', 10)
        node.log_pubs['param_s_ddot_max'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/s_ddot_max', 10)
        node.log_pubs['param_d_dot_max'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/d_dot_max', 10)
        node.log_pubs['param_r_ego'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/r_ego', 10)
        node.log_pubs['param_t_h'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/t_h', 10)
        node.log_pubs['param_acceptance_radius'] = node.create_publisher(
            std_msgs.msg.Float32,
            'log/param/acceptance_radius', 10)

    def log(self, data: ExperimentData, state: ExperimentState):

        ego_state = self.pose_from_odom(data.ego_state)
        other_state = self.pose_from_odom(data.other_state)

        self.node.get_logger().info(
            f'Experiment state: {str(state)}, '
            f'State Ego [x: {ego_state[0]}, y: {ego_state[1]}, yaw: {ego_state[2]}], '
            f'State other [x: {other_state[0]}, y: {other_state[1]}, yaw: {other_state[2]}]'
        )

    def log(self, data: ExperimentData):

        if data.ego_state is not None:
            self.node.log_pubs['ego'].publish(data.ego_state)
        if data.other_state is not None:
            self.node.log_pubs['other'].publish(data.other_state)

        if data.param_pred_horizon is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_pred_horizon)
            self.node.log_pubs['param_pred_horizon'].publish(msg)
        if data.param_dt is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_dt)
            self.node.log_pubs['param_dt'].publish(msg)
        if data.param_time_turning is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_time_turning)
            self.node.log_pubs['param_time_turning'].publish(msg)
        if data.param_time_parallel is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_time_parallel)
            self.node.log_pubs['param_time_parallel'].publish(msg)
        if data.param_min_turning_angle is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_min_turning_angle)
            self.node.log_pubs['param_min_turning_angle'].publish(msg)
        if data.param_s_dot_max is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_s_dot_max)
            self.node.log_pubs['param_s_dot_max'].publish(msg)
        if data.param_s_ddot_max is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_s_ddot_max)
            self.node.log_pubs['param_s_ddot_max'].publish(msg)
        if data.param_d_dot_max is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_d_dot_max)
            self.node.log_pubs['param_d_dot_max'].publish(msg)
        if data.param_r_ego is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_r_ego)
            self.node.log_pubs['param_r_ego'].publish(msg)
        if data.param_t_h is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_t_h)
            self.node.log_pubs['param_t_h'].publish(msg)
        if data.robustness_crossing_low is not None:
            msg = std_msgs.msg.Float64()
            msg.data = float(data.robustness_crossing_low)
            self.node.log_pubs['robustness_crossing_low'].publish(msg)
        if data.robustness_crossing_high is not None:
            msg = std_msgs.msg.Float64()
            msg.data = float(data.robustness_crossing_high)
            self.node.log_pubs['robustness_crossing_high'].publish(msg)
        if data.robustness_crossing_t_high is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.robustness_crossing_t_high)
            self.node.log_pubs['robustness_crossing_t_high'].publish(msg)
        if data.robustness_crossing_t_low is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.robustness_crossing_t_low)
            self.node.log_pubs['robustness_crossing_t_low'].publish(msg)

        if data.robustness_head_on_low is not None:
            msg = std_msgs.msg.Float64()
            msg.data = float(data.robustness_head_on_low)
            self.node.log_pubs['robustness_head_on_low'].publish(msg)
        if data.robustness_head_on_high is not None:
            msg = std_msgs.msg.Float64()
            msg.data = float(data.robustness_head_on_high)
            self.node.log_pubs['robustness_head_on_high'].publish(msg)
        if data.robustness_head_on_t_high is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.robustness_head_on_t_high)
            self.node.log_pubs['robustness_headon_t_high'].publish(msg)
        if data.robustness_head_on_t_low is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.robustness_head_on_t_low)
            self.node.log_pubs['robustness_headon_t_low'].publish(msg)

        if data.param_acceptance_radius is not None:
            msg = std_msgs.msg.Float32()
            msg.data = float(data.param_acceptance_radius)
            self.node.log_pubs['param_acceptance_radius'].publish(msg)
        if data.experiment_state is not None:
            msg = std_msgs.msg.Int32()
            msg.data = data.experiment_state.value
            self.node.log_pubs['experiment_state'].publish(msg)

        if data.encounters is not None:
            msg = std_msgs.msg.Int32MultiArray()
            msg.data = [e.value for e in data.encounters]
            self.node.log_pubs['encounters'].publish(msg)

        if data.waypoints is not None:
            polygon = geometry_msgs.msg.Polygon()
            for wp in data.waypoints:
                point = geometry_msgs.msg.Point32()
                point.x = float(wp[0])
                point.y = float(wp[1])
                point.z = 0.0
                polygon.points.append(point)
            self.node.log_pubs['waypoints'].publish(polygon)

    def pose_from_odom(self, odom: nav_msgs.msg.Odometry) -> typing.Tuple[float, float, float]:
        heading = euler_from_quaternion([
            odom.pose.pose.orientation.x,
            odom.pose.pose.orientation.y,
            odom.pose.pose.orientation.z,
            odom.pose.pose.orientation.w
        ])[2]
        return (odom.pose.pose.position.x, odom.pose.pose.position.y, heading)

    def data_to_csv(self, data: ExperimentData) -> str:
        """Convert experiment data to a CSV string.

        The first line contains the header with field names, and the second line
        contains the corresponding values.

        Args:
            data: ExperimentData instance containing the data to convert.

        Returns:
            A string in CSV format with two lines: header and values.
        """
        ego_state = self.pose_from_odom(
            data.ego_state) if data.ego_state else (None, None, None)
        other_state = self.pose_from_odom(
            data.other_state) if data.other_state else (None, None, None)

    def log_ros(self, data: ExperimentData):

        # Skip if required fields are missing
        if (
            data is None
            or data.experiment_state is None
            or data.ego_state is None
            or data.other_state is None
        ):
            return

        # Ensure nested fields are present; otherwise, skip
        try:
            _ = data.experiment_state.name
            _ = data.ego_state.pose.pose.position.x
            _ = data.other_state.pose.pose.position.x
        except Exception:
            return

        self.node.get_logger().info(
            f'Experiment state: {str(data.experiment_state.name)}, '
            f'State Ego [x: {data.ego_state.pose.pose.position.x}, y: {data.ego_state.pose.pose.position.y}], '
            f'State other [x: {data.other_state.pose.pose.position.x}, y: {data.other_state.pose.pose.position.y}], '
            f'Robustness Crossing [min: {data.robustness_crossing_low}, max: {data.robustness_crossing_high}], '
            f'Robustness Head-On [min: {data.robustness_head_on_low}, max: {data.robustness_head_on_high}]',
        )