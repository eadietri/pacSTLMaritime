#!/usr/bin/env python3

import dataclasses
import numpy as np
import copy
import time
import os
import pickle
import typing
from typing import Union

import importlib.resources as resources

from pacSTL.pacSTL_utils import (
    PACSignalTemporalLogic,
    SignalTemporalLogic
)
from pacSTL.trigonometry_utils import normalize_radian_pi, rotation_matrix

from real_world_robustness import *

import signal
import rclpy
import rclpy.executors

from rclpy.node import Node
import std_msgs.msg
import geometry_msgs.msg
import nav_msgs.msg
import visualization_msgs.msg
from std_msgs.msg import ColorRGBA
import sensor_msgs.msg
from sensor_msgs.msg import PointCloud2, PointField
import struct
from tf_transformations import euler_from_quaternion
from topic_tools_interfaces.srv import MuxSelect


from cybership_interfaces.action import LOSGuidance
from cybership_controller.guidance.ros_action_client import LOSGuidanceClient

import bisect
import enum

from ros_logger import *
import collision_detection

def get_reachable_sets(file):
    with open(file, 'rb') as f:
        data = pickle.load(f)

    return data


PRED_HORIZON = 5  # in DT
DT_SIM = 1.0  # in s
DT = 0.5  # in s
MIN_TURNING_ANGLE = -0.8  # in rad
TIME_TURNING = DT_SIM * 30  # in s
TIME_PARALLEL = DT_SIM * 20  # in s
ACCEPTANCE_RADIUS = 0.5  # in m
# DRILLSHIP_FORCE = 0.5
# For simulation
# DRILLSHIP_FORCE = 1.0
# DRILLSHIP_FORCE_X_MAX = 1.2
# DRILLSHIP_FORCE_Y_MIN = 0.7

other_force_max = geometry_msgs.msg.Wrench()
other_force_max.force.x = 1.2
other_force_max.force.y = 0.1
other_force_max.torque.z = 0.1

other_force_min = geometry_msgs.msg.Wrench()
other_force_min.force.x = 0.7
other_force_min.force.y = -0.1
other_force_min.torque.z = -0.1


class ConfigType(enum.Enum):
    VD = 0  # Voyager (ego), drill (other)
    VV = 1  # Voyager, voyager
    DD = 2  # Drill, Drill
    DV = 3  # Drill, voyager

class DetectionMethod(enum.Enum):
    undefined = 0
    tcpa = 1 # Pure distance and angle based detection
    stl = 2 # STL based detection
    pacstl = 3 # PAC STL based detection

class RobustnessControl(Node):
    def __init__(
            self,
            ego_vessel_name: str = "ego",
            other_vessel_name: str = "other",
            detection_method: DetectionMethod = DetectionMethod.pacstl,
            use_conjunction: bool = False,
            configuration: ConfigType = ConfigType.VD,
            use_waves: bool = False,
            t_h: float = 10.0,
            t_c: float = 12.5
        ):

        super().__init__('robustness_control_node')

        self.declare_parameter("ego_vessel_name", ego_vessel_name)
        self.declare_parameter("other_vessel_name", other_vessel_name)
        self.declare_parameter("t_h", t_h)
        self.declare_parameter("t_c", t_c)
        self.declare_parameter("configuration", configuration.name)
        self.declare_parameter("detection_method", detection_method.name)
        self.declare_parameter("use_conjunction", use_conjunction)
        self.declare_parameter("use_waves", use_waves)

        self.ego_vessel_name = self.get_parameter("ego_vessel_name").value
        self.other_vessel_name = self.get_parameter("other_vessel_name").value
        self.t_h = self.get_parameter("t_h").value
        self.t_c = self.get_parameter("t_c").value

        self.configuration = ConfigType[self.get_parameter("configuration").value]
        self.detection_method = DetectionMethod[self.get_parameter("detection_method").value]
        self.use_conjunction = self.get_parameter("use_conjunction").value
        self.use_waves = self.get_parameter("use_waves").value

        self.atomics = AtomicInterval()

        self.data = ExperimentData
        self.experiment_state = ExperimentState.INITIALIZING
        self.logger_node = LoggingNode(
            self,
            ego_vessel_name=ego_vessel_name,
            other_vessel_name=other_vessel_name
        )

        self.robustness_fun_dict = {}
        self.ellipsoids_Ab_dicts = []
        self.initialize_robustness_functions()

        self.data.waypoints = [
            np.array([5.0, -1.0]),
            np.array([-4.0, 1.5])
        ]

        self.initial_waypoints = copy.deepcopy(self.data.waypoints)
        self.maneuvering = False

        self.wp_vector = self.data.waypoints[1] - self.data.waypoints[0]
        self.wp_angle = np.arctan2(self.data.waypoints[1][1] - self.data.waypoints[0][1],
                                   self.data.waypoints[1][0] - self.data.waypoints[0][0])

        # TODO: @Emir these states need to come from ROS - they are assumed to be in tank coordinate systems but I can also transform them here
        self.ros_states = {
            "ego": {
                "p_x": None,  # position x
                "p_y": None,  # position y
                "v_x": None,  # velocity x
                "v_y": None,  # velocity y
                "psi": None,  # yaw
                "u": None,    # body fixed velocity u
            },
            "other": {
                "p_x": None,  # position x
                "p_y": None,  # position y
                "v_x": None,  # velocity x
                "v_y": None,  # velocity y
                "psi": None,  # yaw
                "u": None,    # body fixed velocity u
            }
        }
        self.ros_messages = {"ego": None, "other": None}

        self.odom_subs = {}
        self.odom_subs['ego'] = self.create_subscription(
            nav_msgs.msg.Odometry,
            f'/{self.ego_vessel_name}/measurement/odom',
            lambda msg: self.odom_callback(msg, 'ego'),
            10)
        self.odom_subs['other'] = self.create_subscription(
            nav_msgs.msg.Odometry,
            f'/{self.other_vessel_name}/measurement/odom',
            lambda msg: self.odom_callback(msg, 'other'),
            10)

        self.other_force_pub = self.create_publisher(
            geometry_msgs.msg.Wrench,
            f'/{self.other_vessel_name}/control/force/command/manual',
            10
        )

        self.guidance_client = LOSGuidanceClient(
            namespace=f"/{self.ego_vessel_name}")

        # Marker publisher for visualizing the goal in RViz
        self.marker_pub = self.create_publisher(
            visualization_msgs.msg.Marker,
            f'/{self.ego_vessel_name}/goal_marker',
            10
        )

        # PointCloud2 publisher for a single-point point cloud representing the goal
        self.pointcloud_pub = self.create_publisher(
            sensor_msgs.msg.PointCloud2,
            f'/{self.ego_vessel_name}/goal_pointcloud',
            10
        )

        self.experiment_start = False

        self.spin_timer = self.create_timer(1.0, self.experiment_step)

        self.initialize_timer = self.create_timer(
            1.0, self.initialize_experiment)

        self.mean_speed = 0.1

        # Print all mission related parameter here
        self.get_logger().info(
            f"\n################################################################"
            f"\nExperiment initialized with parameters:"
            f"\n ego_vessel_name: {self.ego_vessel_name}"
            f"\n other_vessel_name: {self.other_vessel_name}"
            f"\n time_horizon (t_h): {self.t_h}"
            f"\n t_c (t_c): {12.5}"
            f"\n configuration: {self.configuration.name}"
            f"\n detection_method: {self.detection_method.name}"
            f"\n use_conjunction: {self.use_conjunction}"
            f"\n use_waves: {self.use_waves}"
            f"\n################################################################"
        )

    def get_reachable_set(file_name: str, use_waves: bool) -> str:

        if use_waves:
            p = resources.files('reachable_sets') / 'large_vessel_reachable_sets' / 'waves' / file_name
        else:
            p = resources.files('reachable_sets') / 'large_vessel_reachable_sets' / 'no_waves' / file_name

        with open(p, 'rb') as f:
            data = pickle.load(f)

        return data

    @staticmethod
    def sample_experiment_force():

        f = geometry_msgs.msg.Wrench()

        f.force.x = np.random.uniform(
            other_force_max.force.x, other_force_min.force.x)
        f.force.y = np.random.uniform(
            other_force_max.force.y, other_force_min.force.y)
        f.torque.z = np.random.uniform(
            other_force_max.torque.z, other_force_min.torque.z)
        return f

    def initialize_robustness_functions(self):
        if self.configuration == ConfigType.VD or self.configuration == ConfigType.VV:
            self.atomics.FrontLeft = InFrontLeftRobustness()
            self.atomics.FrontRight = InFrontRightRobustness()
            self.atomics.OriFrontLeft = InOrientationFrontLeftRobustness()
            self.atomics.OriFrontRight = InOrientationFrontRightRobustness()
            self.atomics.RightLeft = InRightLeftRobustness()
            self.atomics.RightRight = InRightRightRobustness()
            self.atomics.OriRightLeft = InOrientationRightLeftRobustness()
            self.atomics.OriRightRight = InOrientationRightRightRobustness()
            self.atomics.Coll = TimeHorizonRobustness(a_max_ego=S_DDOT_MAX, t_h=self.t_h, r_ego=R_EGO)
            self.atomics.TCPA = TCPARobustness(t_c=12.5) #Increase if necessary
        else:
            self.atomics.FrontLeft = InFrontLeftRobustness(scaling=S_DOT_MAX_DRILL)
            self.atomics.FrontRight = InFrontRightRobustness(scaling=S_DOT_MAX_DRILL)
            self.atomics.OriFrontLeft = InOrientationFrontLeftRobustness(scaling=D_DOT_MAX_DRILL)
            self.atomics.OriFrontRight = InOrientationFrontRightRobustness(scaling=D_DOT_MAX_DRILL)
            self.atomics.RightLeft = InRightLeftRobustness(scaling=S_DOT_MAX_DRILL)
            self.atomics.RightRight = InRightRightRobustness(scaling=S_DOT_MAX_DRILL)
            self.atomics.OriRightLeft = InOrientationRightLeftRobustness(scaling=D_DOT_MAX_DRILL)
            self.atomics.OriRightRight = InOrientationRightRightRobustness(scaling=D_DOT_MAX_DRILL)
            self.atomics.Coll = TimeHorizonRobustness(a_max_ego=S_DDOT_MAX_DRILL, t_h=self.t_h, r_ego=R_EGO_DRILL)
            self.atomics.TCPA = TCPARobustness(t_c=12.5) #Increase if necessary



        self. ellipsoids_Ab_dicts = []
        if self.configuration == ConfigType.VD or self.configuration == ConfigType.DD:
            for i in range(4):
                wave_string = ""
                if self.use_waves:
                    wave_string = "waves_"

                self.ellipsoids_Ab_dicts.append(
                    RobustnessControl.get_reachable_set(
                        f"reachable_sets_{wave_string}u{str(i+1)}.pkl", self.use_waves
                    )
                )
        else:
            print("VOYAGER VOYAGER!!!!")
            for i in range(4):
                self.ellipsoids_Ab_dicts.append(
                    RobustnessControl.get_reachable_set(
                        f"voyager_reachable_set_u{str(i+1)}.pkl", self.use_waves
                    )
                )

    def odom_callback(self, msg: nav_msgs.msg.Odometry, key):
        self.ros_messages[key] = msg

        # Extract position and orientation from the Odometry message
        self.ros_states[key]['p_x'] = msg.pose.pose.position.x
        self.ros_states[key]['p_y'] = msg.pose.pose.position.y
        self.ros_states[key]['u'] = msg.twist.twist.linear.x
        (_, _, yaw) = euler_from_quaternion([
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w
        ])

        R = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
        x_dot = R @ np.array([[msg.twist.twist.linear.x],
                             [msg.twist.twist.linear.y]])
        self.ros_states[key]['v_x'] = x_dot[0, 0]
        self.ros_states[key]['v_y'] = x_dot[1, 0]
        self.ros_states[key]['psi'] = yaw
        # If the 'other' vehicle, we might want to set 'u' based on velocity magnitude
        self.ros_states[key]['u'] = np.sqrt(
            msg.twist.twist.linear.x**2 + msg.twist.twist.linear.y**2)

    @staticmethod
    def transform_and_pred(state_ego: dict, translation, rotation, prediction_horizon=PRED_HORIZON):
        pred_states_ego_in_other_frame = {}

        # transform current ego state to flipped cosy and other vessel as origin
        pos_ego_tank = np.array([-state_ego["p_x"], state_ego["p_y"]])
        vel_ego_tank = np.array([-state_ego["v_x"], state_ego["v_y"]])
        pos_ego_other = rotation_matrix(rotation + np.pi, radian=True) @ (pos_ego_tank + translation)
        vel_ego_other = rotation_matrix(rotation + np.pi, radian=True) @ vel_ego_tank
        head = -state_ego["psi"] + rotation
        abs_vel = np.linalg.norm(
            np.array([state_ego["v_x"], state_ego["v_y"]]))

        state_ego_array = np.array(
            [pos_ego_other[0], pos_ego_other[1], head,
                vel_ego_other[0], vel_ego_other[1], abs_vel]
        )
        pred_states_ego_in_other_frame[0] = state_ego_array

        # prediction
        heading_vec = np.array([np.cos(state_ego_array[2]), np.sin(state_ego_array[2])])
        distance_advance_ego = heading_vec * state_ego_array[5]

        state_ego_pred = copy.deepcopy(state_ego_array)
        for i in range(1, prediction_horizon + 1):
            state_ego_pred[0:2] = state_ego_array[0:2] + \
                distance_advance_ego * DT * i
            pred_states_ego_in_other_frame[i] = copy.deepcopy(state_ego_pred)

        return pred_states_ego_in_other_frame

    def mux_call(self, namespace: str, topic: str):
        """Activate/select a topic on the force multiplexer without blocking.

        This method sends the service request asynchronously and returns
        immediately. The result is handled via a done-callback for logging.

        Args:
            namespace: Robot namespace (e.g., "voyager").
            topic: Topic name to select on the mux (relative to the namespace).

        Returns:
            The future returned by `call_async`, or None if the service is
            currently unavailable.
        """
        ns = namespace.strip("/") if namespace else ""
        service_name = f"/{ns}/force_mux/select" if ns else "force_mux/select"
        client = self.create_client(MuxSelect, service_name)
        if not client.wait_for_service(timeout_sec=0.0):
            self.get_logger().warn(f"MuxSelect service not available right now: {service_name}")
            return None
        req = MuxSelect.Request()
        req.topic = topic
        self.get_logger().info(
            f"Selecting mux topic '{topic}' via {service_name} (async)")
        future = client.call_async(req)

        def _on_done(fut):
            try:
                res = fut.result()
                if res is None:
                    self.get_logger().error(f"MuxSelect call returned no result for '{topic}'")
                else:
                    success = getattr(res, "success", True)
                    level = self.get_logger().info if success else self.get_logger().error
                    level(f"MuxSelect completed for topic '{topic}' (success={success})")
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"MuxSelect call failed for '{topic}': {e}")

        future.add_done_callback(_on_done)
        return future

    def get_wp(self, state_ego):

        initial_wp = np.array([state_ego["p_x"], state_ego["p_y"]])
        heading_1 = self.wp_angle - MIN_TURNING_ANGLE
        # heading_1 = state_ego["psi"] - MIN_TURNING_ANGLE
        heading_vec_1 = np.array([np.cos(heading_1), np.sin(heading_1)])

        # turning_wp = np.array([state_ego["p_x"], state_ego["p_y"]]) + np.linalg.norm(
        # np.array([state_ego["v_x"], state_ego["v_y"]])) * heading_vec_1 * TIME_TURNING
        turning_wp = np.array([state_ego["p_x"], state_ego["p_y"]]) + \
            self.mean_speed * heading_vec_1 * TIME_TURNING

        # heading_vec_2 = np.array(
        #     [np.cos(state_ego["psi"]), np.sin(state_ego["psi"])])
        heading_vec_2 = np.array(
            np.cos(self.wp_angle), np.sin(self.wp_angle)
        )

        self.get_logger().info(
            f"Initial WP: {initial_wp}"
            f", Turning WP: {turning_wp}"
            f", Heading vec 2: {heading_vec_2}"
            f", wp_angle: {self.wp_angle}"
            f", heading vector 1 {heading_vec_1}"
            f", heading vector 2 {heading_vec_2}"
        )

        heading_vector2 = self.wp_vector / np.linalg.norm(self.wp_vector)

        # parallel_wp = turning_wp + \
        # np.linalg.norm(
        # np.array([state_ego["v_x"], state_ego["v_y"]])) * heading_vec_2 * TIME_PARALLEL
        parallel_wp = turning_wp + self.mean_speed * heading_vector2 * TIME_PARALLEL

        return [initial_wp, turning_wp, parallel_wp]

    def get_atomic_intervals(
            self,
            pred_states_ego_in_other_frame,
            ellipsoids_Ab_dict,
            prediction_horizon: int = PRED_HORIZON,
            detection_method: DetectionMethod = DetectionMethod.pacstl,
            state_other: Union[None, dict] = None,
        ) -> list[PACSignalTemporalLogic] | list[SignalTemporalLogic]:

        atomic_interval_list = []

        # could be in parallel instead of a loop
        # todo make states dict
        if detection_method == DetectionMethod.pacstl or detection_method == DetectionMethod.stl:
            for i in range(1, prediction_horizon + 1):

                if detection_method == DetectionMethod.pacstl:
                    method = "compute_robustness"
                    kwargs = {
                        "state_ego_array": (pred_ego:= pred_states_ego_in_other_frame[i]),
                        "ellipsoid_A": (ell_A := ellipsoids_Ab_dict[i][0]),
                        "ellipsoid_b": (ell_b := ellipsoids_Ab_dict[i][1]),
                        "center": (center:=ellipsoids_Ab_dict[i][2]),
                        "time_step": i
                    }
                else: # detection_method == DetectionMethod.stl or DetectionMethod.tcpa:
                    method = "evaluate_for_states"
                    kwargs = {
                        "state_ego_array": (pred_ego:= pred_states_ego_in_other_frame[i]),
                        "state_other_array": (center:=ellipsoids_Ab_dict[i][2]),
                        "time_step": i
                    }

                atomic_interval = AtomicInterval(
                    FrontLeft = getattr(self.atomics.FrontLeft, method)(**kwargs),
                    FrontRight = getattr(self.atomics.FrontRight, method)(**kwargs),
                    OriFrontLeft = getattr(self.atomics.OriFrontLeft, method)(**kwargs),
                    OriFrontRight = getattr(self.atomics.OriFrontRight, method)(**kwargs),
                    RightLeft = getattr(self.atomics.RightLeft, method)(**kwargs),
                    RightRight = getattr(self.atomics.RightRight, method)(**kwargs),
                    OriRightLeft = getattr(self.atomics.OriRightLeft, method)(**kwargs),
                    OriRightRight = getattr(self.atomics.OriRightRight, method)(**kwargs),
                    Coll = getattr(self.atomics.Coll, method)(**kwargs),
                )
                atomic_interval_list.append(atomic_interval)
        elif detection_method == DetectionMethod.tcpa:
            vel_other_tank = np.array([-state_other["v_x"], state_other["v_y"]])
            vel_other_other = rotation_matrix(state_other["psi"] +np.pi, radian=True) @ vel_other_tank
            state_other_in_other= np.array([0.0, 0.0, 0.0, vel_other_other[0], vel_other_other[1], state_other["u"]])
            method = "evaluate_for_states"
            kwargs = {
                "state_ego_array": (pred_ego := pred_states_ego_in_other_frame[0]),
                "state_other_array": (center := state_other_in_other),
                "time_step": 0
            }
            atomic_interval = AtomicInterval(
                FrontLeft=getattr(self.atomics.FrontLeft, method)(**kwargs),
                FrontRight=getattr(self.atomics.FrontRight, method)(**kwargs),
                RightLeft=getattr(self.atomics.RightLeft, method)(**kwargs),
                RightRight=getattr(self.atomics.RightRight, method)(**kwargs),
                TCPA=getattr(self.atomics.TCPA, method)(**kwargs),
            )
            atomic_interval_list.append(atomic_interval)

        else:
            raise Exception("Unknown detection method")

        return atomic_interval_list

    def get_ISTL_persistent_encounter(
            self,
            atomic_interval_list: list[AtomicInterval],
            detection_method: DetectionMethod = DetectionMethod.pacstl,
        ) -> tuple[PACSignalTemporalLogic, PACSignalTemporalLogic] | tuple[SignalTemporalLogic, SignalTemporalLogic]:

        predicates = {}
        predicates['headon'] = {}
        predicates['crossing'] = {}

        # Get type from the first element from any predicate in the first atomic interval (assuming all are the same)
        logic_type = type(atomic_interval_list[0].FrontLeft)

        # logic_type = type(atomic_interval_list[0].FrontLeft)
        if detection_method == DetectionMethod.pacstl or detection_method == DetectionMethod.stl:

            for timestep, atomic_interval in enumerate(atomic_interval_list):

                predicates['headon'][timestep+1] = logic_type.conjunction(
                    {
                        0: atomic_interval.FrontLeft,
                        1: atomic_interval.FrontRight,
                        2: atomic_interval.OriFrontLeft,
                        3: atomic_interval.OriFrontRight,
                        4: atomic_interval.Coll
                    }
                )
                predicates['crossing'][timestep+1] = logic_type.conjunction(
                    {
                        0: atomic_interval.RightLeft,
                        1: atomic_interval.RightRight,
                        2: atomic_interval.OriRightLeft,
                        3: atomic_interval.OriRightRight,
                        4: atomic_interval.Coll
                    }
                )

            # temporal operation evaluation

            if self.use_conjunction:
                headon_persistent_encounter = logic_type.conjunction({
                    0: predicates['headon'][1].negation(),
                    1: logic_type.globally(predicates['headon'], [2, 3, 4, 5])
                })
                crossing_persistent_encounter = logic_type.conjunction({
                    0: predicates['crossing'][1].negation(),
                    1: logic_type.globally(predicates['crossing'], [2, 3, 4, 5])
                })
            else:
                headon_persistent_encounter = logic_type.globally(predicates['headon'], [1, 2, 3, 4, 5])
                crossing_persistent_encounter = logic_type.globally(predicates['crossing'], [1, 2, 3, 4, 5])

        elif detection_method == DetectionMethod.tcpa:
            # boolean evaluation for current state
            atomic_interval = atomic_interval_list[0]
            headon_persistent_encounter = logic_type.conjunction(
                {
                    0: atomic_interval.FrontLeft,
                    1: atomic_interval.FrontRight,
                    2: atomic_interval.TCPA
                }
            )
            crossing_persistent_encounter = logic_type.conjunction(
                {
                    0: atomic_interval.RightLeft,
                    1: atomic_interval.RightRight,
                    2: atomic_interval.TCPA
                }
            )
        else:
            raise Exception("Unknown detection method")

        return headon_persistent_encounter, crossing_persistent_encounter

    def initialize_experiment(self):

        # publish a one-point PointCloud2 for the initial goal
        try:
            fw = self.data.waypoints[-1]
            self.publish_goal_pointcloud(fw[0], fw[1])
        except Exception:
            pass

        # Set the experiment state to INITIALIZING
        self.experiment_state = ExperimentState.INITIALIZING
        self.get_logger().info('Initializing experiment...')

        state_other = self.ros_states["other"]
        state_ego = self.ros_states["ego"]
        if None in state_other.values() or None in state_ego.values():
            self.get_logger().info('Waiting for both odometry messages...')
            return

        f1 = self.mux_call(namespace=self.other_vessel_name, topic="control/force/command/manual")
        f2 = self.mux_call(namespace=self.ego_vessel_name, topic="control/force/command/los")

        if f1 is None or f2 is None:
            # Try again on next timer tick; don't block here
            self.get_logger().warn("Mux services not ready yet; retrying initialization...")
            return

        def _both_done(_):
            if f1.done() and f2.done():
                self.get_logger().info("Initialization complete after mux selections.")
                self.experiment_state = ExperimentState.RUNNING
                self.initialize_timer.cancel()

        f1.add_done_callback(_both_done)
        f2.add_done_callback(_both_done)

    def log_once(self):
        self.data.param_pred_horizon = PRED_HORIZON
        self.data.param_dt = DT
        self.data.param_time_turning = TIME_TURNING
        self.data.param_time_parallel = TIME_PARALLEL
        self.data.param_min_turning_angle = MIN_TURNING_ANGLE
        self.data.param_s_dot_max = S_DDOT_MAX
        self.data.param_s_ddot_max = S_DDOT_MAX
        self.data.param_d_dot_max = S_DDOT_MAX
        self.data.param_r_ego = R_EGO
        self.data.param_t_h = self.t_h
        self.data.param_acceptance_radius = ACCEPTANCE_RADIUS
        self.data.ego_state = self.ros_messages['ego']
        self.data.other_state = self.ros_messages['other']
        self.data.experiment_state = self.experiment_state

        self.logger_node.log(self.data)
        self.logger_node.log_ros(self.data)

    def experiment_step(self):
        self.log_once()

        if self.experiment_state == ExperimentState.FAILED:
            # TODO: cancel experiment step timer
            return

        elif not (self.experiment_state == ExperimentState.RUNNING or self.experiment_state == ExperimentState.MANEUVERING):
            return

        state_other = self.ros_states["other"]
        state_ego = self.ros_states["ego"]

        # print ego and other state for debugging
        self.get_logger().info(
            f"Ego state: p_x={state_ego['p_x']:.6f}, p_y={state_ego['p_y']:.6f}, v_x={state_ego['v_x']:.6f}, v_y={state_ego['v_y']:.6f}, psi={state_ego['psi']:.6f}, u={state_ego['u']:.6f}"
        )
        self.get_logger().info(
            f"Other state: p_x={state_other['p_x']:.6f}, p_y={state_other['p_y']:.6f}, v_x={state_other['v_x']:.6f}, v_y={state_other['v_y']:.6f}, psi={state_other['psi']:.6f}, u={state_other['u']:.6f}"
        )

        self.done = np.linalg.norm(
            (np.array([state_ego["p_x"], state_ego["p_y"]]) -
             self.initial_waypoints[-1])
        ) < ACCEPTANCE_RADIUS

        if self.done:
            self.experiment_state = ExperimentState.DONE
            self.get_logger().info('Experiment done.')
            self.cleanup_experiment()
            self.spin_timer.cancel()
            return

        conf_str = str(ConfigType(self.configuration.value).name)

        check_collision = collision_detection.CollisionDetection.vessel_collision(
            vessel1_type=collision_detection.VesselFootprint[conf_str[0]],
            vessel1_odom=self.ros_messages['ego'],
            vessel2_type=collision_detection.VesselFootprint[conf_str[1]],
            vessel2_odom=self.ros_messages['other']
        )
        if check_collision:
            self.get_logger().error('Collision detected!')
            self.experiment_state = ExperimentState.FAILED
            self.cleanup_experiment()
            self.spin_timer.cancel()
            self.log_once()
            return

        # other_force = geometry_msgs.msg.Wrench()
        # other_force.force.x = DRILLSHIP_FORCE

        other_force = self.sample_experiment_force()

        # if self.ros_messages['other'].pose.pose.position.y < -1.7:
        #     other_force.force.x = 0.0
        # if self.ros_messages['other'].pose.pose.position.x > 5.0:
        #     other_force.force.x = 0.0

        self.other_force_pub.publish(other_force)

        # select ellpsoids given nu
        thresholds = [0.1, 0.3, 0.5]
        u = state_other['u']
        index = bisect.bisect(thresholds, u)
        ellipsoids_Ab_dict = self.ellipsoids_Ab_dicts[index]

        # note: angle ego between -pi and pi now
        # pred_states_ego_in_other_frame = self.transform_and_pred(
        #     state_ego=state_ego,
        #     translation=-np.array([state_other["p_x"], state_other["p_y"]]),
        #     rotation=-state_other["psi"]
        # )
        pred_states_ego_in_other_frame = self.transform_and_pred(
            state_ego=state_ego,
            translation=-np.array([-state_other["p_x"], state_other["p_y"]]),
            rotation=state_other["psi"]
        )

        atomic_interval_list = self.get_atomic_intervals(
            pred_states_ego_in_other_frame,
            ellipsoids_Ab_dict,
            detection_method=self.detection_method,
            state_other= state_other
        )

        robustness_head, robustness_cross = self.get_ISTL_persistent_encounter(
            atomic_interval_list, detection_method=self.detection_method,
        )
        # compute specification intervals for persistent encounter

        # TODO: I added time steps to be propagated, which are at robustness_cross.t_low / .t_high --> can we log them as well?

        if self.detection_method == DetectionMethod.pacstl:
            self.data.robustness_crossing_low = robustness_cross.low
            self.data.robustness_crossing_high = robustness_cross.high
            self.data.robustness_crossing_t_low = robustness_cross.t_low
            self.data.robustness_crossing_t_high = robustness_cross.t_high

            self.data.robustness_head_on_low = robustness_head.low
            self.data.robustness_head_on_high = robustness_head.high
            self.data.robustness_head_on_t_low = robustness_head.t_low
            self.data.robustness_head_on_t_high = robustness_head.t_high

        else: # self.detection_method == DetectionMethod.stl or self.detection_method == DetectionMethod.tcpa:
            self.data.robustness_crossing_high = self.data.robustness_crossing_low = robustness_cross.phi
            self.data.robustness_head_on_high = self.data.robustness_head_on_low = robustness_head.phi

        self.data.encounters = []
        self.data.encounters = []

        # COMMENT this line in and next out if optimistic monitoring:
        # if self.data.robustness_crossing_low > 0:
        if self.data.robustness_crossing_high > 0:
            self.data.encounters.append(EncounterType.CROSSING)

        # COMMENT this line in and next out if optimistic monitoring:
        # if self.data.robustness_head_on_low > 0:
        if self.data.robustness_head_on_high > 0:
            self.data.encounters.append(EncounterType.HEAD_ON)


        # waypoint generation in tank cosy directly
        # COMMENT this line in and next out if optimistic monitoring:
        # if (self.data.robustness_head_on_low > 0 or self.data.robustness_crossing_low > 0) and not self.maneuvering:
        if (self.data.robustness_head_on_high > 0 or self.data.robustness_crossing_high > 0) and not self.maneuvering:
            waypoints_man = self.get_wp(state_ego)
            waypoints_man.extend([self.initial_waypoints[-1]])
            self.data.waypoints = waypoints_man
            self.maneuvering = True
            self.experiment_state = ExperimentState.MANEUVERING

        self.guidance_client.send_goal(self.data.waypoints)



        # Publish a one-point PointCloud2 at the final waypoint for RViz/visualizers
        try:
            final_wp = self.data.waypoints[-1]
            if final_wp is not None:
                self.publish_goal_pointcloud(final_wp[0], final_wp[1])
        except Exception:
            # don't let visualization errors affect experiment execution
            pass

        self.log_once()
        self.spin_timer.reset()

    def cleanup_experiment(self):
        if self.experiment_state != ExperimentState.FAILED:
            self.experiment_state = ExperimentState.CLEANUP

        self.log_once()

        self.get_logger().info('Cleaning up experiment...')
        self.mux_call(namespace=self.other_vessel_name,
                      topic="control/force/command/position")
        self.mux_call(namespace=self.ego_vessel_name,
                      topic="control/force/command/position")

        self.other_force_pub.publish(geometry_msgs.msg.Wrench())

        self.get_logger().info('Experiment cleaned up.')

        if self.experiment_state != ExperimentState.FAILED:
            self.experiment_state = ExperimentState.DONE

        self.log_once()

    def publish_goal_marker(self, x: float, y: float, z: float = 0.0):
        """Publish a green sphere Marker at the specified (x,y,z).

        Frame is assumed to be 'map' (world). If your TF frame is different,
        change the header.frame_id accordingly.
        """
        marker = visualization_msgs.msg.Marker()
        marker.header.frame_id = 'world'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'goal'
        marker.id = 0
        marker.type = visualization_msgs.msg.Marker.POINTS
        marker.action = visualization_msgs.msg.Marker.ADD
        # marker.pose.position.x = float(x)
        # marker.pose.position.y = float(y)
        # marker.pose.position.z = float(z)
        # marker.pose.orientation.x = 0.0
        # marker.pose.orientation.y = 0.0
        # marker.pose.orientation.z = 0.0
        # marker.pose.orientation.w = 1.0
        # size of the sphere
        marker.scale.x = 0.7
        marker.scale.y = 0.7
        marker.scale.z = 0.7
        # green color, fully opaque
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        marker.points = []
        point = geometry_msgs.msg.Point()
        point.x = float(x)
        point.y = float(y)
        point.z = float(z)
        marker.points.append(point)

        colors = []
        color = ColorRGBA()
        color.r = 0.0
        color.g = 1.0
        color.b = 0.0
        color.a = 1.0
        colors.append(color)
        marker.colors = colors

        # Lifetime 0 means forever
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0

        self.marker_pub.publish(marker)

    def publish_goal_pointcloud(self, x: float, y: float, z: float = 0.0):
        """Publish a sensor_msgs/PointCloud2 with a single (x,y,z) point.

        Frame is assumed to be 'world'. Adjust header.frame_id if needed.
        """
        pc2 = PointCloud2()
        pc2.header.frame_id = 'world'
        pc2.header.stamp = self.get_clock().now().to_msg()
        pc2.height = 1
        pc2.width = 1

        # Define fields x,y,z each float32
        pc2.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        pc2.is_bigendian = False
        pc2.point_step = 12  # 3 * 4bytes
        pc2.row_step = pc2.point_step * pc2.width
        pc2.is_dense = True

        # Pack the single point as float32s
        pc2.data = struct.pack('<fff', float(x), float(y), float(z))

        self.pointcloud_pub.publish(pc2)

    def cancel_experiment(self):
        if self.experiment_state != ExperimentState.DONE:
            self.experiment_state = ExperimentState.FAILED

        self.get_logger().info('Cancelling experiment...')

        self.get_logger().info('Experiment cancelled.')
        self.log_once()


def main(args=None):
    rclpy.init(args=args)

    executor = rclpy.executors.MultiThreadedExecutor()
    node = RobustnessControl()
    try:
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard interrupt, shutting down.\n')
        node.cancel_experiment()
        pass
    finally:
        node.cleanup_experiment()
        node.destroy_node()
        rclpy.shutdown()
        executor.shutdown()


if __name__ == '__main__':
    main()