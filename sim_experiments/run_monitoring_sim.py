import numpy as np
import copy
import time
import enum
from typing import Union

from pacSTL.pacSTL_utils import PACSignalTemporalLogic, SignalTemporalLogic
from pacSTL.trigonometry_utils import normalize_radian, rotation_matrix
from real_world_experiments.nodes.real_world_robustness import *
from reachable_sets.calculate_large_vessel_sets import retrieve_reachable_sets
from pacSTL.predicates import S_DDOT_MAX, T_H, R_EGO
from mock_sim import step_mock_sim

PRED_HORIZON = 5 #in DT
DT_SIM  = 1.0 #in s
DT  = 0.5 #in s
MIN_TURNING_ANGLE = 0.6 #in rad
TIME_TURNING = DT_SIM * 6 #in s
TIME_PARALLEL = DT_SIM * 5 #in s

class DetectionMethod(enum.Enum):
    Undefined = 0
    TCPA = 1 # Pure distance and angle based detection
    STL = 2 # STL based detection
    PAC_STL = 3 # PAC STL based detection

class ConfigType(enum.Enum):
    VD = 0  # Voyager (ego), drill (other)
    VV = 1  # Voyager, voyager
    DD = 2  # Drill, Drill
    DV = 3  # Drill, voyager

class RobustnessControl():
    def __init__(self):

        self.configuration = ConfigType.VD
        self.atomics = AtomicInterval()
        self.t_h = 10.0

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
            self.atomics.TCPA = TCPARobustness(t_c=12.5)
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
            self.atomics.TCPA = TCPARobustness(t_c=12.5)

        self. ellipsoids_Ab_dicts = []
        for i in range(4):
            # TODO: @Hanna : I think this is hardcoded for your setup?
            self.ellipsoids_Ab_dicts.append(retrieve_reachable_sets(
                "/home/hanna/Data/Research/NTNU/scenario_optimization/ellipsoids/reachable_sets_u" + str(
                    i + 1) + ".pkl"))

        self.waypoints = [np.array([-4.0, 1.5])]
        self.initial_waypoints = [np.array([-4.0, 1.5])]
        self.maneuvering = False
        self.use_conjunction = False # True changes STL and pacSTl spec to original version
        self.logging_dict = {}

        # TODO: @Emir these states need to come from ROS - they are assumed to be in tank coordinate systems but I can also transform them here
        # config5 bad N+1, config5 bad N, config1 bad N+5, config1 bad N+1, config1 bad N, config1 good
        self.ros_states = {
                          "ego": {
                              "p_x": 5.0, #3.298215, #3.392848, #3.303781, #3.68166, #3.780902, #3.782771,  #position x
                              "p_y": -1.0, #-0.526200, # -0.554883, #-0.528285, #-0.642666, #-0.670603, # -0.671039,  #position y
                              "v_x": -0.09, #-0.092884, #-0.092671, #-0.092856, #-0.092664, #-0.092821, #-0.092825,# velocity x
                              "v_y": 0.02, #0.027878, #0.028295, #0.027957, #0.026817, #0.025345, #0.025311, # velocity y
                              "psi": 2.85, #2.864184, #2.857034, #2.863589, #2.849976, #2.856610, #2.856706, #yaw
                          },
                            "other": {
                                "p_x": -2.5, #-0.458768, #-0.654005, #0.646216, #-0.094678, #-0.293906, #-0.173291, #position x
                                "p_y": 1.5,  #0.010546, #0.007979, #0.154142, #0.460402, #0.543005, #0.439524,  #position y
                                "v_x": 0.2, #0.190968, #0.188407, #0.185271, #0.181710, #0.182212, #0.164349,  # velocity x
                                "v_y": 0.0, #0.002985, #0.001729, #-0.071664, #-0.077424, #-0.073476, #-0.079450,  # velocity y
                                "psi": -0.4487, #0.007029, #-0.000430,#-0.372358, #-0.369403, #-0.369509, #-0.452873,  #yaw
                                "u":  0.2, #0.190992, #0.188415, #0.198648, #0.197517, #0.196469, #0.182545,    # body fixed velocity u
                            },
                          'time_stamp': 0.0 #global clock?
                        }
        # TODO @ Emir - maybe necessary to spin down function
        self.done = False



    @staticmethod
    def transform_and_pred(state_ego, translation, rotation):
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
        for i in range(1, PRED_HORIZON + 1):
            state_ego_pred[0:2] = state_ego_array[0:2] + \
                distance_advance_ego * DT * i
            pred_states_ego_in_other_frame[i] = copy.deepcopy(state_ego_pred)

        return pred_states_ego_in_other_frame

    @staticmethod
    def get_wp(state_ego):

        heading_1 = state_ego["psi"] - MIN_TURNING_ANGLE
        heading_vec_1 = np.array([np.cos(heading_1), np.sin(heading_1)])
        turning_wp = np.array([state_ego["p_x"], state_ego["p_y"]]) + np.linalg.norm(np.array([state_ego["v_x"], state_ego["v_y"] ])) * heading_vec_1  * TIME_TURNING

        heading_vec_2 = np.array([np.cos(state_ego["psi"]), np.sin(state_ego["psi"])])
        parallel_wp = turning_wp + np.linalg.norm(np.array([state_ego["v_x"], state_ego["v_y"] ])) * heading_vec_2  * TIME_PARALLEL

        return [turning_wp, parallel_wp]

    def get_atomic_intervals(
            self,
            pred_states_ego_in_other_frame,
            ellipsoids_Ab_dict,
            prediction_horizon: int = PRED_HORIZON,
            detection_method: DetectionMethod = DetectionMethod.PAC_STL,
            state_other: Union[None, dict] = None,
    ) -> list[PACSignalTemporalLogic] | list[SignalTemporalLogic]:

        atomic_interval_list = []

        # could be in parallel instead of a loop
        # todo make states dict
        if detection_method == DetectionMethod.PAC_STL or detection_method == DetectionMethod.STL:
            for i in range(1, prediction_horizon + 1):

                if detection_method == DetectionMethod.PAC_STL:
                    method = "compute_robustness"
                    kwargs = {
                        "state_ego_array": (pred_ego := pred_states_ego_in_other_frame[i]),
                        "ellipsoid_A": (ell_A := ellipsoids_Ab_dict[i][0]),
                        "ellipsoid_b": (ell_b := ellipsoids_Ab_dict[i][1]),
                        "center": (center := ellipsoids_Ab_dict[i][2]),
                        "time_step": i
                    }
                elif detection_method == DetectionMethod.STL:
                    method = "evaluate_for_states"
                    kwargs = {
                        "state_ego_array": (pred_ego := pred_states_ego_in_other_frame[i]),
                        "state_other_array": (center := ellipsoids_Ab_dict[i][2]),
                        "time_step": i
                    }

                atomic_interval = AtomicInterval(
                    FrontLeft=getattr(self.atomics.FrontLeft, method)(**kwargs),
                    FrontRight=getattr(self.atomics.FrontRight, method)(**kwargs),
                    OriFrontLeft=getattr(self.atomics.OriFrontLeft, method)(**kwargs),
                    OriFrontRight=getattr(self.atomics.OriFrontRight, method)(**kwargs),
                    RightLeft=getattr(self.atomics.RightLeft, method)(**kwargs),
                    RightRight=getattr(self.atomics.RightRight, method)(**kwargs),
                    OriRightLeft=getattr(self.atomics.OriRightLeft, method)(**kwargs),
                    OriRightRight=getattr(self.atomics.OriRightRight, method)(**kwargs),
                    Coll=getattr(self.atomics.Coll, method)(**kwargs),
                )
                atomic_interval_list.append(atomic_interval)
        elif detection_method == DetectionMethod.TCPA:
            vel_other_tank = np.array([-state_other["v_x"], state_other["v_y"]])
            vel_other_other = rotation_matrix(state_other["psi"] + np.pi, radian=True) @ vel_other_tank
            state_other_in_other = np.array([0.0, 0.0, 0.0, vel_other_other[0], vel_other_other[1], state_other["u"]])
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
            prediction_horizon: int = PRED_HORIZON,
            detection_method: DetectionMethod = DetectionMethod.PAC_STL
    ) -> tuple[PACSignalTemporalLogic, PACSignalTemporalLogic] | tuple[
        SignalTemporalLogic, SignalTemporalLogic]:

        predicates = {}
        predicates['headon'] = {}
        predicates['crossing'] = {}

        # Get type from the first element from any predicate in the first atomic interval (assuming all are the same)
        logic_type = type(atomic_interval_list[0].FrontLeft)

        if detection_method == DetectionMethod.PAC_STL or detection_method == DetectionMethod.STL:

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

        elif detection_method == DetectionMethod.TCPA:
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



    def main(self):

        done = False

        i = 0
        self.logging_dict = {}
        maneuvering = False
        while not done:
            # transform ego states in tank world frame to other (ellipsoid) world frame
            # todo: angle wrapping needs to be checked
            state_other = self.ros_states["other"]
            state_ego = self.ros_states["ego"]
            time_stamp = self.ros_states["time_stamp"]

            # select ellpsoids given nu
            if state_other['u'] < 0.1:
                ellipsoids_Ab_dict = self.ellipsoids_Ab_dicts[0]
            elif state_other['u'] < 0.3:
                ellipsoids_Ab_dict = self.ellipsoids_Ab_dicts[1]
            elif state_other['u'] < 0.5:
                ellipsoids_Ab_dict = self.ellipsoids_Ab_dicts[2]
            else:
                ellipsoids_Ab_dict = self.ellipsoids_Ab_dicts[3]

            # note: angle ego between 0 and 2pi now
            pred_states_ego_in_other_frame = self.transform_and_pred(
                state_ego=state_ego,
                translation=-np.array([-state_other["p_x"], state_other["p_y"]]),
                rotation=state_other["psi"]
                )

            # compute atomic predicate intervals
            method_used = DetectionMethod.TCPA

            atomic_interval_list = self.get_atomic_intervals(
                pred_states_ego_in_other_frame,
                ellipsoids_Ab_dict,
                detection_method=method_used,
                state_other=state_other
            )

            robustness_head, robustness_cross = self.get_ISTL_persistent_encounter(
                atomic_interval_list, PRED_HORIZON, detection_method=method_used
            )
            # compute specification intervals for persistent encounter

            # TODO: I added time steps to be propagated, which are at robustness_cross.t_low / .t_high --> can we log them as well?

            if method_used == DetectionMethod.PAC_STL:
                robustness_crossing_high = robustness_cross.high
                robustness_head_on_high = robustness_head.high

            elif method_used == DetectionMethod.STL or method_used == DetectionMethod.TCPA:
                robustness_crossing_high = robustness_cross.phi
                robustness_head_on_high  = robustness_head.phi


            # waypoint generation in tank cosy directly
            if (robustness_head_on_high > 0 or robustness_crossing_high > 0) and not self.maneuvering:
                waypoints_man = self.get_wp(state_ego)
                waypoints_man.extend([self.initial_waypoints[-1]])
                self.waypoints = waypoints_man
                self.maneuvering = True


            # logging
            # TODO: remove?
            self.logging_dict[time_stamp] = {"step": time_stamp, "ego": copy.deepcopy(state_ego), "other": copy.deepcopy(state_other), "robustness": [robustness_head, robustness_cross]}
            i += 1

            done, waypoints, self.ros_states = step_mock_sim(self.waypoints, self.ros_states)
            self.waypoints = waypoints

        return self.logging_dict


if __name__ == '__main__':
    rob_class = RobustnessControl()
    rob_class.main()