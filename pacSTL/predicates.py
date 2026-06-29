import math
import logging
from abc import ABC

import numpy as np

from pacSTL.trigonometry_utils import rotation_matrix, normalize_degree, degree_to_radian, normalize_radian_pi


S_DOT_MAX = 0.4 #v_max
S_DDOT_MAX = 0.15 #a_max
D_DOT_MAX = 0.8 #yaw_dot_max
S_DOT_MAX_DRILL = 0.4 #v_max #TODO decide if we want to keep the values the same for drillship vessel??
S_DDOT_MAX_DRILL = 0.15 #a_max #TODO decide if we want to keep the values the same for drillship vessel??
D_DOT_MAX_DRILL = 0.8 #yaw_dot_max #TODO decide if we want to keep the values the same for drillship vessel??
T_H = 20.0 #in s
R_EGO = 1.0 #in m
R_EGO_DRILL = 2.6 #in m


class Predicate(ABC):
    """
    Generic predicate class.
    """


class AtomicPredicate(Predicate):
    """
    Atomic predicate class.
    """

    def __init__(
        self,
        factor: float = 1,
        relative_to_ego: bool = True,
        semantic_type: str = "",
    ):
        super().__init__()

        """
        ID format:
        i: input semantic type
        o: output semantic type
        p: decimal point
        m: minus sign
        """

        self.factor = factor

        self.semantic_type = semantic_type
        self.relative_to_ego = relative_to_ego

    def _evaluate(self, *args, **kwargs):
        raise NotImplementedError

    def evaluate_fn(self, *args, **kwargs):
        return self._evaluate(*args, **kwargs)


class InPositionHalfspace(AtomicPredicate):

    def __init__(
        self,
        degree: float,
        relative_to_ego: bool = True,
        semantic_type: str = "",
        reverse_side: bool = False,
        scaling: float = S_DOT_MAX,
    ):
        super().__init__(
             scaling, relative_to_ego, semantic_type
        )
        self.rotation_matrix = rotation_matrix(90 + degree)
        self.relative_to_ego = relative_to_ego
        if reverse_side:
            self.reverse_side_factor = -1
        else:
            self.reverse_side_factor = 1

    def _evaluate(
        self,
        state_ego: np.ndarray,
        state_other: np.ndarray,
    ) -> float:

        A, b = self.provide_halfspace(state_ego)

        return A @ state_other - b

    def _provide_halfspace(
        self,
        state_ego: np.ndarray,
    ) -> tuple:

        assert self.relative_to_ego # non-relative version no implemented
        cos_sin_ego = np.array([np.cos(state_ego[2]), np.sin(state_ego[2])])

        A = self.reverse_side_factor * ((self.rotation_matrix @ cos_sin_ego.T) / self.factor)
        b = self.reverse_side_factor *  ((self.rotation_matrix @ cos_sin_ego.T)  / self.factor) @ (state_ego[:2])

        A_full = np.zeros(6)
        A_full[:2] = A

        return (A_full, b)

    def provide_halfspace(self, state_ego: np.ndarray):
        return self._provide_halfspace(state_ego)


class InFrontLeftHalfspace(InPositionHalfspace):

    def __init__(
        self,
        degree: float = 10,
        relative_to_ego: bool = True,
        semantic_type: str = "",
        reverse_side: bool = True,
        scaling: float = S_DOT_MAX,
    ):
        degree = normalize_degree(degree)
        super().__init__(
            degree, relative_to_ego, semantic_type, reverse_side, scaling
        )

class InFrontRightHalfspace(InPositionHalfspace):

    def __init__(
        self,
        degree: float = -10,
        relative_to_ego: bool = True,
        semantic_type: str = "",
        reverse_side: bool = False,
        scaling: float = S_DOT_MAX,
    ):
        degree = normalize_degree(degree)
        super().__init__(
                degree, relative_to_ego, semantic_type, reverse_side, scaling
        )

class InRightLeftHalfspace(InPositionHalfspace):

    def __init__(
            self,
            degree: float = -10,
            relative_to_ego: bool = True,
            semantic_type: str = "",
            reverse_side: bool = True,
            scaling: float = S_DOT_MAX,
    ):
        degree = normalize_degree(degree)
        super().__init__(
            degree, relative_to_ego, semantic_type, reverse_side, scaling
        )

class InRightRightHalfspace(InPositionHalfspace):

    def __init__(
            self,
            degree: float = -112.5,
            relative_to_ego: bool = True,
            semantic_type: str = "",
            reverse_side: bool = False,
            scaling: float = S_DOT_MAX,
    ):
        degree = normalize_degree(degree)
        super().__init__(
            degree, relative_to_ego, semantic_type, reverse_side, scaling
        )


class InOrientationHalfspace(AtomicPredicate):

    def __init__(
        self,
        degree: float,
        signs: np.ndarray,
        relative_to_ego: bool = True,
        semantic_type: str = "",
        scaling: float = D_DOT_MAX,
    ):
        super().__init__(
             scaling, relative_to_ego, semantic_type
        )
        self.rotation_matrix = rotation_matrix(90 + degree)
        self.relative_to_ego = relative_to_ego
        self.degree = degree
        self.rad = degree_to_radian(self.degree)
        self.signs = signs

    def _evaluate(
        self,
        state_ego: np.ndarray,
        state_other: np.ndarray,
    ) -> float:

        threshold = normalize_radian_pi(state_ego[2] + self.rad)
        sign, value, _ = self.check_interval_bound(threshold, normalize_radian_pi(state_other[2]))
        return (sign * value) / self.factor


    def _provide_interval(
        self,
        state_ego: np.ndarray,
        orientation_interval: np.ndarray,
    ) -> tuple:

        #find threshold rad
        threshold = normalize_radian_pi(state_ego[2] + self.rad)

        lower_temp = self.check_interval_bound(threshold, orientation_interval[0])
        upper_temp = self.check_interval_bound(threshold, orientation_interval[1])

        # check if one of them got clipped and not the other since then true min /max is pi/2
        if lower_temp[0] == upper_temp[0] and ((lower_temp[2] and not upper_temp[2]) or (not lower_temp[2] and upper_temp[2])):
            if lower_temp[0] == 1:
                upper = np.pi /2
                lower = min(lower_temp[0] * lower_temp[1], upper_temp[0] * upper_temp[1])
            else:
                lower = -np.pi /2
                upper = max(lower_temp[0] * lower_temp[1], upper_temp[0] * upper_temp[1])
        #Otherwise find lower and upper bounds
        else:
            upper = max(lower_temp[0] * lower_temp[1], upper_temp[0] * upper_temp[1])
            lower = min(lower_temp[0] * lower_temp[1], upper_temp[0] * upper_temp[1])

        return lower / self.factor, upper /self.factor

    def check_interval_bound(self, threshold, bound):

        clipped = False
        # rotation into threshold being at 0 orientation
        diff = normalize_radian_pi(bound - threshold)

        # find outside of orientation halfspace
        if normalize_radian_pi(diff) < 0:
            sign = self.signs[0]
        else:
            sign = self.signs[1]

        # if diff larger than pi/2 then angle complement is of interest
        if np.abs(diff) > np.pi/2:
            clipped = True
            diff = np.pi - np.abs(diff)

        return sign, np.abs(diff), clipped

    def provide_interval(self, state_ego: np.ndarray,
        orientation_interval: np.ndarray):
        return self._provide_interval(state_ego, orientation_interval)

class InOrientationFrontLeft(InOrientationHalfspace):

    def __init__(
        self,
        degree: float = 170,
        signs: np.ndarray = np.array([-1, 1]),
        relative_to_ego: bool = True,
        semantic_type: str = "",
        scaling: float = D_DOT_MAX,
    ):

        super().__init__(
            degree, signs, relative_to_ego, semantic_type, scaling
                )

class InOrientationFrontRight(InOrientationHalfspace):

    def __init__(
        self,
        degree: float = -170,
        signs: np.ndarray = np.array([1, -1]),
        relative_to_ego: bool = True,
        semantic_type: str = "",
        scaling: float = D_DOT_MAX,
    ):

        super().__init__(
            degree, signs, relative_to_ego, semantic_type, scaling
                )


class InOrientationRightLeft(InOrientationHalfspace):

    def __init__(
        self,
        degree: float = 170,
        signs: np.ndarray = np.array([1, -1]),
        relative_to_ego: bool = True,
        semantic_type: str = "",
        scaling: float = D_DOT_MAX,
    ):

        super().__init__(
            degree, signs, relative_to_ego, semantic_type, scaling
                )

class InOrientationRightRight(InOrientationHalfspace):

    def __init__(
        self,
        degree: float = 10,
        signs: np.ndarray = np.array([-1, 1]),
        relative_to_ego: bool = True,
        semantic_type: str = "",
        scaling: float = D_DOT_MAX,
    ):

        super().__init__(
            degree, signs, relative_to_ego, semantic_type, scaling
                )


def main():

    pred = InOrientationFrontLeft()
    pred2 = InOrientationFrontRight()
    pred3 = InOrientationRightLeft()
    pred4 = InOrientationRightRight()

    state_ego = np.array([-6.25, 2.19, 0.0, 5])
    orientation_interval = np.array([-0.4, 0.1])
    rob_intervala = pred.provide_interval(state_ego, orientation_interval)
    rob_interval2a = pred2.provide_interval(state_ego, orientation_interval)
    rob_interval3a = pred3.provide_interval(state_ego, orientation_interval)
    rob_interval4a = pred4.provide_interval(state_ego, orientation_interval)

    state_ego = np.array([-6.25, 2.19, 0.0, 5])
    orientation_interval = np.array([1.7, 1.8])
    rob_intervalb = pred.provide_interval(state_ego, orientation_interval)
    rob_interval2b = pred2.provide_interval(state_ego, orientation_interval)
    rob_interval3b = pred3.provide_interval(state_ego, orientation_interval)
    rob_interval4b = pred4.provide_interval(state_ego, orientation_interval)

    state_ego = np.array([-6.25, 2.19, 0.0, 5])
    orientation_interval = np.array([-1.8, -1.7])
    rob_intervalc = pred.provide_interval(state_ego, orientation_interval)
    rob_interval2c = pred2.provide_interval(state_ego, orientation_interval)
    rob_interval3c = pred3.provide_interval(state_ego, orientation_interval)
    rob_interval4c = pred4.provide_interval(state_ego, orientation_interval)

    state_ego = np.array([-6.25, 2.19, normalize_radian_pi(6.105), 5])
    orientation_interval = np.array([-0.1, 0.1])
    rob_interval = pred.provide_interval(state_ego, orientation_interval)
    rob_interval2 = pred2.provide_interval(state_ego, orientation_interval)
    rob_interval3 = pred3.provide_interval(state_ego, orientation_interval)
    rob_interval4 = pred4.provide_interval(state_ego, orientation_interval)



    print(rob_interval)

    # testing out A, b calc

    pred = InFrontLeftHalfspace()

    #def states
    state_ego = np.array([10, -20, 0.0, 1.0]) #px in m, py in m, orientation in rad, velocity in m/s

    A, b = pred.provide_halfspace(state_ego)
    print("The vector A is {}".format(A))
    print("The scalar b is {}".format(b))

    from reachable_sets.calculate_large_vessel_sets import retrieve_reachable_sets

    ellipsoids_Ab_dict = retrieve_reachable_sets()
    (ellipsoid_A, ellipsoid_b )= ellipsoids_Ab_dict[0]

    from reachable_sets.reachability_utils.ellipsoid_utils import plot

    plot(None, ellipsoid_A, ellipsoid_b, None, (A, b))



if __name__ == '__main__':
    main()