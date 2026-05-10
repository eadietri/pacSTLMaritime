import numpy as np
import scipy.optimize
from scipy.optimize import NonlinearConstraint
from pacSTL.predicates import InFrontLeftHalfspace, InFrontRightHalfspace, InOrientationFrontLeft, \
    InOrientationFrontRight, InRightLeftHalfspace, InRightRightHalfspace, InOrientationRightLeft, \
    InOrientationRightRight, D_DOT_MAX, S_DOT_MAX
from pacSTL.pacSTL_utils import PACSignalTemporalLogic, SignalTemporalLogic
from pacSTL.trigonometry_utils import ellipsoid_extreme_point

class Robustness:
    "calculate robustness functions with the following optimization predicates"
    def __init__(self, pred = None):
        self.pred = pred
        pass

    @staticmethod
    def min_linear_predicates(pred_A, pred_b, ellipsoid_A, ellipsoid_b, init, ellipsoids=True):
        obj = lambda p : pred_A.T @ p - pred_b
        if ellipsoids:
            in_set = NonlinearConstraint((lambda p : np.linalg.norm(ellipsoid_A @ p - ellipsoid_b)-1), -np.inf, 0)
            h_low = scipy.optimize.minimize(obj, init, constraints=(in_set), options={'maxiter': 200})
            if not h_low.success:
                print("Opt not term")
                print(h_low)
                rho = None
            else:
                rho = h_low.fun
        return rho

    @staticmethod
    def max_linear_predicates(pred_A, pred_b, ellipsoid_A, ellipsoid_b, init, ellipsoids=True):
        obj = lambda p : - (pred_A.T @ p - pred_b)
        if ellipsoids:
            in_set = NonlinearConstraint((lambda p : np.linalg.norm(ellipsoid_A @ p - ellipsoid_b)-1), -np.inf, 0)
            h_high = scipy.optimize.minimize(obj, init, constraints=(in_set), options={'maxiter': 200})
            if not h_high.success:
                print("Opt not term")
                print(h_high)
                rho = None
            else:
                rho = - h_high.fun

        return rho

    @staticmethod
    def min_quadratic_predicates(a_max_ego, t_h, r_ego, state_ego, ellipsoid_A, ellipsoid_b, init, ellipsoids=True):
        p_ego, v_ego = np.zeros(np.shape(init)), np.zeros(np.shape(init))
        p_ego[0:2] = state_ego[0:2]
        v_ego[3:5] = state_ego[3:5]
        if ellipsoids:
            in_set = NonlinearConstraint((lambda p: np.linalg.norm(ellipsoid_A @ p - ellipsoid_b) - 1), -np.inf, 0)
            gamma = scipy.optimize.minimize((lambda p: np.linalg.norm((p_ego - p)[0:2])), init, constraints=(in_set),
                                            options={'maxiter': 200})
            
        if not gamma.success:
            print("Opt not term")
            #print(gamma)
            # print(p_min - gamma.x)
        else:
            gamma_value =  np.linalg.norm(p_ego[0:2] - gamma.x[0:2])


        if ellipsoids:
            h_low = scipy.optimize.minimize((lambda v_other: -(np.linalg.norm((v_ego - v_other)[3:5]))),
                                            init,
                                            constraints=(in_set), options={'maxiter': 200})

        if not h_low.success:
            print("Opt not term")
            #print(h_low)
            # print(v_max - h_low.x)
        else:
            v_max_final = h_low.x[3:5]

        h_low_with_factors = (1/a_max_ego)*( np.linalg.norm(v_ego[3:5] - v_max_final) - (max(np.abs(gamma_value)-r_ego,0)/t_h))
        return h_low_with_factors

    @staticmethod
    def max_quadratic_predicates(a_max_ego, t_h, r_ego, state_ego, ellipsoid_A, ellipsoid_b, init, ellipsoids=True):
        p_ego, v_ego = np.zeros(np.shape(init)), np.zeros(np.shape(init))
        p_ego[0:2] = state_ego[0:2]
        v_ego[3:5] = state_ego[3:5]
        if ellipsoids:
            p_max = ellipsoid_extreme_point(p_ego, ellipsoid_b,ellipsoid_A, which="farthest", tol=1e-12, maxiter=200)
            gamma = max(np.linalg.norm(p_ego[0:2]-p_max[0:2])-r_ego, 0)
            """
            in_ellipsoid = NonlinearConstraint((lambda p: np.linalg.norm(ellipsoid_A @ p - ellipsoid_b) - 1), -np.inf, 0)
            gamma = scipy.optimize.minimize((lambda p: - np.linalg.norm(p_ego - p)), init, constraints=(in_ellipsoid), options={'maxiter': 200})
            if not gamma.success:
                print("Opt not term")
                print(gamma)
            """
            in_set = NonlinearConstraint((lambda v_other: np.linalg.norm(ellipsoid_A @ v_other - ellipsoid_b) - 1),
                                         -np.inf, 0)
            h_high = scipy.optimize.minimize((lambda v_other: (np.linalg.norm((v_ego - v_other)[3:5]))),
                                             init,
                                             constraints=(in_set), options={'maxiter': 200})
        
        if not h_high.success:
            print("Opt not term")
            #print(h_high)
            # print(v_min - h_high.x)
        else:
            v_min_final = h_high.x[3:5]


        h_high_with_factors = (1 / a_max_ego) * (np.linalg.norm(v_ego[3:5] - v_min_final) - (np.abs(gamma) / t_h))
        return h_high_with_factors

    def evaluate_for_states(self, state_ego_array, state_other_array, time_step):
        return SignalTemporalLogic(self.pred._evaluate(state_ego_array, state_other_array), time_step)


class TCPARobustness(Robustness):
    def __init__(
            self,
            t_c: float = 12.5,
            h_low: float = 0.0,
            h_high: float = 0.0,
    ):
        super().__init__()
        self.t_c = t_c

    def compute_robustness(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        raise NotImplemented

    def __call__(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        pass

    def evaluate_for_states(self, state_ego_array, state_other_array, time_step):
        """
        Calculates the Time to Closest Point of Approach (TCPA) Robustness between an ego agent and another agent.

        César A. Muñoz, Aaron Dutle, Anthony Narkawicz, and Jason Upchurch. 2016.
        Unmanned aircraft systems in the national airspace system: a formal methods perspective.
        ACM SIGLOG News 3, 3 (July 2016), 67–76. https://doi.org/10.1145/2984450.2984459
        """

        dp = state_other_array[0:2] - state_ego_array[0:2]
        dv = state_other_array[3:5] - state_ego_array[3:5]

        # Calculate v dot v to check for zero relative velocity
        dot_v_v = np.dot(dv, dv)

        # Handle the case where there is no relative velocity (agents are moving exactly in parallel or stationary)
        if dot_v_v == 0.0:
            tcpa = 2*self.t_c
        else:
            tcpa = -np.dot(dp, dv) / dot_v_v

        robustness = self.t_c - tcpa # if tcpa is negative the tcpa was in the past and robustness increases

        return SignalTemporalLogic(robustness, time_step)

class TimeHorizonRobustness(Robustness):
    def __init__(
        self,
        t_h: float = 10.0,
        a_max_ego: float = 0.08,
        r_ego: float = 0.5,
        h_low: float = 0.0,
        h_high: float = 0.0,
    ):
        super().__init__()
        self.a_max_ego = a_max_ego
        self.t_h = t_h
        self.r_ego = r_ego

    def compute_robustness(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        min_h = self.min_quadratic_predicates(self.a_max_ego, self.t_h, self.r_ego, state_ego_array, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)
        max_h = self.max_quadratic_predicates(self.a_max_ego, self.t_h, self.r_ego, state_ego_array, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)

        return PACSignalTemporalLogic(min(min_h, max_h), max(min_h, max_h), time_step, time_step)

    def __call__(self, state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=True):
        return self.compute_robustness(state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=is_ellipsoids)

    def evaluate_for_states(self, state_ego_array, state_other_array, time_step):
        robustness = (1 / self.a_max_ego) * (np.linalg.norm(state_ego_array[3:5] - state_other_array[3:5]) - (max(np.linalg.norm(state_ego_array[0:2] - state_other_array[0:2]) - self.r_ego, 0) / self.t_h))

        return SignalTemporalLogic(robustness, time_step)


class InFrontLeftRobustness(Robustness):
    def __init__(
        self,
        h_low: float = 0.0,
        h_high: float = 0.0,
        scaling: float = S_DOT_MAX
    ):
        super().__init__(pred=InFrontLeftHalfspace(scaling=scaling))

    def compute_robustness(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        pred_A, pred_b = self.pred.provide_halfspace(state_ego_array)
        min_h = self.min_linear_predicates(pred_A, pred_b, ellipsoid_A, ellipsoid_b,center, ellipsoids=is_ellipsoids)
        max_h = self.max_linear_predicates(pred_A, pred_b, ellipsoid_A, ellipsoid_b,center, ellipsoids=is_ellipsoids)

        return PACSignalTemporalLogic(min(min_h, max_h), max(min_h, max_h), time_step, time_step)

    def __call__(self, state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=True):
        return self.compute_robustness(state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=is_ellipsoids)

class InFrontRightRobustness(Robustness):
    def __init__(
        self,
        h_low: float = 0.0,
        h_high: float = 0.0,
        scaling: float = S_DOT_MAX
    ):
        super().__init__(pred=InFrontRightHalfspace(scaling=scaling))

    def compute_robustness(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        pred_A, pred_b = self.pred.provide_halfspace(state_ego_array)
        min_h = self.min_linear_predicates(pred_A, pred_b, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)
        max_h = self.max_linear_predicates(pred_A, pred_b, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)

        return  PACSignalTemporalLogic(min(min_h, max_h), max(min_h, max_h), time_step, time_step)

    def __call__(self, state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=True):
        return self.compute_robustness(state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=is_ellipsoids)


class InOrientationFrontRightRobustness(Robustness):
    def __init__(
        self,
        h_low: float = 0.0,
        h_high: float = 0.0,
        scaling: float = D_DOT_MAX
    ):
        super().__init__(pred = InOrientationFrontRight(scaling=scaling))

    def compute_robustness(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        min_ori = self.min_linear_predicates(np.array([0,0,1.0,0,0,0]), 0.0, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)
        max_ori = self.max_linear_predicates(np.array([0,0,1.0,0,0,0]), 0.0, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)

        orientation_interval = np.array([min(min_ori, max_ori), max(min_ori, max_ori)])
        min_h, max_h = self.pred.provide_interval(state_ego_array, orientation_interval)

        return PACSignalTemporalLogic(min(min_h, max_h), max(min_h, max_h), time_step, time_step)

    def __call__(self, state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=True):
        return self.compute_robustness(state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=is_ellipsoids)

class InOrientationFrontLeftRobustness(Robustness):
    def __init__(
        self,
        h_low: float = 0.0,
        h_high: float = 0.0,
        scaling: float = D_DOT_MAX
    ):
        super().__init__(pred = InOrientationFrontLeft(scaling=scaling))

    def compute_robustness(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        min_ori = self.min_linear_predicates(np.array([0,0,1.0,0,0,0]), 0.0, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)
        max_ori = self.max_linear_predicates(np.array([0,0,1.0,0,0,0]), 0.0, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)

        orientation_interval = np.array([min(min_ori, max_ori), max(min_ori, max_ori)])
        min_h, max_h = self.pred.provide_interval(state_ego_array, orientation_interval)

        return PACSignalTemporalLogic(min(min_h, max_h), max(min_h, max_h), time_step, time_step)

    def __call__(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        return self.compute_robustness(state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=is_ellipsoids)


class InRightLeftRobustness(Robustness):
    def __init__(
        self,
        h_low: float = 0.0,
        h_high: float = 0.0,
        scaling: float = S_DOT_MAX
    ):
        super().__init__(pred = InRightLeftHalfspace(scaling=scaling))

    def compute_robustness(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        pred_A, pred_b = self.pred.provide_halfspace(state_ego_array)
        min_h = self.min_linear_predicates(pred_A, pred_b, ellipsoid_A, ellipsoid_b,center, ellipsoids=is_ellipsoids)
        max_h = self.max_linear_predicates(pred_A, pred_b, ellipsoid_A, ellipsoid_b,center, ellipsoids=is_ellipsoids)

        return PACSignalTemporalLogic(min(min_h, max_h), max(min_h, max_h), time_step, time_step)

    def __call__(self, state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=True):
        return self.compute_robustness(state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=is_ellipsoids)

class InRightRightRobustness(Robustness):
    def __init__(
        self,
        h_low: float = 0.0,
        h_high: float = 0.0,
        scaling: float = S_DOT_MAX
    ):
        super().__init__(pred = InRightRightHalfspace(scaling=scaling))

    def compute_robustness(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        pred_A, pred_b = self.pred.provide_halfspace(state_ego_array)
        min_h = self.min_linear_predicates(pred_A, pred_b, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)
        max_h = self.max_linear_predicates(pred_A, pred_b, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)

        return  PACSignalTemporalLogic(min(min_h, max_h), max(min_h, max_h), time_step, time_step)

    def __call__(self, state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=True):
        return self.compute_robustness(state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=is_ellipsoids)


class InOrientationRightRightRobustness(Robustness):
    def __init__(
        self,
        h_low: float = 0.0,
        h_high: float = 0.0,
        scaling: float = D_DOT_MAX
    ):
        super().__init__(pred = InOrientationRightRight(scaling=scaling))

    def compute_robustness(self, state_ego_array, ellipsoid_A, ellipsoid_b, center , time_step, is_ellipsoids=True):
        min_ori = self.min_linear_predicates(np.array([0,0,1.0,0,0,0]), 0.0, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)
        max_ori = self.max_linear_predicates(np.array([0,0,1.0,0,0,0]), 0.0, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)

        orientation_interval = np.array([min(min_ori, max_ori), max(min_ori, max_ori)])
        min_h, max_h = self.pred.provide_interval(state_ego_array, orientation_interval)

        return PACSignalTemporalLogic(min(min_h, max_h), max(min_h, max_h), time_step, time_step)

    def __call__(self, state_ego_array, ellipsoid_A, ellipsoid_b,center, time_step, is_ellipsoids=True):
        return self.compute_robustness(state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=is_ellipsoids)

class InOrientationRightLeftRobustness(Robustness):
    def __init__(
        self,
        h_low: float = 0.0,
        h_high: float = 0.0,
        scaling : float = D_DOT_MAX
    ):
        super().__init__(pred = InOrientationRightLeft(scaling=scaling))

    def compute_robustness(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        min_ori = self.min_linear_predicates(np.array([0,0,1.0,0,0,0]), 0.0, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)
        max_ori = self.max_linear_predicates(np.array([0,0,1.0,0,0,0]), 0.0, ellipsoid_A, ellipsoid_b, center, ellipsoids=is_ellipsoids)

        orientation_interval = np.array([min(min_ori, max_ori), max(min_ori, max_ori)])
        min_h, max_h = self.pred.provide_interval(state_ego_array, orientation_interval)

        return PACSignalTemporalLogic(min(min_h, max_h), max(min_h, max_h), time_step, time_step)

    def __call__(self, state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=True):
        return self.compute_robustness(state_ego_array, ellipsoid_A, ellipsoid_b, center, time_step, is_ellipsoids=is_ellipsoids)