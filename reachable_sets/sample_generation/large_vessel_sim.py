import numpy as np
from abc import ABC, abstractmethod
from scipy.spatial.transform import Rotation as R
import matplotlib.pyplot as plt

import shoeboxpy
import shoeboxpy.model6dof
import skadipy.actuator
import skadipy.allocator

from numpy.random import default_rng
from shoeboxpy.animate import animate_history
from reachable_sets.calculate_b.data_utils.transformation_utils import body_to_world

WAVES = True 

# base shoebox simulator class
class BaseSimulator(ABC):
    def __init__(self, nu_int=None):

        self.eta0 = np.zeros((6, 1))
        self.nu0 = np.zeros((6, 1))
        self.u = None

        self.vessel = self._create_vessel(nu_int)
        self.actuators = self._init_thrusters()
        self.deallocator = self._init_deallocator()
        self.deallocator.compute_configuration_matrix()

        self.dt = 0.01

    @abstractmethod
    def _create_vessel(self,nu_int):
        pass

    @abstractmethod
    def _init_deallocator(self):
        pass

    @abstractmethod
    def _init_thrusters(self):
        pass

    def iterate(self, tau_ext : np.ndarray = None):
        tau = (self.allocator._b_matrix @ self.u).flatten()

        if tau_ext is not None:
            tau += tau_ext.flatten()

        self.vessel.step(tau=tau, dt=self.dt)

class LargeVesselSimulator(BaseSimulator):

    def __init__(self, nu_int=None):
        super().__init__(nu_int=nu_int)

        self.allocator = self._init_allocator()

    # This is where we create the vessel instance
    def _create_vessel(self, nu_int = None):
        rng = default_rng()
        ru = rng.uniform

        if nu_int is None:
            # select the nu if you want to hardcode it locally
            nu_int = 3

        if nu_int == 1:
            nu0 = np.array(
                [ru(-0.1, 0.1), ru(-0.1, 0.1), ru(-0.092, 0.0111), ru(-0.092, 0), ru(-0.079, 0), ru(-0.1, 0.1)])
        elif nu_int == 2:
            nu0 = np.array(
                [ru(0.1, 0.3), ru(-0.1, 0.1), ru(-0.092, 0.0111), ru(-0.092, 0), ru(-0.079, 0), ru(-0.1, 0.1)])
        elif nu_int == 3:
            nu0 = np.array(
                [ru(0.3, 0.5), ru(-0.1, 0.1), ru(-0.092, 0.0111), ru(-0.092, 0), ru(-0.079, 0), ru(-0.1, 0.1)])
        elif nu_int == 4:
            nu0 = np.array(
                [ru(0.5, 0.7), ru(-0.1, 0.1), ru(-0.092, 0.0111), ru(-0.092, 0), ru(-0.079, 0), ru(-0.1, 0.1)])
        else:
            raise NotImplementedError

        # parameters for Large Vessel
        return shoeboxpy.model6dof.Shoebox(
            L=2.578,
            B=0.440,
            T=0.02,
            GM_theta=0.02, 
            GM_phi=0.02,
            eta0=np.zeros(6),
            nu0=nu0,
        )

    def _init_thrusters(self):
        tunnel = skadipy.actuator.Fixed(
            position=skadipy.toolbox.Point([0.3875, 0.0, -0.01]),
            orientation=skadipy.toolbox.Quaternion(
                axis=(0.0, 0.0, 1.0), radians=np.pi / 2.0
            ),
        )
        port_azimuth = skadipy.actuator.Azimuth(
            position=skadipy.toolbox.Point([-0.4574, -0.055, -0.1]),
        )
        starboard_azimuth = skadipy.actuator.Azimuth(
            position=skadipy.toolbox.Point([-0.4547, 0.055, -0.1]),
        )
        # This order is important when unpacking the command vector
        return [tunnel, port_azimuth, starboard_azimuth]

    def _init_deallocator(self):
        dofs = [
            skadipy.allocator.ForceTorqueComponent.X,
            skadipy.allocator.ForceTorqueComponent.Y,
            skadipy.allocator.ForceTorqueComponent.Z,
            skadipy.allocator.ForceTorqueComponent.K,
            skadipy.allocator.ForceTorqueComponent.M,
            skadipy.allocator.ForceTorqueComponent.N,
        ]
        return skadipy.allocator.PseudoInverse(
            actuators=self.actuators, force_torque_components=dofs
        )

    def _init_allocator(self):
        allocator = skadipy.allocator.PseudoInverse(
            actuators=self.actuators,
            force_torque_components=[
                skadipy.allocator.ForceTorqueComponent.X,
                skadipy.allocator.ForceTorqueComponent.Y,
                skadipy.allocator.ForceTorqueComponent.N,
            ],
        )
        allocator.compute_configuration_matrix()
        return allocator

    def command_u(self, u):
        """
        Set the thruster command vector.
        This method is called by the allocator to set the thruster commands.
        """
        if u.shape[0] != self.allocator._b_matrix.shape[1]:
            raise ValueError(
                "Command vector dimension does not match thruster configuration."
            )
        self.u = u.reshape(-1, 1)

def compute_vessel_corners(x, y, yaw, length=2.578, width=0.440):
    # Half dimensions
    dx = length / 2
    dy = width / 2

    # Rectangle corners in body frame (relative to center)
    corners_body = np.array([
        [ dx,  dy],  # front-left
        [ dx, -dy],  # front-right
        [-dx, -dy],  # rear-right
        [-dx,  dy],  # rear-left
    ])

    # Rotation matrix for yaw (heading)
    R_yaw = np.array([
        [np.cos(yaw), -np.sin(yaw)],
        [np.sin(yaw),  np.cos(yaw)]
    ])

    # Rotate and translate corners to world frame
    corners_world = (R_yaw @ corners_body.T).T + np.array([x, y])

    return corners_world

def sample_vessel(nu_int=None):
    simulator = LargeVesselSimulator(nu_int=nu_int)

    simtime = 2.51
    T = np.arange(0, simtime, simulator.dt)
    rng = default_rng()
    ru = rng.uniform
    rn = rng.normal


    eta = np.zeros((6, len(T)))
    nu = np.zeros((6, len(T)))

    vessel_corners = []
    reach = []
    # random initial tau
    # forces x, y, z, moments x, y, z
    tau_cmd = np.array([ru(0.7, 1.2),  ru(-0.1, 0.1), 0, 0, 0, ru(-0.1, 0.1)],    dtype=float).reshape(-1, 1)
    for i, t in enumerate(T):
        u = np.zeros((simulator.allocator._b_matrix.shape[1], 1))
        b = np.zeros((6, 1))
        if i % 100 == 0:
            if WAVES:
                b = np.array([ru(-0.697, 0.720), ru(-0.258, 0.237), 0, 0, 0, ru(-0.205, 0.136)], dtype=float).reshape(-1, 1) 
            else:
                b = np.array([ru(-1.102, 0.438), ru(0.00764, 0.230), 0, 0, 0, ru(-0.0941, 0.0263)], dtype=float).reshape(-1, 1)

            # allocate thrust
            u, _ = simulator.allocator.allocate(tau_cmd)

            simulator.command_u(u)
        # actually advance the simulation
        simulator.iterate(tau_ext=b)

        # results from each step
        eta[:, i] = simulator.vessel.eta
        nu[:, i] = simulator.vessel.nu


    extra_values = np.array([body_to_world(body_vel_x, body_vel_y, yaw) for body_vel_x, body_vel_y, yaw in zip(nu[0, :], nu[1, :], eta[5, :])])

    # reachability calculations 
    for i, t  in enumerate(T):
        if t % .5 == 0:
            # account for size of vessel
            corners = compute_vessel_corners(eta[0, i], eta[1, i], eta[5, i])
            for c in corners:
                vessel_corners.append(
                    [c[0], c[1], eta[5, i], extra_values[i, 0], extra_values[i, 1], extra_values[i, 2]]
                )
            reach.append(vessel_corners)
            vessel_corners = []
    
    reach=np.array(reach)

    return reach



def make_large_vessel_samples(ndata, nu_int=None):
    return np.array([sample_vessel(nu_int) for i in range(ndata)])


if __name__ == "__main__":
    sample_vessel()