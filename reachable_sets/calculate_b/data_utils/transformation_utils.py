import numpy as np
import pandas as pd
import os
import math



def quaternion_to_euler(x, y, z, w):
    """
    Convert quaternion (x, y, z, w) to Euler angles (roll, pitch, yaw)
    in radians.
    """
    # Roll (x-axis rotation)
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = np.arctan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2 * (w * y - z * x)
    if np.abs(sinp) >= 1:
        pitch = np.sign(sinp) * np.pi / 2  # Use 90 degrees if out of range
    else:
        pitch = np.arcsin(sinp)

    # Yaw (z-axis rotation)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw

def body_to_world(body_vel_x, body_vel_y, yaw):
    """
    Rotate body-frame velocities to world-frame using yaw angle (ψ).
    :param body_vel_x: forward velocity in body frame
    :param body_vel_y: lateral velocity in body frame
    :param yaw: yaw angle in radians
    :return: vx_world, vy_world
    """
    vx_world = body_vel_x * np.cos(yaw) - body_vel_y * np.sin(yaw)
    vy_world = body_vel_x * np.sin(yaw) + body_vel_y * np.cos(yaw)
    measure = np.linalg.norm(np.array([vx_world, vy_world]))
    return vx_world, vy_world, measure

def get_data(filtered_file):
    data = pd.read_csv(filtered_file, skiprows=1).to_numpy()
    init_nus = []
    nu0 = []
    values = []
    trajectories = []
    current_traj = []

    recording = False

    for row in data:
        flag = int(row[1])

        if flag == 1:
            values = [row[0], row[8], row[9], row[16], row[17], row[18], row[19]]
            current_traj.append(values)
            if recording == False:
                nu0 = np.array([row[13], row[14], row[15], row[10], row[11], row[12]])
            recording = True
        
        elif flag == 0:
            if recording:
                trajectories.append(current_traj)
                init_nus.append(nu0)
                current_traj = []
                recording = False

    return trajectories, init_nus

def transform_positions(data):
    transformed_data = []

    for traj in data:
        traj = np.array(traj)
        init_pos = traj[0]

        x0, y0, yaw0 = init_pos[0], init_pos[1], init_pos[2]  

        cos_yaw = math.cos(-yaw0)  
        sin_yaw = math.sin(-yaw0)

        transformed_traj = []

        for t in traj:
            t_new = t.copy()

            # Translate to origin
            dx = t[0] - x0
            dy = t[1] - y0

            # Rotate to align with initial heading
            x_rot = cos_yaw * dx - sin_yaw * dy
            y_rot = sin_yaw * dx + cos_yaw * dy

            t_new[0] = x_rot
            t_new[1] = y_rot
            t_new[2] = t[2] - yaw0 

            transformed_traj.append(t_new)

        transformed_data.append(transformed_traj)

    return transformed_data


def compute_nu_dot(nu, time):
    """
    Compute time derivative of body-fixed velocity vector nu.

    Parameters:
        nu (np.ndarray): shape (N, 6) - rows of [u, v, w, p, q, r]
        time (np.ndarray): shape (N,) - time values

    Returns:
        nu_dot (np.ndarray): shape (N, 6) - time derivatives of nu
    """
    nu_dot = np.gradient(nu, axis=0)
    return nu_dot
    

def get_trajectories_large_vessel(largevessel):
    data = pd.read_csv(largevessel, skiprows=1).to_numpy()
    init_nus = []
    nu0 = []
    values = []
    trajectories = []
    current_traj = []

    recording = False

    for row in data:
        flag = int(row[1])

        if flag == 1:
            values = [row[0], row[8], row[9], row[16], row[17], row[18], row[19]]
            current_traj.append(values)
            if recording == False:
                nu0 = np.array([row[13], row[14], row[15], row[10], row[11], row[12]])
            recording = True
        
        elif flag == 0:
            if recording:
                trajectories.append(current_traj)
                init_nus.append(nu0)
                current_traj = []
                recording = False

    return trajectories, init_nus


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