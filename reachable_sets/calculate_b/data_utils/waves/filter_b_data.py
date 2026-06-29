import pandas as pd
import os
import numpy as np
from reachable_sets.calculate_b.data_utils.transformation_utils import quaternion_to_euler, body_to_world, compute_nu_dot
from reachable_sets.calculate_b.large_vessel_b_waves import get_b, plot_tau

script_path = os.path.abspath(__file__)
script_directory = os.path.dirname(script_path)

# Step 1: Load your CSV
columns_to_read = ['__time', 
                   '/drillship/experiment/flag/data', 
                   '/drillship/experiment/odom/pose/pose/position/x', 
                   '/drillship/experiment/odom/pose/pose/position/y', 
                   '/drillship/experiment/odom/pose/pose/orientation/x', 
                   '/drillship/experiment/odom/pose/pose/orientation/y', 
                   '/drillship/experiment/odom/pose/pose/orientation/z', 
                   '/drillship/experiment/odom/pose/pose/orientation/w', 
                   '/drillship/experiment/odom/twist/twist/linear/x', 
                   '/drillship/experiment/odom/twist/twist/linear/y',
                   '/drillship/experiment/odom/twist/twist/linear/z',
                   '/drillship/experiment/odom/twist/twist/angular/x',
                   '/drillship/experiment/odom/twist/twist/angular/y', 
                   '/drillship/experiment/odom/twist/twist/angular/z',
                   '/drillship/experiment/force/force/x',
                   '/drillship/experiment/force/force/y',
                   '/drillship/experiment/force/force/z',
                   '/drillship/experiment/force/torque/x',
                   '/drillship/experiment/force/torque/y',
                   '/drillship/experiment/force/torque/z']

input_files = os.path.join(script_directory, 'data/b_data.csv')

df = pd.read_csv(input_files, usecols=columns_to_read)
df= df.interpolate(method='linear', limit_direction='both')

# Drop rows where y position is not within [-2, 2]
df = df[
    (df['/drillship/experiment/odom/pose/pose/position/y'].between(-2, 2))
].reset_index(drop=True)

qx = df['/drillship/experiment/odom/pose/pose/orientation/x']
qy = df['/drillship/experiment/odom/pose/pose/orientation/y']
qz = df['/drillship/experiment/odom/pose/pose/orientation/z']
qw = df['/drillship/experiment/odom/pose/pose/orientation/w']

# Compute RPY (in radians)
euler_angles = np.array([quaternion_to_euler(x, y, z, w) for x, y, z, w in zip(qx, qy, qz, qw)])

# Add roll, pitch, yaw to DataFrame
# df['roll'] = euler_angles[:, 0]
# df['pitch'] = euler_angles[:, 1]
df['yaw'] = euler_angles[:, 2]

    # -------- Drop Original Quaternion Columns --------
df = df.drop(columns=[
    '/drillship/experiment/odom/pose/pose/orientation/x',
    '/drillship/experiment/odom/pose/pose/orientation/y',
    '/drillship/experiment/odom/pose/pose/orientation/z',
    '/drillship/experiment/odom/pose/pose/orientation/w'
])

bx = df['/drillship/experiment/odom/twist/twist/linear/x']
by = df['/drillship/experiment/odom/twist/twist/linear/y']
y = df['yaw']
velocities = np.array([body_to_world(body_vel_x, body_vel_y, yaw) for body_vel_x, body_vel_y, yaw in zip(bx, by, y)])
df['x_dot'] = velocities[:, 0]
df['y_dot'] = velocities[:, 1]
df['measure'] = velocities[:, 2]


time = np.array(df['__time'].to_numpy())

nu = np.array([df['/drillship/experiment/odom/twist/twist/linear/x'].to_numpy(),
        df['/drillship/experiment/odom/twist/twist/linear/y'].to_numpy(),
        df['/drillship/experiment/odom/twist/twist/linear/z'].to_numpy(),
        df['/drillship/experiment/odom/twist/twist/angular/x'].to_numpy(),
        df['/drillship/experiment/odom/twist/twist/angular/y'].to_numpy(),
        df['/drillship/experiment/odom/twist/twist/angular/z'].to_numpy()
])
nu_dot = compute_nu_dot(nu.T, time)
df['nu_dot_u'] = nu_dot[:, 0]
df['nu_dot_v'] = nu_dot[:, 1]
df['nu_dot_w'] = nu_dot[:, 2]
df['nu_dot_p'] = nu_dot[:, 3]
df['nu_dot_q'] = nu_dot[:, 4]
df['nu_dot_r'] = nu_dot[:, 5]

tau = np.array([df['/drillship/experiment/force/force/x'].to_numpy(),
                df['/drillship/experiment/force/force/y'].to_numpy(),
                df['/drillship/experiment/force/force/z'].to_numpy(),
                df['/drillship/experiment/force/torque/x'].to_numpy(),
                df['/drillship/experiment/force/torque/y'].to_numpy(),
                df['/drillship/experiment/force/torque/z'].to_numpy()])


b = get_b(nu_dot, nu.T, tau.T)
df['bu'] = b[:, 0]
df['bv'] = b[:, 1]
df['bw'] = b[:, 2]
df['bp'] = b[:, 3]
df['bq'] = b[:, 4]
df['br'] = b[:, 5]
 

filtered_file = os.path.join(script_directory, 'filtered_drillship_waves.csv')
# Write to a new CSV file
df.to_csv(filtered_file, index=False)
