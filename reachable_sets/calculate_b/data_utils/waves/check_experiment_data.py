import pandas as pd
import os
import numpy as np
from reachable_sets.calculate_b.data_utils.transformation_utils import quaternion_to_euler, body_to_world, compute_nu_dot, transform_positions, compute_vessel_corners
from reachable_sets.calculate_b.large_vessel_b_waves import get_b
from reachable_sets.calculate_large_vessel_sets import retrieve_reachable_sets
import glob
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from reachable_sets.reachability_utils.ellipsoid_utils import ellipsoid_to_2d, plot_ellipse



script_path = os.path.abspath(__file__)
script_directory = os.path.dirname(script_path)

# Step 1: Load your CSV
columns_to_read = ['__time', 
                   '/log/other_state/pose/pose/position/x', 
                   '/log/other_state/pose/pose/position/y', 
                   '/log/other_state/pose/pose/orientation/x', 
                   '/log/other_state/pose/pose/orientation/y', 
                   '/log/other_state/pose/pose/orientation/z', 
                   '/log/other_state/pose/pose/orientation/w', 
                   '/log/other_state/twist/twist/linear/x', 
                   '/log/other_state/twist/twist/linear/y',
                   '/log/other_state/twist/twist/linear/z',
                   '/log/other_state/twist/twist/angular/x',
                   '/log/other_state/twist/twist/angular/y', 
                   '/log/other_state/twist/twist/angular/z',
                   '/drillship/control/force/command/manual/force/x',
                   '/drillship/control/force/command/manual/force/y',
                   '/drillship/control/force/command/manual/force/z',
                   '/drillship/control/force/command/manual/torque/x',
                   '/drillship/control/force/command/manual/torque/y',
                   '/drillship/control/force/command/manual/torque/z']

input_files = (
    glob.glob(os.path.join(script_directory, "../../../../real_world_experiments/data/pacSTL/crossing/waves", "*.csv")) +
    glob.glob(os.path.join(script_directory, "../../../../real_world_experiments/data/pacSTL/headon/waves", "*.csv")) +
    glob.glob(os.path.join(script_directory, "../../../../real_world_experiments/data/STL/crossing/waves", "*.csv")) +
    glob.glob(os.path.join(script_directory, "../../../../real_world_experiments/data/STL/headon/waves", "*.csv")) +
    glob.glob(os.path.join(script_directory, "../../../../real_world_experiments/data/TCPA/crossing/waves", "*.csv")) +
    glob.glob(os.path.join(script_directory, "../../../../real_world_experiments/data/TCPA/headon/waves", "*.csv")) 
)

df_list = []
print(f"Found {len(input_files)} CSV files to process.")
for f in input_files:
    print(f)
    df = pd.read_csv(f, usecols=columns_to_read)
    df= df.interpolate(method='linear', limit_direction='both')


    qx = df['/log/other_state/pose/pose/orientation/x']
    qy = df['/log/other_state/pose/pose/orientation/y']
    qz = df['/log/other_state/pose/pose/orientation/z']
    qw = df['/log/other_state/pose/pose/orientation/w']

    # Compute RPY (in radians)
    euler_angles = np.array([quaternion_to_euler(x, y, z, w) for x, y, z, w in zip(qx, qy, qz, qw)])

    # Add roll, pitch, yaw to DataFrame
    # df['roll'] = euler_angles[:, 0]
    # df['pitch'] = euler_angles[:, 1]
    df['yaw'] = euler_angles[:, 2]

        # -------- Drop Original Quaternion Columns --------
    df = df.drop(columns=[
        '/log/other_state/pose/pose/orientation/x',
        '/log/other_state/pose/pose/orientation/y',
        '/log/other_state/pose/pose/orientation/z',
        '/log/other_state/pose/pose/orientation/w'
    ])

    bx = df['/log/other_state/twist/twist/linear/x']
    by = df['/log/other_state/twist/twist/linear/y']
    y = df['yaw']
    velocities = np.array([body_to_world(body_vel_x, body_vel_y, yaw) for body_vel_x, body_vel_y, yaw in zip(bx, by, y)])
    df['x_dot'] = velocities[:, 0]
    df['y_dot'] = velocities[:, 1]
    df['measure'] = velocities[:, 2]


    time = np.array(df['__time'].to_numpy())

    nu = np.array([df['/log/other_state/twist/twist/linear/x'].to_numpy(),
            df['/log/other_state/twist/twist/linear/y'].to_numpy(),
            df['/log/other_state/twist/twist/linear/z'].to_numpy(),
            df['/log/other_state/twist/twist/angular/x'].to_numpy(),
            df['/log/other_state/twist/twist/angular/y'].to_numpy(),
            df['/log/other_state/twist/twist/angular/z'].to_numpy()
    ])
    nu_dot = compute_nu_dot(nu.T, time)
    df['nu_dot_u'] = nu_dot[:, 0]
    df['nu_dot_v'] = nu_dot[:, 1]
    df['nu_dot_w'] = nu_dot[:, 2]
    df['nu_dot_p'] = nu_dot[:, 3]
    df['nu_dot_q'] = nu_dot[:, 4]
    df['nu_dot_r'] = nu_dot[:, 5]

    tau = np.array([df['/drillship/control/force/command/manual/force/x'].to_numpy(),
                    df['/drillship/control/force/command/manual/force/y'].to_numpy(),
                    df['/drillship/control/force/command/manual/force/z'].to_numpy(),
                    df['/drillship/control/force/command/manual/torque/x'].to_numpy(),
                    df['/drillship/control/force/command/manual/torque/y'].to_numpy(),
                    df['/drillship/control/force/command/manual/torque/z'].to_numpy()])


    b = get_b(nu_dot, nu.T, tau.T)
    df['bu'] = b[:, 0]
    df['bv'] = b[:, 1]
    df['bw'] = b[:, 2]
    df['bp'] = b[:, 3]
    df['bq'] = b[:, 4]
    df['br'] = b[:, 5]
    
    # Aggregate to one row per file
    df_list.append({
        'bu': np.mean(b[:, 0]),
        'bv': np.mean(b[:, 1]),
        'bw': np.mean(b[:, 2]),
        'bp': np.mean(b[:, 3]),
        'bq': np.mean(b[:, 4]),
        'br': np.mean(b[:, 5]),
    })

combined_df = pd.DataFrame(df_list)
filtered_file = os.path.join(script_directory, 'filtered_crossing_waves_tocheckb.csv')
# Write to a new CSV file
combined_df.to_csv(filtered_file, index=False)

df = pd.read_csv(filtered_file, usecols=['bu', 'bv', 'bw', 'bp', 'bq', 'br'])

    
b = np.array([df['bu'],
        df['bv'],
        df['bw'],
        df['bp'],
        df['bq'],
        df['br']]).T


useable_bu = b[:,0] #remove_outliers_3sigma(b[:,0])
useable_bv = b[:,1] #remove_outliers_3sigma(b[:,1])
useable_br = b[:,5] #remove_outliers_3sigma(b[:,5])

print("u: ", np.min(useable_bu), np.max(useable_bu), np.mean(useable_bu), np.std(useable_bu))
print("v: ", np.min(useable_bv), np.max(useable_bv), np.mean(useable_bv), np.std(useable_bv))
print("r: ", np.min(useable_br), np.max(useable_br), np.mean(useable_br), np.std(useable_br))


fig, ax = plt.subplots(figsize=(6, 6))

print(len(useable_bu), len(useable_bv))

ax.scatter(useable_bu, useable_bv, s=2, alpha=0.3)
# Shaded bounding box
bu_min, bu_max = -0.6972786409577466, 0.7195866094285801 
bv_min, bv_max = -0.2580929649597558, 0.2369101976929382 
br_min, br_max = -0.2050911453677654, 0.1360494203619034


# Count experiments outside the bounding box
outside_bu = (useable_bu < bu_min) | (useable_bu > bu_max)
outside_bv = (useable_bv < bv_min) | (useable_bv > bv_max)
outside_br = (useable_br < br_min) | (useable_br > br_max)

outside_any = outside_bu | outside_bv | outside_br

print(f"Total experiments: {len(useable_bu)}")
print(f"Outside bu range: {np.sum(outside_bu)}")
print(f"Outside bv range: {np.sum(outside_bv)}")
print(f"Outside br range: {np.sum(outside_br)}")
print(f"Outside bounding box (any axis): {np.sum(outside_any)}")

rect = patches.Rectangle(
    (bu_min, bv_min),               # bottom-left corner
    bu_max - bu_min,                 # width
    bv_max - bv_min,                 # height
    linewidth=1.5,
    edgecolor='red',
    facecolor='red',
    alpha=0.15
)
ax.add_patch(rect)

ax.set_xlabel('bu (surge)')
ax.set_ylabel('bv (sway)')
ax.set_aspect('equal')
plt.tight_layout()
plt.show()

scatter_df = pd.DataFrame({
    'bu': useable_bu,
    'bv': useable_bv,
})
scatter_df.to_csv(os.path.join(script_directory, 'scatter_waves.csv'), index=False)

