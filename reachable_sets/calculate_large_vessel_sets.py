import numpy as np
import os
import pickle
import matplotlib.pyplot as plt

from reachable_sets.sample_generation.large_vessel_sim import make_large_vessel_samples
from reachable_sets.reachability_utils.ellipsoid_utils import calculate_reachable_sets, plot_ellipse, ellipsoid_to_2d


# Change WAVES to False in large_vessel_sim.py to calculate reachable sets without wave disturbances,

reachable_set_data = {}

def generate_large_vessel_reachable_sets(file):
    ndata = 1500
    data = make_large_vessel_samples(ndata)
    last_step = []
    all_steps = []

    for i in range(ndata):
        last_step.append(data[i, -1])
    last_step = np.array(last_step)

    step = []
    for time_step in range(1, data.shape[1]):
        for i in range(ndata):
            for j in range(data.shape[2]):
                step.append(data[i, time_step, j])
        opt, A, b = calculate_reachable_sets(step, 2)
        b = b.flatten()
        xc = np.mean(step, axis=0)
        reachable_set_data[time_step] = A, b, xc

        all_steps.append(np.array(step))
        step = []

    with open(file, 'wb') as f:
        pickle.dump(reachable_set_data, f)

    # Plot during calculation to ensure things look correct
    # fig, ax = plt.subplots()
    # i = 0
    # for step in reachable_set_data.values():
    #     A, b, xc = step
    #     Q_proj, c_proj, r_proj = ellipsoid_to_2d(A, b, 3, 5)
    #     ax = plot_ellipse(Q_proj, c_proj, r_proj, label=f"Ellipsoid {i}")
    #     i+=1
    # plt.xlabel("x")
    # plt.ylabel("y")
    # plt.show()

def retrieve_reachable_sets(file):
    with open(file, 'rb') as f:
        data = pickle.load(f)

    return data

if __name__ == '__main__':
    script_path = os.path.abspath(__file__)
    script_directory = os.path.dirname(script_path)
    file = os.path.join(script_directory, 'reachable_sets_u1.pkl')

    # Generate Large Vessel Reachable Sets and save to file
    # generate_large_vessel_reachable_sets(file)

    # Plot the resulting reachable sets
    # sets = retrieve_reachable_sets(file)

    # fig, ax = plt.subplots()
    # for i in range(1, 6):
    #     A, b, xc = sets[i]
    #     Q_proj, c_proj, r_proj = project_ellipsoid_to_2d(A, b, 0, 1)
    #     plot_ellipse(Q_proj, c_proj, r_proj, ax, label=f"Ellipsoid {i}")
    #     i+=1
    # plt.show()
    # fig, ax = plt.subplots()
    # for i in range(1, 6):
    #     A, b, xc = sets[i]
    #     Q_proj, c_proj, r_proj = project_ellipsoid_to_2d(A, b, 2, 3)
    #     plot_ellipse(Q_proj, c_proj, r_proj, ax, label=f"Ellipsoid {i}")
    #     i+=1
    # plt.show()
    # fig, ax = plt.subplots()
    # for i in range(1, 6):
    #     A, b, xc = sets[i]
    #     Q_proj, c_proj, r_proj = project_ellipsoid_to_2d(A, b, 4, 5)
    #     ax = plot_ellipse(Q_proj, c_proj, r_proj, ax, label=f"Ellipsoid {i}")
    #     i+=1
    # plt.show()