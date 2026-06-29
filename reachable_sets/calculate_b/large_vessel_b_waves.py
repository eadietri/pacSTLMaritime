from shoeboxpy.model6dof import Shoebox
import numpy as np
import pandas as pd
import os
import matplotlib.pyplot as plt
import statistics


vessel = Shoebox(
    L=2.578,
    B=0.440,
    T=0.02,
    eta0=np.zeros(6),  # Initial position and orientation
    nu0=np.zeros(6),  # Initial velocities
    GM_phi=0.2,  # Metacentric height in roll
    GM_theta=0.2,  # Metacentric height in pitch
)

def get_b(nu_dot, nu, tau):
    bs = []

    M = vessel.M_eff
    D = vessel.D

    for nud, n, t in zip(nu_dot, nu, tau):
        b = (M@nud) - t + ((vessel.C_A(n)+ vessel.C_RB(n))@n) + (D@n)
        bs.append(b)
    return np.array(bs)

def remove_outliers_3sigma(data):
    """
    Removes values more than 1 standard deviations from the mean.
    Returns the filtered array.
    """
    data = np.array(data)  # ensure it's a NumPy array
    mean = np.mean(data)
    std = np.std(data)
    filtered = data[np.abs(data - mean) <= std]
    return filtered

def main():
    script_path = os.path.abspath(__file__)
    script_directory = os.path.dirname(script_path)
    file = os.path.join(script_directory, 'data_utils/waves/data/filtered_drillship_waves.csv')
    df = pd.read_csv(file, usecols=['bu', 'bv', 'bw', 'bp', 'bq', 'br'])

    
    b = np.array([df['bu'],
         df['bv'],
         df['bw'],
         df['bp'],
         df['bq'],
         df['br']]).T


    useable_bu = remove_outliers_3sigma(b[:,0])
    useable_bv = remove_outliers_3sigma(b[:,1])
    useable_br = remove_outliers_3sigma(b[:,5])
    
    print("u: ", np.min(useable_bu), np.max(useable_bu), np.mean(useable_bu), np.std(useable_bu))
    print("v: ", np.min(useable_bv), np.max(useable_bv), np.mean(useable_bv), np.std(useable_bv))
    print("r: ", np.min(useable_br), np.max(useable_br), np.mean(useable_br), np.std(useable_br))


if __name__ == '__main__':
    main()