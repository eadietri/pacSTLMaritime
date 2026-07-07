import numpy as np
import os
import pickle
from reachability_utils.binomial import calculate_epsilon_ellipsoid, calculate_epsilon_misses, calculate_epsilon_tube_ellipsoid, in_ellipsoid
from reachable_sets.sample_generation.large_vessel_sim import make_large_vessel_samples
from reachable_sets.reachability_utils.ellipsoid_utils import ellipsoid_volume

import matplotlib.pyplot as plt


# U1

# Vessel No Waves (U1):
# volume ellipsoid t=1: 0.0043889125837234194
# volume ellipsoid t=2: 0.00650956921593626
# volume ellipsoid t=3: 0.006766599241551865
# volume ellipsoid t=4: 0.0066707007674164445
# volume ellipsoid t=5: 0.005606903301194692
###########################################################
# epsilon for vessel reachable tube: 0.044308993920390914   
# epsilon for vessel ellipsoid t=1: 0.02625908485070735
# epsilon for vessel ellipsoid t=2: 0.028761184701696925
# epsilon for vessel ellipsoid t=3: 0.024960401754477664
# epsilon for vessel ellipsoid t=4: 0.02625908485070735
# epsilon for vessel ellipsoid t=5: 0.03903194347803197

# Vessel Waves (U1):
# volume ellipsoid t=1: 0.004420464236466265
# volume ellipsoid t=2: 0.006371081665114907
# volume ellipsoid t=3: 0.007128507698129305
# volume ellipsoid t=4: 0.006835504436609507
# volume ellipsoid t=5: 0.006706157818281472
###########################################################
# epsilon for vessel reachable tube: 0.044308993920390914
# epsilon for vessel ellipsoid t=1: 0.022236342539709672
# epsilon for vessel ellipsoid t=2: 0.03348499011402828
# epsilon for vessel ellipsoid t=3: 0.032332468945217165
# epsilon for vessel ellipsoid t=4: 0.023622268544287398
# epsilon for vessel ellipsoid t=5: 0.017635992403163922
    
###########################################################
###########################################################

# U2
# Vessel No Waves (U2):
# volume for vessel ellipsoid t=1:  0.0011169700962419989
# volume for vessel ellipsoid t=2:  0.0017935497543779086
# volume for vessel ellipsoid t=3:  0.0023268561754799105
# volume for vessel ellipsoid t=4:  0.0028268050077546315
# volume for vessel ellipsoid t=5:  0.003184411610302694
###########################################################
# epsilon for vessel reachable tube:  0.045339298531341304
# epsilon for vessel ellipsoid t=1:  0.023622268544287398
# epsilon for vessel ellipsoid t=2:  0.02997293215548935
# epsilon for vessel ellipsoid t=3:  0.03794736356026914
# epsilon for vessel ellipsoid t=4:  0.03116254510762437
# epsilon for vessel ellipsoid t=5:  0.028681620561103117

# Vessel Waves (U2):
# volume for vessel ellipsoid t=1:  0.0011455893800857888
# volume for vessel ellipsoid t=2:  0.002008181973231182
# volume for vessel ellipsoid t=3:  0.002629843715127498
# volume for vessel ellipsoid t=4:  0.0031441768402075696
# volume for vessel ellipsoid t=5:  0.003503034482292593
###########################################################
# epsilon for vessel reachable tube:  0.032332468945217165
# epsilon for vessel ellipsoid t=1:  0.028761184701696925
# epsilon for vessel ellipsoid t=2:  0.022236342539709672
# epsilon for vessel ellipsoid t=3:  0.028761184701696925
# epsilon for vessel ellipsoid t=4:  0.022236342539709672
# epsilon for vessel ellipsoid t=5:  0.02625908485070735

###########################################################
###########################################################

# U3 
# Vessel No Waves (U3):
# volume for vessel ellipsoid t=1:  0.0006374367543232458
# volume for vessel ellipsoid t=2:  0.0013892386017867002
# volume for vessel ellipsoid t=3:  0.0020865055574261567
# volume for vessel ellipsoid t=4:  0.0026098270817903387
# volume for vessel ellipsoid t=5:  0.0029660232922432976
###########################################################
# epsilon for vessel reachable tube:  0.02625908485070735
# epsilon for vessel ellipsoid t=1:  0.01926732853451
# epsilon for vessel ellipsoid t=2:  0.028681620561103117
# epsilon for vessel ellipsoid t=3:  0.028761184701696925
# epsilon for vessel ellipsoid t=4:  0.024960401754477664
# epsilon for vessel ellipsoid t=5:  0.022236342539709672

# Vessel Waves (U3):
# volume for vessel ellipsoid t=1:  0.0005827329499743325
# volume for vessel ellipsoid t=2:  0.0012681707866813183
# volume for vessel ellipsoid t=3:  0.0020405087763778595
# volume for vessel ellipsoid t=4:  0.0027168095662843538
# volume for vessel ellipsoid t=5:  0.0032407803874029573
###########################################################
# epsilon for vessel reachable tube:  0.02997293215548935
# epsilon for vessel ellipsoid t=1:  0.034621301651395646
# epsilon for vessel ellipsoid t=2:  0.028681620561103117
# epsilon for vessel ellipsoid t=3:  0.028761184701696925
# epsilon for vessel ellipsoid t=4:  0.02625908485070735
# epsilon for vessel ellipsoid t=5:  0.02625908485070735

###########################################################
###########################################################

# U4
# Vessel No Waves (U4):
# volume for vessel ellipsoid t=1:  0.0005279971392776864
# volume for vessel ellipsoid t=2:  0.0012872933594001103
# volume for vessel ellipsoid t=3:  0.002008971770365748
# volume for vessel ellipsoid t=4:  0.0025207133614949
# volume for vessel ellipsoid t=5:  0.0027855132775387115
###########################################################
# epsilon for vessel reachable tube:  0.03685136515687104
# epsilon for vessel ellipsoid t=1:  0.02625908485070735
# epsilon for vessel ellipsoid t=2:  0.023622268544287398
# epsilon for vessel ellipsoid t=3:  0.03116254510762437
# epsilon for vessel ellipsoid t=4:  0.032332468945217165
# epsilon for vessel ellipsoid t=5:  0.03574303119193998

# Vessel Waves (U4):
# volume for vessel ellipsoid t=1:  0.00044201187180588017
# volume for vessel ellipsoid t=2:  0.0011099887146360234
# volume for vessel ellipsoid t=3:  0.0018443507476925507
# volume for vessel ellipsoid t=4:  0.0024935119807917862
# volume for vessel ellipsoid t=5:  0.00298094501586974
###########################################################
# epsilon for vessel reachable tube:  0.044308993920390914
# epsilon for vessel ellipsoid t=1:  0.03685136515687104
# epsilon for vessel ellipsoid t=2:  0.040105924504077795
# epsilon for vessel ellipsoid t=3:  0.040105924504077795
# epsilon for vessel ellipsoid t=4:  0.04222462617908631
# epsilon for vessel ellipsoid t=5:  0.024960401754477664
    
def get_reachable_sets(file):
    with open(file, 'rb') as f:
        data = pickle.load(f)

    return data

def vessel_traj_misses(data, sets, ax, ndata, beta):
    misses = 0
    all_steps = []

    step = []
    for time_step in range(1, data.shape[1]):
        for i in range(ndata):
            for j in range(data.shape[2]):
                step.append(data[i, time_step, j])
        all_steps.append(np.array(step))
        step = []
    
    # Track which trajectories have missed at any time step
    missed_trajectories = set()
    for t in range(0, data.shape[1]-1):
        for i in range(ndata):
            if i not in missed_trajectories:
                for j in range(data.shape[2]):
                    point = data[i, t+1, j, :]
                    if in_ellipsoid(sets[t+1][0], sets[t+1][1], point) - 1 > 0:
                        missed_trajectories.add(i)
                        break # one corner outside is enough
    
    misses = len(missed_trajectories)
    print("total misses: ", misses)
    opt = calculate_epsilon_tube_ellipsoid(misses, ndata, beta=beta)
    return opt



def vessel_time_point_set(A, b, t1, t2):
    ndata = 1500
    test_set = make_large_vessel_samples(ndata)

    misses = 0
    for time_step in range(t1, t2):
        for i in range(ndata):
            for j in range(test_set.shape[2]): # check all corners
                point = test_set[i, time_step, j]
                if in_ellipsoid(A, b, point) - 1 > 0:
                    misses += 1
                    break  # one corner outside = this sample misses
    opt1 = calculate_epsilon_tube_ellipsoid(misses, ndata, beta=1e-9)
    return opt1

if __name__ == '__main__':
    fig, ax = plt.subplots()
    script_path = os.path.abspath(__file__)
    script_directory = os.path.dirname(script_path)

    ### Evaluate Vessel reachable tube + sets:

    file = os.path.join(script_directory, 'large_vessel_reachable_sets/waves/reachable_sets_waves_u4.pkl')

    vessel_sets = get_reachable_sets(file)

    ndata = 1500
    data_test_tube = make_large_vessel_samples(ndata)
    opt_vessel = vessel_traj_misses(data_test_tube, vessel_sets, ax, ndata, beta=1e-9)
    print("epsilon for vessel reachable tube: ", opt_vessel) 

    # reach set t=1
    A1, b1, c1 = vessel_sets[1]

    # reach set t=2
    A2, b2, c2 = vessel_sets[2]

    # reach set t=3
    A3, b3, c3 = vessel_sets[3]

    # reach set t=4
    A4, b4, c4 = vessel_sets[4]

    # reach set t=5
    A5, b5, c5 = vessel_sets[5]

    # # evaluate set at t=1
    opt1 = vessel_time_point_set(A1, b1, 1, 2)
    print("epsilon for vessel ellipsoid t=1: ", opt1)
    print("volume for vessel ellipsoid t=1: ", ellipsoid_volume(A1, b1))

    # # evaluate set at t=2
    opt2 = vessel_time_point_set(A2, b2, 2, 3)
    print("epsilon for vessel ellipsoid t=2: ", opt2)
    print("volume for vessel ellipsoid t=2: ", ellipsoid_volume(A2, b2))

    # # evaluate set at t=3
    opt3 = vessel_time_point_set(A3, b3, 3, 4)
    print("epsilon for vessel ellipsoid t=3: ", opt3)
    print("volume for vessel ellipsoid t=3: ", ellipsoid_volume(A3, b3))

    # # evaluate set at t=4
    opt4 = vessel_time_point_set(A4, b4, 4, 5)
    print("epsilon for vessel ellipsoid t=4: ", opt4)
    print("volume for vessel ellipsoid t=4: ", ellipsoid_volume(A4, b4))

    # # evaluate set at t=5
    opt5 = vessel_time_point_set(A5, b5, 5, 6)
    print("epsilon for vessel ellipsoid t=5: ", opt5)
    print("volume for vessel ellipsoid t=5: ", ellipsoid_volume(A5, b5))
