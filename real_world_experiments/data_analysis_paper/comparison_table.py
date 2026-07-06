import os
import matplotlib.pyplot as plt
import glob
import pandas as pd
import numpy as np
import math

plt.rcParams["text.usetex"]=True
plt.rcParams["font.family"]= "STIXGeneral"

script_path = os.path.abspath(__file__)
script_directory = os.path.dirname(script_path)
# Load CSV
columns_to_read = ['__time',
                   '/log/experiment_state/data',
                   '/log/robustness/crossing/high/data',
                   '/log/robustness/crossing/low/data',
                   '/log/robustness/head_on/high/data',
                   '/log/robustness/head_on/low/data',
                   '/log/encounters/data[0]']


file_groups = {
    'waves': {
        'pacSTL':   glob.glob(os.path.join(script_directory, "../data/pacSTL/crossing/waves", "*.csv")) +
                    glob.glob(os.path.join(script_directory, "../data/pacSTL/headon/waves", "*.csv")),
        'STL': glob.glob(os.path.join(script_directory, "../data/STL/crossing/waves", "*.csv")) +
                    glob.glob(os.path.join(script_directory, "../data/STL/headon/waves", "*.csv")),
        'TCPA': glob.glob(os.path.join(script_directory, "../data/TCPA/crossing/waves", "*.csv")) +
                    glob.glob(os.path.join(script_directory, "../data/TCPA/headon/waves", "*.csv")),
    },
    'no_waves': {
        'pacSTL':   glob.glob(os.path.join(script_directory, "../data/pacSTL/crossing/no_waves", "*.csv")) +
                    glob.glob(os.path.join(script_directory, "../data/pacSTL/headon/no_waves", "*.csv")),
        'STL': glob.glob(os.path.join(script_directory, "../data/STL/crossing/no_waves", "*.csv")) +
                    glob.glob(os.path.join(script_directory, "../data/STL/headon/no_waves", "*.csv")),
        'TCPA': glob.glob(os.path.join(script_directory, "../data/TCPA/crossing/no_waves", "*.csv")) +
                    glob.glob(os.path.join(script_directory, "../data/TCPA/headon/no_waves", "*.csv")),
    },
}

# te lists
pacstl_te_headon_waves, pacstl_te_headon_no_waves = [], []
pacstl_te_crossing_waves, pacstl_te_crossing_no_waves = [], []
stl_te_headon_waves, stl_te_headon_no_waves = [], []
stl_te_crossing_waves, stl_te_crossing_no_waves = [], []
tcpa_te_headon_waves, tcpa_te_headon_no_waves = [], []
tcpa_te_crossing_waves, tcpa_te_crossing_no_waves = [], []

# collision counts
pacstl_collisions_headon_waves = pacstl_collisions_headon_no_waves = 0
pacstl_collisions_crossing_waves = pacstl_collisions_crossing_no_waves = 0
stl_collisions_headon_waves = stl_collisions_headon_no_waves = 0
stl_collisions_crossing_waves = stl_collisions_crossing_no_waves = 0
tcpa_collisions_headon_waves = tcpa_collisions_headon_no_waves = 0
tcpa_collisions_crossing_waves = tcpa_collisions_crossing_no_waves = 0

pacstl_trigger_headon_waves = pacstl_trigger_headon_no_waves = 0
pacstl_trigger_crossing_waves = pacstl_trigger_crossing_no_waves = 0
stl_trigger_headon_waves = stl_trigger_headon_no_waves = 0
stl_trigger_crossing_waves = stl_trigger_crossing_no_waves = 0
tcpa_trigger_headon_waves = tcpa_trigger_headon_no_waves = 0
tcpa_trigger_crossing_waves = tcpa_trigger_crossing_no_waves = 0

def get_encounter_type(filepath):
    if 'headon' in filepath:
        return 1
    elif 'crossing' in filepath:
        return 2
    return None

def get_colls_te(f, df, experiment_state):
    collisions = 0
    no_trigger = 0
    enc = 0
    time_to_maneuver = 0
    if 5 in experiment_state:
        collisions=1
        print(f, "-- failed experiment")
        print(experiment_state)
        if '/log/encounters/data[0]' in df.columns:
            encounter_type = df['/log/encounters/data[0]'].to_numpy()
            encounter_type = encounter_type[~np.isnan(encounter_type)]
            enc = int(encounter_type[0]) if len(encounter_type) > 0 else get_encounter_type(f)
        else:
            enc = get_encounter_type(f)

        time = df['__time'].to_numpy()
        state_raw = df['/log/experiment_state/data'].to_numpy()

        # Keep original indices where state is not NaN
        valid_mask = ~np.isnan(state_raw)
        valid_indices = np.where(valid_mask)[0]
        experiment_state = state_raw[valid_mask]

        start_time = None
        first_maneuvering = False

        for s, k in zip(experiment_state, valid_indices):
            if start_time is None and s == 2:
                start_time = time[k]
                print(k, "at start time")

            if start_time is not None and s == 3 and time[k] > start_time and not first_maneuvering:
                time_to_maneuver = time[k] - start_time
                first_maneuvering = True
                break

    elif 4 in experiment_state:
        print(f, "-- successful experiment !")

        if '/log/encounters/data[0]' in df.columns:
            encounter_type = df['/log/encounters/data[0]'].to_numpy()
            encounter_type = encounter_type[~np.isnan(encounter_type)]
            enc = int(encounter_type[0]) if len(encounter_type) > 0 else get_encounter_type(f)
        else:
            enc = get_encounter_type(f)

        time = df['__time'].to_numpy()
        state_raw = df['/log/experiment_state/data'].to_numpy()

        # Keep original indices where state is not NaN
        valid_mask = ~np.isnan(state_raw)
        valid_indices = np.where(valid_mask)[0]
        experiment_state = state_raw[valid_mask]

        start_time = None
        first_maneuvering = False

        for s, k in zip(experiment_state, valid_indices):
            if start_time is None and s == 2:
                start_time = time[k]
                print(k, "at start time")

            if start_time is not None and s == 3 and time[k] > start_time and not first_maneuvering:
                time_to_maneuver = time[k] - start_time
                first_maneuvering = True
                break
    if 3 not in experiment_state:
        print(f, "-- no maneuvering")
        no_trigger += 1
        if enc == 0:
            enc = get_encounter_type(f)
    return time_to_maneuver, enc, collisions, no_trigger

file_num = 0
for condition, techniques in file_groups.items():
    for technique, input_files in techniques.items():
        for f in input_files:
            file_num += 1
            all_columns = pd.read_csv(f, nrows=0).columns.tolist()
            cols_to_use = [c for c in columns_to_read if c in all_columns]
            df = pd.read_csv(f, usecols=cols_to_use)

            experiment_state = df['/log/experiment_state/data'].to_numpy()
            experiment_state = experiment_state[~np.isnan(experiment_state)]

            te, enc, colls, no_trigger = get_colls_te(f, df, experiment_state)
            suffix = 'waves' if condition == 'waves' else 'no_waves'

            if technique == 'pacSTL':
                if enc == 1:
                    (pacstl_te_headon_waves if suffix == 'waves' else pacstl_te_headon_no_waves).append(te)
                    if suffix == 'waves':
                        pacstl_collisions_headon_waves += colls
                        pacstl_trigger_headon_waves += no_trigger
                    else:
                        pacstl_collisions_headon_no_waves += colls
                        pacstl_trigger_headon_no_waves += no_trigger
                elif enc == 2:
                    (pacstl_te_crossing_waves if suffix == 'waves' else pacstl_te_crossing_no_waves).append(te)
                    if suffix == 'waves':
                        pacstl_collisions_crossing_waves += colls
                        pacstl_trigger_crossing_waves += no_trigger
                    else:
                        pacstl_collisions_crossing_no_waves += colls
                        pacstl_trigger_crossing_no_waves += no_trigger

            elif technique == 'STL':
                if enc == 1:
                    (stl_te_headon_waves if suffix == 'waves' else stl_te_headon_no_waves).append(te)
                    if suffix == 'waves':
                        stl_collisions_headon_waves += colls
                        stl_trigger_headon_waves += no_trigger
                    else:
                        stl_collisions_headon_no_waves += colls
                        stl_trigger_headon_no_waves += no_trigger
                elif enc == 2:
                    (stl_te_crossing_waves if suffix == 'waves' else stl_te_crossing_no_waves).append(te)
                    if suffix == 'waves':
                        stl_collisions_crossing_waves += colls
                        stl_trigger_crossing_waves += no_trigger
                    else:
                        stl_collisions_crossing_no_waves += colls
                        stl_trigger_crossing_no_waves += no_trigger

            elif technique == 'TCPA':
                if enc == 1:
                    (tcpa_te_headon_waves if suffix == 'waves' else tcpa_te_headon_no_waves).append(te)
                    if suffix == 'waves':
                        print(colls, no_trigger, "-- TCPA headon waves")
                        tcpa_collisions_headon_waves += colls
                        tcpa_trigger_headon_waves += no_trigger
                    else:
                        tcpa_collisions_headon_no_waves += colls
                        tcpa_trigger_headon_no_waves += no_trigger
                elif enc == 2:
                    (tcpa_te_crossing_waves if suffix == 'waves' else tcpa_te_crossing_no_waves).append(te)
                    if suffix == 'waves':
                        tcpa_collisions_crossing_waves += colls
                        tcpa_trigger_crossing_waves += no_trigger
                    else:
                        tcpa_collisions_crossing_no_waves += colls
                        tcpa_trigger_crossing_no_waves += no_trigger

print(f"Processed {file_num} files.")
for label, no_w, w in [
    ("pacSTL te headon",      pacstl_te_headon_no_waves,    pacstl_te_headon_waves),
    ("pacSTL te crossing",    pacstl_te_crossing_no_waves,  pacstl_te_crossing_waves),
    ("STL te headon",         stl_te_headon_no_waves,       stl_te_headon_waves),
    ("STL te crossing",       stl_te_crossing_no_waves,     stl_te_crossing_waves),
    ("TCPA te headon",        tcpa_te_headon_no_waves,      tcpa_te_headon_waves),
    ("TCPA te crossing",      tcpa_te_crossing_no_waves,    tcpa_te_crossing_waves),
]:
    # print(f"{label} -- no waves: {np.mean(no_w):.5f}, waves: {np.mean(w):.5f}")
    # print(f"{label} -- no waves: {no_w}, waves: {w}")
    no_w_filtered = [x for x in no_w if x != 0]
    w_filtered = [x for x in w if x != 0]
    print(f"{label} -- no waves: {np.mean(no_w_filtered):.5f}, waves: {np.mean(w_filtered):.5f}")
    # print(f"{label} -- no waves: {no_w_filtered}, waves: {w_filtered}")
    print(f"{label} -- number in no waves: {len(no_w_filtered)}, number in waves: {len(w_filtered)}")
    print(f"{label} -- number total: {len(no_w)}, number total in waves: {len(w)}")

for label, no_w, w in [
    ("pacSTL collisions headon",   pacstl_collisions_headon_no_waves,   pacstl_collisions_headon_waves),
    ("pacSTL collisions crossing", pacstl_collisions_crossing_no_waves, pacstl_collisions_crossing_waves),
    ("STL collisions headon",      stl_collisions_headon_no_waves,      stl_collisions_headon_waves),
    ("STL collisions crossing",    stl_collisions_crossing_no_waves,    stl_collisions_crossing_waves),
    ("TCPA collisions headon",     tcpa_collisions_headon_no_waves,     tcpa_collisions_headon_waves),
    ("TCPA collisions crossing",   tcpa_collisions_crossing_no_waves,   tcpa_collisions_crossing_waves),
]:
    print(f"{label} -- no waves: {no_w}, waves: {w}")

for label, no_w, w in [
    ("pacSTL no trigger headon",   pacstl_trigger_headon_no_waves,   pacstl_trigger_headon_waves),
    ("pacSTL no trigger crossing", pacstl_trigger_crossing_no_waves, pacstl_trigger_crossing_waves),
    ("STL no trigger headon",      stl_trigger_headon_no_waves,      stl_trigger_headon_waves),
    ("STL no trigger crossing",    stl_trigger_crossing_no_waves,    stl_trigger_crossing_waves),
    ("TCPA no trigger headon",     tcpa_trigger_headon_no_waves,     tcpa_trigger_headon_waves),
    ("TCPA no trigger crossing",   tcpa_trigger_crossing_no_waves,   tcpa_trigger_crossing_waves),
]:
    print(f"{label} -- no waves: {no_w}, waves: {w}")

