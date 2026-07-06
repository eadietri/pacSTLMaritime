import os
import matplotlib.pyplot as plt
import glob
import pandas as pd
import numpy as np
import math

plt.rcParams["text.usetex"] = True
plt.rcParams["font.family"] = "STIXGeneral"

script_path = os.path.abspath(__file__)
script_directory = os.path.dirname(script_path)

columns_to_read = ['__time',
                    '/log/experiment_state/data',
                    '/log/robustness/crossing/high/data',
                    '/log/robustness/crossing/low/data',
                    '/log/robustness/head_on/high/data',
                    '/log/robustness/head_on/low/data',
                    '/log/encounters/data[0]']

file_groups = {
    'baseline': {
        'pacSTL': glob.glob(os.path.join(script_directory, "../data/baseline/config1", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/baseline/config3", "*.csv"))
    },
    'th20': {
        'pacSTL': glob.glob(os.path.join(script_directory, "../data/th20/config1", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/th20/config3", "*.csv"))
    },
    'oldspec': {
        'pacSTL': glob.glob(os.path.join(script_directory, "../data/oldspec/config1", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/oldspec/config3", "*.csv"))
    },
    'vessel': {
        'pacSTL': glob.glob(os.path.join(script_directory, "../data/vessel/vv/config1", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/vessel/vv/config3", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/vessel/dv/config1", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/vessel/dv/config3", "*.csv"))
    },
}

MAX_FILES_PER_CONFIG = 10  # only process the first 10 files per config

processed_counts = {}

# te lists -- baseline / th20 / oldspec
pacstl_baseline_headon = []
pacstl_baseline_crossing = []
pacstl_te_headon_th20 = []
pacstl_te_crossing_th20 = []
pacstl_te_headon_oldspec = []
pacstl_te_crossing_oldspec = []

# te lists -- vessel (vv = same vessel type, dv = different vessel type, adjust naming as needed)
pacstl_te_headon_vv = []
pacstl_te_crossing_vv = []
pacstl_te_headon_dv = []
pacstl_te_crossing_dv = []

# robustness lists -- baseline / th20 / oldspec
pacstl_baseline_headon_high = []
pacstl_baseline_headon_low = []
pacstl_baseline_crossing_high = []
pacstl_baseline_crossing_low = []

pacstl_th20_headon_high = []
pacstl_th20_headon_low = []
pacstl_th20_crossing_high = []
pacstl_th20_crossing_low = []

pacstl_oldspec_headon_high = []
pacstl_oldspec_headon_low = []
pacstl_oldspec_crossing_high = []
pacstl_oldspec_crossing_low = []

# robustness lists -- vessel
pacstl_vv_headon_high = []
pacstl_vv_headon_low = []
pacstl_vv_crossing_high = []
pacstl_vv_crossing_low = []

pacstl_dv_headon_high = []
pacstl_dv_headon_low = []
pacstl_dv_crossing_high = []
pacstl_dv_crossing_low = []

# Simple counters, keyed by a bucket-key string -- just for bookkeeping
success_counts = {}
total_counts = {}


def get_encounter_type(filepath):
    if 'config1' in filepath:
        return 1
    elif 'config3' in filepath:
        return 2
    return None


def get_config(filepath):
    if 'config1' in filepath:
        return 'config1'
    elif 'config3' in filepath:
        return 'config3'
    return 'unknown'


def get_vessel_type(filepath):
    """Only relevant for the 'vessel' condition -- returns 'vv', 'dv', or None."""
    if f"{os.sep}vv{os.sep}" in filepath:
        return 'vv'
    elif f"{os.sep}dv{os.sep}" in filepath:
        return 'dv'
    return None


def get_bucket_key(condition, filepath, config):
    """Builds a bookkeeping key that disambiguates vessel type when needed."""
    if condition == 'vessel':
        vtype = get_vessel_type(filepath)
        return f"{condition}/{vtype}/{config}"
    return f"{condition}/{config}"


def get_robustness_means(df, enc):
    """Returns (mean_high, mean_low) robustness for the encounter type, or (None, None)."""
    if enc == 1:
        high_col = '/log/robustness/head_on/high/data'
        low_col = '/log/robustness/head_on/low/data'
    elif enc == 2:
        high_col = '/log/robustness/crossing/high/data'
        low_col = '/log/robustness/crossing/low/data'
    else:
        return None, None

    if high_col not in df.columns or low_col not in df.columns:
        return None, None

    high_vals = df[high_col].to_numpy()
    high_vals = high_vals[~np.isnan(high_vals)]

    low_vals = df[low_col].to_numpy()
    low_vals = low_vals[~np.isnan(low_vals)]

    mean_high = np.mean(high_vals) if len(high_vals) > 0 else None
    mean_low = np.mean(low_vals) if len(low_vals) > 0 else None

    return mean_high, mean_low


def get_colls_te(f, df, experiment_state):
    enc = 0
    time_to_maneuver = 0
    success = False
    if 5 in experiment_state:
        print(f, "-- failed experiment")
        print(experiment_state)

    elif 4 in experiment_state:
        success = True
        print(f, "-- successful experiment !")

        if '/log/encounters/data[0]' in df.columns:
            encounter_type = df['/log/encounters/data[0]'].to_numpy()
            encounter_type = encounter_type[~np.isnan(encounter_type)]
            enc = int(encounter_type[0]) if len(encounter_type) > 0 else get_encounter_type(f)
        else:
            enc = get_encounter_type(f)

        time = df['__time'].to_numpy()
        state_raw = df['/log/experiment_state/data'].to_numpy()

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
        if enc == 0:
            enc = get_encounter_type(f)
    return time_to_maneuver, enc, success


file_num = 0
for condition, techniques in file_groups.items():
    for technique, input_files in techniques.items():
        for f in input_files:

            file_num += 1
            config = get_config(f)
            bucket_key = get_bucket_key(condition, f, config)

            if processed_counts.get(bucket_key, 0) >= MAX_FILES_PER_CONFIG:
                continue  # already processed 10 for this config, skip


            all_columns = pd.read_csv(f, nrows=0).columns.tolist()
            cols_to_use = [c for c in columns_to_read if c in all_columns]
            df = pd.read_csv(f, usecols=cols_to_use)

            experiment_state = df['/log/experiment_state/data'].to_numpy()
            experiment_state = experiment_state[~np.isnan(experiment_state)]

            te, enc, success = get_colls_te(f, df, experiment_state)
            print(f"  -> file={os.path.basename(f)} success={success} enc={enc}")

            if success:
                processed_counts[bucket_key] = processed_counts.get(bucket_key, 0) + 1
                total_counts[bucket_key] = total_counts.get(bucket_key, 0) + 1

            if not success:
                continue

            success_counts[bucket_key] = success_counts.get(bucket_key, 0) + 1

            rob_high, rob_low = get_robustness_means(df, enc)
            vtype = get_vessel_type(f) if condition == 'vessel' else None

            if condition == 'baseline' and enc == 1:
                pacstl_baseline_headon.append(te)
                if rob_high is not None: pacstl_baseline_headon_high.append(rob_high)
                if rob_low is not None: pacstl_baseline_headon_low.append(rob_low)
            elif condition == 'baseline' and enc == 2:
                pacstl_baseline_crossing.append(te)
                if rob_high is not None: pacstl_baseline_crossing_high.append(rob_high)
                if rob_low is not None: pacstl_baseline_crossing_low.append(rob_low)
            elif condition == 'th20' and enc == 1:
                pacstl_te_headon_th20.append(te)
                if rob_high is not None: pacstl_th20_headon_high.append(rob_high)
                if rob_low is not None: pacstl_th20_headon_low.append(rob_low)
            elif condition == 'th20' and enc == 2:
                pacstl_te_crossing_th20.append(te)
                if rob_high is not None: pacstl_th20_crossing_high.append(rob_high)
                if rob_low is not None: pacstl_th20_crossing_low.append(rob_low)
            elif condition == 'oldspec' and enc == 1:
                pacstl_te_headon_oldspec.append(te)
                if rob_high is not None: pacstl_oldspec_headon_high.append(rob_high)
                if rob_low is not None: pacstl_oldspec_headon_low.append(rob_low)
            elif condition == 'oldspec' and enc == 2:
                pacstl_te_crossing_oldspec.append(te)
                if rob_high is not None: pacstl_oldspec_crossing_high.append(rob_high)
                if rob_low is not None: pacstl_oldspec_crossing_low.append(rob_low)
            elif condition == 'vessel' and vtype == 'vv' and enc == 1:
                pacstl_te_headon_vv.append(te)
                if rob_high is not None: pacstl_vv_headon_high.append(rob_high)
                if rob_low is not None: pacstl_vv_headon_low.append(rob_low)
            elif condition == 'vessel' and vtype == 'vv' and enc == 2:
                pacstl_te_crossing_vv.append(te)
                if rob_high is not None: pacstl_vv_crossing_high.append(rob_high)
                if rob_low is not None: pacstl_vv_crossing_low.append(rob_low)
            elif condition == 'vessel' and vtype == 'dv' and enc == 1:
                pacstl_te_headon_dv.append(te)
                if rob_high is not None: pacstl_dv_headon_high.append(rob_high)
                if rob_low is not None: pacstl_dv_headon_low.append(rob_low)
            elif condition == 'vessel' and vtype == 'dv' and enc == 2:
                pacstl_te_crossing_dv.append(te)
                if rob_high is not None: pacstl_dv_crossing_high.append(rob_high)
                if rob_low is not None: pacstl_dv_crossing_low.append(rob_low)


print(f"\nProcessed {file_num} files.\n")

print("Success counts per config:")
for bucket_key in sorted(total_counts):
    s = success_counts.get(bucket_key, 0)
    t = total_counts[bucket_key]
    print(f"  {bucket_key}: {s}/{t} successful")

print()
for label, thing in [
    ("pacSTL te baseline headon", pacstl_baseline_headon),
    ("pacSTL te baseline crossing", pacstl_baseline_crossing),
    ("pacSTL te th=20 headon", pacstl_te_headon_th20),
    ("pacSTL te th=20 crossing", pacstl_te_crossing_th20),
    ("pacSTL te oldspec headon", pacstl_te_headon_oldspec),
    ("pacSTL te oldspec crossing", pacstl_te_crossing_oldspec),
    ("pacSTL te vessel(vv) headon", pacstl_te_headon_vv),
    ("pacSTL te vessel(vv) crossing", pacstl_te_crossing_vv),
    ("pacSTL te vessel(dv) headon", pacstl_te_headon_dv),
    ("pacSTL te vessel(dv) crossing", pacstl_te_crossing_dv),
]:
    if len(thing) > 0:
        print(f"{label} -- mean: {np.mean(thing):.5f} -- count: {len(thing)}")
    else:
        print(f"{label} -- no successful entries found -- count: 0")

print()
print("Overall averages per condition:")
for label, combined in [
    ("baseline (headon + crossing)", pacstl_baseline_headon + pacstl_baseline_crossing),
    ("th=20 (headon + crossing)", pacstl_te_headon_th20 + pacstl_te_crossing_th20),
    ("oldspec (headon + crossing)", pacstl_te_headon_oldspec + pacstl_te_crossing_oldspec),
    ("vessel vv (headon + crossing)", pacstl_te_headon_vv + pacstl_te_crossing_vv),
    ("vessel dv (headon + crossing)", pacstl_te_headon_dv + pacstl_te_crossing_dv),
]:
    if len(combined) > 0:
        print(f"  {label} -- mean: {np.mean(combined):.5f} -- count: {len(combined)}")
    else:
        print(f"  {label} -- count: 0")

print()
print("Average robustness intervals [avg_low, avg_high]:")
for label, highs, lows in [
    ("baseline headon", pacstl_baseline_headon_high, pacstl_baseline_headon_low),
    ("baseline crossing", pacstl_baseline_crossing_high, pacstl_baseline_crossing_low),
    ("th=20 headon", pacstl_th20_headon_high, pacstl_th20_headon_low),
    ("th=20 crossing", pacstl_th20_crossing_high, pacstl_th20_crossing_low),
    ("oldspec headon", pacstl_oldspec_headon_high, pacstl_oldspec_headon_low),
    ("oldspec crossing", pacstl_oldspec_crossing_high, pacstl_oldspec_crossing_low),
    ("vessel(vv) headon", pacstl_vv_headon_high, pacstl_vv_headon_low),
    ("vessel(vv) crossing", pacstl_vv_crossing_high, pacstl_vv_crossing_low),
    ("vessel(dv) headon", pacstl_dv_headon_high, pacstl_dv_headon_low),
    ("vessel(dv) crossing", pacstl_dv_crossing_high, pacstl_dv_crossing_low),
]:
    if len(highs) > 0 and len(lows) > 0:
        avg_high = np.mean(highs)
        avg_low = np.mean(lows)
        print(f"  {label} -- [{avg_low:.5f}, {avg_high:.5f}] -- n_high={len(highs)}, n_low={len(lows)}")
    else:
        print(f"  {label} -- no robustness data found")