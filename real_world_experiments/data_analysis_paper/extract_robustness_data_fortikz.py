import pandas as pd
import os
import math
import numpy as np
import glob
from scipy.signal import savgol_filter

script_directory = os.path.dirname(os.path.abspath(__file__))

columns_to_read = [
    '__time',
    '/log/experiment_state/data',
    '/log/robustness/crossing/high/data',
    '/log/robustness/crossing/low/data',
    '/log/robustness/head_on/high/data',
    '/log/robustness/head_on/low/data',
    '/log/encounters/data[0]',
]

file_groups = {
    'waves': {
        'pacSTL': glob.glob(os.path.join(script_directory, "../data/pacSTL/crossing/waves", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/pacSTL/headon/waves", "*.csv")),
    },
    'no_waves': {
        'pacSTL': glob.glob(os.path.join(script_directory, "../data/pacSTL/crossing/no_waves", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/pacSTL/headon/no_waves", "*.csv")),
    },
}


def smooth(data, window=11, poly=3):
    w = min(window, len(data))
    if w % 2 == 0:
        w -= 1
    if w <= poly:
        return data
    return savgol_filter(data, w, poly)


def get_encounter_type(filepath):
    if 'headon' in filepath:
        return 1
    elif 'crossing' in filepath:
        return 2
    return None


for condition, techniques in file_groups.items():
    for technique, input_files in techniques.items():

        robustness_headon_high = []
        robustness_headon_low  = []
        times_headon_high      = []
        times_headon_low       = []

        robustness_crossing_high = []
        robustness_crossing_low  = []
        times_crossing_high      = []
        times_crossing_low       = []

        for f in input_files:
            all_columns = pd.read_csv(f, nrows=0).columns.tolist()
            cols_to_use = [c for c in columns_to_read if c in all_columns]
            df = pd.read_csv(f, usecols=cols_to_use)

            experiment_state = df['/log/experiment_state/data'].to_numpy()
            experiment_state = experiment_state[~np.isnan(experiment_state)]

            if 5 in experiment_state:
                continue
            elif 4 not in experiment_state:
                continue

            if '/log/encounters/data[0]' in df.columns:
                encounter_type = df['/log/encounters/data[0]'].to_numpy()
                encounter_type = encounter_type[~np.isnan(encounter_type)]
                enc = int(encounter_type[0]) if len(encounter_type) > 0 else get_encounter_type(f)
            else:
                enc = get_encounter_type(f)

            time = df['__time'].to_numpy()
            k = 0
            first_run = False
            for s in experiment_state:
                k += 1
                if s == 2 and not first_run:
                    start_time = time[k]
                    first_run = True

            # ---- Head-on ----
            if enc == 1:
                h_high_ho, h_low_ho = [], []
                exp_time_high, exp_time_low = [], []

                i = 0
                for h in df['/log/robustness/head_on/high/data'].to_numpy():
                    i += 1
                    if not math.isnan(h):
                        h_high_ho.append(h)
                        exp_time_high.append(time[i])

                j = 0
                for h in df['/log/robustness/head_on/low/data'].to_numpy():
                    j += 1
                    if not math.isnan(h):
                        h_low_ho.append(h)
                        exp_time_low.append(time[j])

                rel_high = [t - exp_time_high[0] for t in exp_time_high]
                rel_low  = [t - exp_time_low[0]  for t in exp_time_low]

                robustness_headon_high.append(h_high_ho)
                robustness_headon_low.append(h_low_ho)
                times_headon_high.append(rel_high)
                times_headon_low.append(rel_low)

            # ---- Crossing ----
            if enc == 2:
                h_high_cr, h_low_cr = [], []
                exp_time_high, exp_time_low = [], []

                i = 0
                for h in df['/log/robustness/crossing/high/data'].to_numpy():
                    i += 1
                    if not math.isnan(h):
                        h_high_cr.append(h)
                        exp_time_high.append(time[i])

                j = 0
                for h in df['/log/robustness/crossing/low/data'].to_numpy():
                    j += 1
                    if not math.isnan(h):
                        h_low_cr.append(h)
                        exp_time_low.append(time[j])

                rel_high = [t - exp_time_high[0] for t in exp_time_high]
                rel_low  = [t - exp_time_low[0]  for t in exp_time_low]

                robustness_crossing_high.append(h_high_cr)
                robustness_crossing_low.append(h_low_cr)
                times_crossing_high.append(rel_high)
                times_crossing_low.append(rel_low)

        # ---- Compute and save head-on CSV ----
        if robustness_headon_high:
            min_len_high = min(len(r) for r in robustness_headon_high)
            min_len_low  = min(len(r) for r in robustness_headon_low)
            min_len = min(min_len_high, min_len_low)

            avg_high = np.mean([r[:min_len_high] for r in robustness_headon_high], axis=0)
            avg_low  = np.mean([r[:min_len_low]  for r in robustness_headon_low],  axis=0)
            std_high = np.std([r[:min_len_high]  for r in robustness_headon_high], axis=0)
            std_low  = np.std([r[:min_len_low]   for r in robustness_headon_low],  axis=0)

            t = times_headon_high[0][:min_len]

            s_high     = smooth(avg_high[:min_len])
            s_low      = smooth(avg_low[:min_len])
            s_std_high = smooth(std_high[:min_len])
            s_std_low  = smooth(std_low[:min_len])

            out = pd.DataFrame({
                'time':           t,
                'high_mean':      s_high,
                'high_mean_plus_std':  s_high + s_std_high,
                'high_mean_minus_std': s_high - s_std_high,
                'low_mean':       s_low,
                'low_mean_plus_std':   s_low  + s_std_low,
                'low_mean_minus_std':  s_low  - s_std_low,
            })
            fname = f'headon_{condition}.csv'
            out.to_csv(fname, index=False)
            print(f"Saved {fname}")

        # ---- Compute and save crossing CSV ----
        if robustness_crossing_high:
            min_len_high = min(len(r) for r in robustness_crossing_high)
            min_len_low  = min(len(r) for r in robustness_crossing_low)
            min_len = min(min_len_high, min_len_low)

            avg_high = np.mean([r[:min_len_high] for r in robustness_crossing_high], axis=0)
            avg_low  = np.mean([r[:min_len_low]  for r in robustness_crossing_low],  axis=0)
            std_high = np.std([r[:min_len_high]  for r in robustness_crossing_high], axis=0)
            std_low  = np.std([r[:min_len_low]   for r in robustness_crossing_low],  axis=0)

            t = times_crossing_high[0][:min_len]

            s_high     = smooth(avg_high[:min_len])
            s_low      = smooth(avg_low[:min_len])
            s_std_high = smooth(std_high[:min_len])
            s_std_low  = smooth(std_low[:min_len])

            out = pd.DataFrame({
                'time':           t,
                'high_mean':      s_high,
                'high_mean_plus_std':  s_high + s_std_high,
                'high_mean_minus_std': s_high - s_std_high,
                'low_mean':       s_low,
                'low_mean_plus_std':   s_low  + s_std_low,
                'low_mean_minus_std':  s_low  - s_std_low,
            })
            fname = f'crossing_{condition}.csv'
            out.to_csv(fname, index=False)
            print(f"Saved {fname}")

print("Done. Expected output files:")
print("  headon_waves.csv, headon_no_waves.csv")
print("  crossing_waves.csv, crossing_no_waves.csv")
