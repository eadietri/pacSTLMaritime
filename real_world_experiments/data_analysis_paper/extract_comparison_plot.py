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
        'STL':    glob.glob(os.path.join(script_directory, "../data/STL/crossing/waves", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/STL/headon/waves", "*.csv")),
        'TCPA':   glob.glob(os.path.join(script_directory, "../data/TCPA/crossing/waves", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/TCPA/headon/waves", "*.csv")),
    },
    'no_waves': {
        'pacSTL': glob.glob(os.path.join(script_directory, "../data/pacSTL/crossing/no_waves", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/pacSTL/headon/no_waves", "*.csv")),
        'STL':    glob.glob(os.path.join(script_directory, "../data/STL/crossing/no_waves", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/STL/headon/no_waves", "*.csv")),
        'TCPA':   glob.glob(os.path.join(script_directory, "../data/TCPA/crossing/no_waves", "*.csv")) +
                  glob.glob(os.path.join(script_directory, "../data/TCPA/headon/no_waves", "*.csv")),
    },
}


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
        robustness_headon_single = []
        times_headon_single      = []

        for f in input_files:
            all_columns = pd.read_csv(f, nrows=0).columns.tolist()
            cols_to_use = [c for c in columns_to_read if c in all_columns]
            df = pd.read_csv(f, usecols=cols_to_use)

            experiment_state = df['/log/experiment_state/data'].to_numpy()
            experiment_state = experiment_state[~np.isnan(experiment_state)]

            if 5 in experiment_state or 4 not in experiment_state:
                continue

            if '/log/encounters/data[0]' in df.columns:
                enc_col = df['/log/encounters/data[0]'].to_numpy()
                enc_col = enc_col[~np.isnan(enc_col)]
                enc = int(enc_col[0]) if len(enc_col) > 0 else get_encounter_type(f)
            else:
                enc = get_encounter_type(f)

            if enc != 1:
                continue

            time = df['__time'].to_numpy()

            if technique == 'pacSTL':
                h_high, h_low = [], []
                exp_time_high = []

                for i, h in enumerate(df['/log/robustness/head_on/high/data'].to_numpy()):
                    if not math.isnan(h):
                        h_high.append(h)
                        exp_time_high.append(time[i])

                h_low_tmp = []
                for i, h in enumerate(df['/log/robustness/head_on/low/data'].to_numpy()):
                    if not math.isnan(h):
                        h_low_tmp.append(h)

                if not exp_time_high:
                    continue

                # Truncate both to same length
                min_len = min(len(h_high), len(h_low_tmp))
                h_high = h_high[:min_len]
                h_low  = h_low_tmp[:min_len]
                rel = [t - exp_time_high[0] for t in exp_time_high[:min_len]]

                robustness_headon_high.append(h_high)
                robustness_headon_low.append(h_low)
                times_headon_high.append(rel)

            else:
                h_ho = []
                exp_time = []
                for i, h in enumerate(df['/log/robustness/head_on/high/data'].to_numpy()):
                    if not math.isnan(h):
                        h_ho.append(h)
                        exp_time.append(time[i])
                if not exp_time:
                    continue
                rel = [t - exp_time[0] for t in exp_time]
                robustness_headon_single.append(h_ho)
                times_headon_single.append(rel)

        # ---- pacSTL: one CSV with time, max_high, min_low (same length guaranteed) ----
        if technique == 'pacSTL' and robustness_headon_high:
            min_len = min(len(r) for r in robustness_headon_high)
            t = np.array(times_headon_high[0][:min_len])
            t = t - t[0]
            max_high = np.max([r[:min_len] for r in robustness_headon_high], axis=0)
            min_low  = np.min([r[:min_len] for r in robustness_headon_low],  axis=0)

            fname = f'mm_pacSTL_{condition}.csv'
            pd.DataFrame({'time': t, 'max_high': max_high, 'min_low': min_low}).to_csv(fname, index=False)
            print(f"Saved {fname}  ({len(t)} rows)")

        # ---- STL / TCPA: one CSV with time, max_ho ----
        if technique in ('STL', 'TCPA') and robustness_headon_single:
            min_len = min(len(r) for r in robustness_headon_single)
            t = np.array(times_headon_single[0][:min_len])
            t = t - t[0]
            max_ho = np.max([r[:min_len] for r in robustness_headon_single], axis=0)

            fname = f'mm_{technique}_{condition}.csv'
            pd.DataFrame({'time': t, 'max_ho': max_ho}).to_csv(fname, index=False)
            print(f"Saved {fname}  ({len(t)} rows)")

print("\nDone. Files written:")
for c in ['waves', 'no_waves']:
    for tech in ['pacSTL', 'STL', 'TCPA']:
        print(f"  mm_{tech}_{c}.csv")