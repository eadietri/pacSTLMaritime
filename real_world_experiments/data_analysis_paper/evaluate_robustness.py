import pandas as pd
import os
import math
import numpy as np
import matplotlib.pyplot as plt
import glob
from scipy.signal import savgol_filter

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

fig_ho, ax_ho = plt.subplots()
fig_cr, ax_cr = plt.subplots()
fig_mm, ax_mm = plt.subplots()

colors = {
        ('pacSTL',   'waves'):    'pink',
        ('pacSTL',   'no_waves'): 'lightgreen',
        ('STL', 'waves'):    'lightblue',
        ('STL', 'no_waves'): 'lightyellow',
        ('TCPA', 'waves'):    'plum',
        ('TCPA', 'no_waves'): 'peachpuff',
    }

def smooth(data, window=11, poly=3):
    w = min(window, len(data))
    if w % 2 == 0:  # must be odd
        w -= 1
    if w <= poly:   # window must be larger than poly order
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
        if technique == 'pacSTL':
            if condition == 'waves':
                colorpac='pink'
            elif condition == 'no_waves':
                colorpac='lightgreen'
        elif technique == 'STL':
            if condition == 'waves':
                color='lightblue'
                line_style='--'
            elif condition == 'no_waves':
                color='lightblue'
                line_style=None
        elif technique == 'TCPA':
            if condition == 'waves':
                color='plum'
                line_style='--'
            elif condition == 'no_waves':
                color='plum'
                line_style=None

        if technique == 'STL' or technique == 'TCPA':
            robustness_headon_stl= []
            robustness_headon_tcpa = []
            times_headon_stl = []
            times_headon_tcpa = []

            robustness_crossing_stl = []
            robustness_crossing_tcpa = []
            times_crossing_stl = []
            times_crossing_tcpa = []

            times_to_mnanuevers_stl = []
            times_to_mnanuevers_tcpa = []

            for f in input_files:
                print(f)
                all_columns = pd.read_csv(f, nrows=0).columns.tolist()
                cols_to_use = [c for c in columns_to_read if c in all_columns]
                df = pd.read_csv(f, usecols=cols_to_use)

                experiment_state = df['/log/experiment_state/data'].to_numpy()
                experiment_state = experiment_state[~np.isnan(experiment_state)]

                ## ensure the experiment was successful
                if 5 in experiment_state:
                    print(f, "-- failed experiment")
                    print(experiment_state)
                elif 4 in experiment_state:
                    print(f, "-- successful experiment !")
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
                        if s == 2 and not(first_run):
                            print(k)
                            start_time = time[k]
                            first_run = True


                    if enc == 1:
                        print("head on")
                        h_ho = []
                        experiment_time = []

                        i = 0
                        first_pos_h = False
                        for h in df['/log/robustness/head_on/high/data'].to_numpy():
                            i += 1
                            if not (math.isnan(h)):
                                h_ho.append(h)
                                if h >= 0 and not(first_pos_h):
                                    first_pos_h = True
                                    time_to_mnanuever = time[i] - start_time
                                    if technique == 'STL':
                                        times_to_mnanuevers_stl.append(time_to_mnanuever)
                                    elif technique == 'TCPA':   
                                        times_to_mnanuevers_tcpa.append(time_to_mnanuever)
                                experiment_time.append(time[i])

                        relative_time = [t - experiment_time[0] for t in experiment_time]
                        
                        if technique == 'STL':
                            robustness_headon_stl.append(h_ho)
                            times_headon_stl.append(relative_time)
                        elif technique == 'TCPA':
                            robustness_headon_tcpa.append(h_ho)
                            times_headon_tcpa.append(relative_time)


                    if enc == 2:
                        print("crossing")

                        h_cr = []
                        experiment_time = []

                        i = 0
                        first_pos_h = False
                        for h in df['/log/robustness/crossing/high/data'].to_numpy():
                            i += 1
                            if not (math.isnan(h)):
                                h_cr.append(h)
                                if h >= 0 and not(first_pos_h):
                                    first_pos_h = True
                                    time_to_mnanuever = time[i] - start_time
                                    times_to_mnanuevers.append(time_to_mnanuever)
                                experiment_time.append(time[i])


                        relative_time = [t - experiment_time[0] for t in experiment_time]

                        if technique == 'STL':
                            robustness_crossing_stl.append(h_cr)
                            times_crossing_stl.append(relative_time)
                        elif technique == 'TCPA':
                            robustness_crossing_tcpa.append(h_cr)
                            times_crossing_tcpa.append(relative_time)
            if technique == 'STL':
                rob_ho  = robustness_headon_stl
                times_ho = times_headon_stl
                rob_cr  = robustness_crossing_stl
                times_cr = times_crossing_stl
            else:
                rob_ho  = robustness_headon_tcpa
                times_ho = times_headon_tcpa
                rob_cr  = robustness_crossing_tcpa
                times_cr = times_crossing_tcpa

            if rob_ho:
                min_len = min(len(r) for r in rob_ho)
                t = times_ho[0][:min_len]
                max_ho = np.max([r[:min_len] for r in rob_ho], axis=0)
                ax_mm.plot(t, max_ho, color=color, linewidth=2, linestyle=line_style)
   
        elif technique == 'pacSTL':
            robustness_headon_low = []
            robustness_headon_high = []
            times_headon_low = []
            times_headon_high = []

            robustness_crossing_low = []
            robustness_crossing_high = []
            times_crossing_low = []
            times_crossing_high = []

            times_to_mnanuevers = []

            for f in input_files:
                print(f)
                all_columns = pd.read_csv(f, nrows=0).columns.tolist()
                cols_to_use = [c for c in columns_to_read if c in all_columns]
                df = pd.read_csv(f, usecols=cols_to_use)

                experiment_state = df['/log/experiment_state/data'].to_numpy()
                experiment_state = experiment_state[~np.isnan(experiment_state)]

                ## ensure the experiment was successful
                if 5 in experiment_state:
                    print(f, "-- failed experiment")
                    print(experiment_state)
                elif 4 in experiment_state:
                    print(f, "-- successful experiment !")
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
                        if s == 2 and not(first_run):
                            print(k)
                            start_time = time[k]
                            first_run = True


                    if enc == 1:
                        print("head on")
                        h_high_ho = []
                        h_low_ho = []
                        experiment_time_high = []
                        experiment_time_low = []

                        i = 0
                        first_pos_h = False
                        for h in df['/log/robustness/head_on/high/data'].to_numpy():
                            i += 1
                            if not (math.isnan(h)):
                                h_high_ho.append(h)
                                if h >= 0 and not(first_pos_h):
                                    first_pos_h = True
                                    time_to_mnanuever = time[i] - start_time
                                    times_to_mnanuevers.append(time_to_mnanuever)
                                experiment_time_high.append(time[i])

                        j = 0
                        for h in df['/log/robustness/head_on/low/data'].to_numpy():
                            j += 1
                            if not (math.isnan(h)):
                                h_low_ho.append(h)
                                experiment_time_low.append(time[j])


                        relative_time_high = [t - experiment_time_high[0] for t in experiment_time_high]
                        relative_time_low = [t - experiment_time_low[0] for t in experiment_time_low]

                                
                        # ax_ho.plot(relative_time_high, h_high_ho, color='blue')
                        # ax_ho.plot(relative_time_low, h_low_ho, color='orange')
                        
                        robustness_headon_high.append(h_high_ho)
                        robustness_headon_low.append(h_low_ho)
                        times_headon_high.append(relative_time_high)
                        times_headon_low.append(relative_time_low)


                    if enc == 2:
                        print("crossing")

                        h_high_cr = []
                        h_low_cr = []
                        experiment_time_high = []
                        experiment_time_low = []

                        i = 0
                        first_pos_h = False
                        for h in df['/log/robustness/crossing/high/data'].to_numpy():
                            i += 1
                            if not (math.isnan(h)):
                                h_high_cr.append(h)
                                if h >= 0 and not(first_pos_h):
                                    first_pos_h = True
                                    time_to_mnanuever = time[i] - start_time
                                    times_to_mnanuevers.append(time_to_mnanuever)
                                experiment_time_high.append(time[i])

                        j = 0
                        for h in df['/log/robustness/crossing/low/data'].to_numpy():
                            j += 1
                            if not (math.isnan(h)):
                                h_low_cr.append(h)
                                experiment_time_low.append(time[j])


                        relative_time_high = [t - experiment_time_high[0] for t in experiment_time_high]
                        relative_time_low = [t - experiment_time_low[0] for t in experiment_time_low]


                        # ax_cr.plot(relative_time_high, h_high_cr, color='blue')
                        # ax_cr.plot(relative_time_low, h_low_cr, color='orange')
                        
                        robustness_crossing_high.append(h_high_cr)
                        robustness_crossing_low.append(h_low_cr)
                        times_crossing_high.append(relative_time_high)
                        times_crossing_low.append(relative_time_low)        

            print(times_to_mnanuevers)

        if robustness_headon_high:
            min_len_high = min(len(r) for r in robustness_headon_high)
            min_len_low  = min(len(r) for r in robustness_headon_low)

            avg_high_ho = np.mean([r[:min_len_high] for r in robustness_headon_high], axis=0)
            avg_low_ho  = np.mean([r[:min_len_low]  for r in robustness_headon_low],  axis=0)
            std_high_ho = np.std([r[:min_len_high]  for r in robustness_headon_high], axis=0)
            std_low_ho  = np.std([r[:min_len_low]   for r in robustness_headon_low],  axis=0)

            min_len = min(min_len_high, min_len_low)
            t_ho = times_headon_high[0][:min_len]

            min_len = min(min_len_high, min_len_low)
            t = times_headon_high[0][:min_len]

            max_high = np.max([r[:min_len_high] for r in robustness_headon_high], axis=0)
            min_low  = np.min([r[:min_len_low]  for r in robustness_headon_low],  axis=0)

            ax_mm.plot(t, max_high[:min_len], color=colorpac, linewidth=2,               label=f'{condition} Max High')
            ax_mm.plot(t, min_low[:min_len],  color=colorpac, linewidth=2, label=f'{condition} Min Low')
            ax_mm.fill_between(t, min_low[:min_len], max_high[:min_len], color=colorpac, alpha=0.15)

            s_high = smooth(avg_high_ho[:min_len])
            s_low  = smooth(avg_low_ho[:min_len])
            s_std_high = smooth(std_high_ho[:min_len])
            s_std_low  = smooth(std_low_ho[:min_len])

            # NOT SMOOTHED
            # ax_ho.plot(t_ho, avg_high_ho[:min_len], color=color, linewidth=2, label=f'{condition} High')
            # ax_ho.plot(t_ho, avg_low_ho[:min_len],  color=color, linewidth=2, label=f'{condition} Low')
            # ax_ho.fill_between(t_ho, avg_low_ho[:min_len], avg_high_ho[:min_len], color=color, alpha=0.3)
            # ax_ho.fill_between(t_ho, avg_high_ho[:min_len] - std_high_ho[:min_len], avg_high_ho[:min_len] + std_high_ho[:min_len], color=color, alpha=0.15)
            # ax_ho.fill_between(t_ho, avg_low_ho[:min_len]  - std_low_ho[:min_len],  avg_low_ho[:min_len]  + std_low_ho[:min_len],  color=color, alpha=0.15)
            # ax_ho.legend()

            # SMOOTHED
            # ax_ho.plot(t_ho, s_high, color=color, linewidth=1.5, alpha=0.5, label=f'{condition} High')
            # ax_ho.plot(t_ho, s_low,  color=color, linewidth=1.5, alpha=0.5, label=f'{condition} Low')
            ax_ho.fill_between(t_ho, s_low, s_high, color=colorpac, alpha=0.3)
            ax_ho.plot(t_ho, s_high + s_std_high, color=colorpac, linewidth=2)
            ax_ho.plot(t_ho, s_low  - s_std_low,  color=colorpac, linewidth=2)
            ax_ho.fill_between(t_ho, s_high, s_high + s_std_high, color=colorpac, alpha=0.15)
            ax_ho.fill_between(t_ho, s_low  - s_std_low,  s_low,  color=colorpac, alpha=0.15)
            ax_ho.legend()




        if robustness_crossing_high:
            min_len_high = min(len(r) for r in robustness_crossing_high)
            min_len_low  = min(len(r) for r in robustness_crossing_low)

            avg_high_cr = np.mean([r[:min_len_high] for r in robustness_crossing_high], axis=0)
            avg_low_cr  = np.mean([r[:min_len_low]  for r in robustness_crossing_low],  axis=0)
            std_high_cr = np.std([r[:min_len_high]  for r in robustness_crossing_high], axis=0)
            std_low_cr  = np.std([r[:min_len_low]   for r in robustness_crossing_low],  axis=0)

            min_len = min(min_len_high, min_len_low)
            t_cr = times_crossing_high[0][:min_len]

            s_high = smooth(avg_high_cr[:min_len])
            s_low  = smooth(avg_low_cr[:min_len])
            s_std_high = smooth(std_high_cr[:min_len])
            s_std_low  = smooth(std_low_cr[:min_len])

            # NOT SMOOTHED
            # ax_cr.plot(t_cr, avg_high_cr[:min_len], color=color, linewidth=2, label=f'{condition} High')
            # ax_cr.plot(t_cr, avg_low_cr[:min_len],  color=color, linewidth=2, linestyle='--', label=f'{condition} Low')
            # ax_cr.fill_between(t_cr, avg_low_cr[:min_len], avg_high_cr[:min_len], color=color, alpha=0.3)
            # ax_cr.fill_between(t_cr, avg_high_cr[:min_len] - std_high_cr[:min_len], avg_high_cr[:min_len] + std_high_cr[:min_len], color=color, alpha=0.15)
            # ax_cr.fill_between(t_cr, avg_low_cr[:min_len]  - std_low_cr[:min_len],  avg_low_cr[:min_len]  + std_low_cr[:min_len],  color=color, alpha=0.15)
            # ax_cr.legend()

            # SMOOTHED
            # ax_cr.plot(t_cr, s_high, color=color, linewidth=2, label=f'{condition} High')
            # ax_cr.plot(t_cr, s_low,  color=color, linewidth=2, label=f'{condition} Low')
            ax_cr.fill_between(t_cr, s_low, s_high, color=colorpac, alpha=0.3)
            ax_cr.plot(t_cr, s_high + s_std_high, color=colorpac, linewidth=2)
            ax_cr.plot(t_cr, s_low  - s_std_low,  color=colorpac, linewidth=2)
            ax_cr.fill_between(t_cr, s_high, s_high + s_std_high, color=colorpac, alpha=0.15)
            ax_cr.fill_between(t_cr, s_low  - s_std_low,  s_low,  color=colorpac, alpha=0.15)
            ax_cr.legend()

ax_mm.axhline(y=0, color='black', linewidth=1)
ax_mm.set_xlabel('Time')
ax_mm.set_ylabel('Robustness')
ax_mm.set_title('Head-On Max High / Min Low Robustness')

ax_ho.set_xlabel('Time')
ax_ho.set_ylabel('Robustness')
ax_ho.set_title('Head-On Robustness Over Time')

ax_cr.set_xlabel('Time')
ax_cr.set_ylabel('Robustness')
ax_cr.set_title('Crossing Robustness Over Time')

ax_ho.axhline(y=0, color='black', linewidth=1)
ax_cr.axhline(y=0, color='black', linewidth=1)
plt.show()



