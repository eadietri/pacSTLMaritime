#!/usr/bin/env python3
"""
Create an animated video of the '/log/robustness/head_on/high/data' signal
over time, for one or more CSV files.

Usage:
    python animate_robustness.py file1.csv file2.csv
    python animate_robustness.py --glob "data/*.csv"
    python animate_robustness.py                       # uses *.csv next to this script

Each input CSV produces one output video (MP4 via ffmpeg, falls back to a
GIF via Pillow if ffmpeg is not installed), named after the input file.
"""

import os
import sys
import glob
import shutil
import argparse

import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")  # render to file, no display needed
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter, PillowWriter, FuncAnimation

plt.rcParams["text.usetex"]=True
plt.rcParams["font.family"]= "STIXGeneral"
plt.rcParams['font.size'] = 16

COLUMNS_TO_READ = [
    '__time',
    '/log/experiment_state/data',
    '/log/robustness/crossing/high/data',
    '/log/robustness/crossing/low/data',
    '/log/robustness/head_on/high/data',
    '/log/robustness/head_on/low/data',
    '/log/encounters/data[0]',
]

TARGET_COLUMN = '/log/robustness/head_on/high/data'


def ffmpeg_available():
    """True if a usable ffmpeg binary is found, either on PATH or via the
    pip-installable `imageio-ffmpeg` package (which bundles a static binary
    and needs no system install)."""
    if shutil.which("ffmpeg") is not None:
        return True
    try:
        import imageio_ffmpeg
        import matplotlib
        matplotlib.rcParams['animation.ffmpeg_path'] = imageio_ffmpeg.get_ffmpeg_exe()
        return True
    except ImportError:
        return False


def animate_csv(csv_path, output_dir, fps=30, tail=None, dpi=120, speed=1.0):
    """Render an animation of TARGET_COLUMN vs __time for one CSV file.

    Frames are resampled to a fixed fps over the real elapsed time span of
    the data (t_rel[-1] seconds), so video playback duration matches real
    time (scaled by `speed`), regardless of how many rows are in the CSV.
    """
    df = pd.read_csv(csv_path, usecols=lambda c: c in COLUMNS_TO_READ)

    if TARGET_COLUMN not in df.columns:
        print(f"[skip] {csv_path}: column '{TARGET_COLUMN}' not found")
        return

    df = df.dropna(subset=['__time', TARGET_COLUMN]).reset_index(drop=True)
    if df.empty:
        print(f"[skip] {csv_path}: no data after dropping NaNs")
        return

    t_raw = df['__time'].to_numpy()
    y_raw = df[TARGET_COLUMN].to_numpy()
    t_rel_raw = t_raw - t_raw[0]  # relative time (assumes __time is in seconds)

    duration = t_rel_raw[-1]
    if duration <= 0:
        print(f"[skip] {csv_path}: zero-length time span")
        return

    # Resample onto a fixed-fps grid covering the real time span, so video
    # length = duration / speed, independent of the raw row count/spacing.
    n_frames = max(2, int(round(duration * fps / speed)))
    t_rel = np.linspace(0, duration, n_frames)
    y = np.interp(t_rel, t_rel_raw, y_raw)

    fig, ax = plt.subplots(figsize=(9, 5))
    line, = ax.plot([], [], lw=1.5, color="#d62728")
    point, = ax.plot([], [], 'o', color="#d62728", markersize=5)

    ax.set_xlim(t_rel.min(), t_rel.max())
    pad = 0.05 * ((y.max() - y.min()) or 1)
    ax.set_ylim(y.min() - pad, y.max() + pad)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("$\overline{h}$")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()

    def init():
        line.set_data([], [])
        point.set_data([], [])
        return line, point

    def update(frame):
        lo = 0 if tail is None else max(0, frame - tail)
        line.set_data(t_rel[lo:frame + 1], y[lo:frame + 1])
        point.set_data([t_rel[frame]], [y[frame]])
        return line, point

    anim = FuncAnimation(
        fig, update, frames=n_frames, init_func=init,
        interval=1000 / fps, blit=True,
    )

    base = os.path.splitext(os.path.basename(csv_path))[0]
    os.makedirs(output_dir, exist_ok=True)

    if ffmpeg_available():
        out_path = os.path.join(output_dir, f"{base}_head_on_high.mp4")
        writer = FFMpegWriter(fps=fps, bitrate=1800)
    else:
        out_path = os.path.join(output_dir, f"{base}_head_on_high.gif")
        writer = PillowWriter(fps=fps)
        print("[info] ffmpeg not found on PATH, falling back to GIF output")

    anim.save(out_path, writer=writer, dpi=dpi)
    plt.close(fig)
    print(f"[done] wrote {out_path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csvs", nargs="*", help="CSV file paths")
    parser.add_argument("--glob", help="glob pattern for CSV files, e.g. 'data/*.csv'")
    parser.add_argument("--output-dir", default="videos", help="where to save videos")
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--tail", type=int, default=None,
                         help="only draw the last N points (rolling window); "
                              "default shows the full history each frame")
    parser.add_argument("--speed", type=float, default=1.0,
                         help="playback speed multiplier relative to real time "
                              "(1.0 = real time, 2.0 = 2x speed, 0.5 = half speed)")
    args = parser.parse_args()

    csv_paths = list(args.csvs)
    if args.glob:
        csv_paths.extend(sorted(glob.glob(args.glob)))

    if not csv_paths:
        script_directory = os.path.dirname(os.path.abspath(__file__))
        csv_paths = sorted(glob.glob(os.path.join(script_directory, "*.csv")))

    if not csv_paths:
        print("No CSV files found. Pass paths, use --glob, or place CSVs next to this script.")
        sys.exit(1)

    for csv_path in csv_paths:
        animate_csv(csv_path, args.output_dir, fps=args.fps, tail=args.tail, speed=args.speed)


if __name__ == "__main__":
    main()