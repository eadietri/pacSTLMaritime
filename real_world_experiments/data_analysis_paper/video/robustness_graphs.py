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

The line is drawn blue while the signal is below zero and red while it is
at or above zero, with a solid black horizontal line marking y = 0 so
crossings are easy to spot.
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
from matplotlib.collections import LineCollection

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

COLOR_BELOW_ZERO = "#1f77ff"  # blue, used when y < 0
COLOR_ABOVE_ZERO = "#d62728"  # red, used when y >= 0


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


def segment_colors(y):
    """Color each line segment (between consecutive points) blue up until
    the first time the signal reaches zero or above, then red for every
    segment from that point on (it stays red even if the signal later dips
    back below zero)."""
    above = np.flatnonzero(y >= 0)
    n_segments = len(y) - 1
    colors = np.full(n_segments, COLOR_BELOW_ZERO, dtype=object)
    if above.size > 0:
        cross_idx = above[0]  # index of first point with y >= 0
        colors[cross_idx:] = COLOR_ABOVE_ZERO
    return colors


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

    # Precompute all segments + their colors once. Colors are blue until the
    # first zero-crossing, then red for the rest of the trace.
    points = np.column_stack([t_rel, y])
    all_segments = np.stack([points[:-1], points[1:]], axis=1)  # (n-1, 2, 2)
    all_colors = segment_colors(y)
    above = np.flatnonzero(y >= 0)
    cross_idx = above[0] if above.size > 0 else None

    fig, ax = plt.subplots(figsize=(9, 5))

    # Zero line, drawn once, solid black.
    ax.axhline(0, color="black", linewidth=1.5, zorder=1)

    line_collection = LineCollection([], linewidths=1.5, zorder=2)
    ax.add_collection(line_collection)
    point, = ax.plot([], [], 'o', markersize=5, zorder=3)

    ax.set_xlim(t_rel.min(), t_rel.max())
    pad = 0.05 * ((y.max() - y.min()) or 1)
    ax.set_ylim(min(y.min(), 0) - pad, max(y.max(), 0) + pad)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("$\overline{h}$")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()

    def init():
        line_collection.set_segments([])
        point.set_data([], [])
        return line_collection, point

    def update(frame):
        lo = 0 if tail is None else max(0, frame - tail)
        # segments run between consecutive points, so segment index i
        # connects points i and i+1; include segments in [lo, frame).
        seg_lo = lo
        seg_hi = max(lo, frame)  # exclusive upper bound into all_segments
        segs = all_segments[seg_lo:seg_hi]
        cols = all_colors[seg_lo:seg_hi]
        line_collection.set_segments(segs)
        line_collection.set_color(cols)

        cur_color = (COLOR_ABOVE_ZERO if cross_idx is not None and frame >= cross_idx
                     else COLOR_BELOW_ZERO)
        point.set_data([t_rel[frame]], [y[frame]])
        point.set_color(cur_color)
        return line_collection, point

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