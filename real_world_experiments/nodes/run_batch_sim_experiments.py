#!/usr/bin/env python3

"""
Batch experiment orchestrator for estl_vessel_experiments (refactored).

What this node does:
- Discovers launch files prefixed with 'exp_' (both XML and Python launches).
- Runs each discovered launch file multiple times (configurable repetitions).
- Waits for explicit DONE/FAILED on log/experiment_state (std_msgs/Int32)
    or for the ros2 launch process to exit, with a hard timeout per run.
- Starts/stops ros2 bag recording per run and saves per-run launch logs.

Notes:
- Ensure your ROS 2 environment is sourced before running.
- You can run via: ros2 run estl_vessel_experiments run_batch_sim_experiments.py
    Or directly: python3 run_batch_sim_experiments.py --help
"""

from __future__ import annotations

import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
import argparse
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
## Note: No filesystem discovery is needed; we construct launch filenames.


# Experiment state values published by real_vessel_experiments/nodes/ros_logger.py
STATE_INITIALIZING = 1
STATE_RUNNING = 2
STATE_MANEUVERING = 3
STATE_DONE = 4
STATE_FAILED = 5
STATE_CLEANUP = 6


@dataclass(frozen=True)
class OrchestratorConfig:
    # Launch discovery
    # By default, look for launch files whose basename starts with 'exp_'
    launch_prefixes: Sequence[str] = ("exp_",)
    # Number of times to run each discovered launch file
    number_of_runs_per_exp: int = 1
    # Timing
    experiment_timeout_sec: float = 5 * 60  # per run
    shutdown_grace_sec: float = 30  # for SIGINT before escalating
    sleep_between_runs_sec: float = 30

    # Retries
    max_timeout_retries: int = 10
    max_failed_retries: int = 10

    # Misc
    package_name: str = "estl_vessel_experiments"
    data_dir_root: str = os.path.expanduser("~/batch_experiments_data")
    # Fast DDS cleanup
    clean_fastdds_shm: bool = True
    fastdds_clean_timeout_sec: float = 10.0
    fastdds_binary: str = "fastdds"
    # Stop behavior
    launch_sigint_retries: int = 10
    launch_sigint_interval_sec: float = 5.0


@dataclass(frozen=True)
class ExperimentTask:
    launch_file: str  # e.g., "exp_my_experiment.launch.xml" (relative to package share)
    repetition: int   # 1..number_of_runs_per_exp


def _normalize_launch_arg(rel_path: str) -> str:
    """Normalize discovered launch file path for `ros2 launch <pkg> <file>`.

    When discovery starts at a package share directory, discovered files are often
    returned as "launch/<name>.launch.xml". The ROS 2 CLI expects the filename
    (or a path relative to the package's launch directory), so we strip a leading
    "launch/" segment when present.
    """
    normalized = rel_path.replace("\\", "/")
    if normalized.startswith("launch/"):
        return normalized[len("launch/"):]
    return normalized


def _start_process(
    cmd: Sequence[str],
    *,
    logger: Node,
    name: str,
    tail_output: bool = False,
    tail_lines: int = 50,
) -> subprocess.Popen:
    """Start a subprocess in a new process group and optionally tail some output."""
    logger.get_logger().info(f"Starting {name}: " + " ".join(cmd))
    proc = subprocess.Popen(
        list(cmd),
        preexec_fn=os.setsid,  # start new process group (Unix)
        stdout=subprocess.PIPE if tail_output else subprocess.DEVNULL,
        stderr=subprocess.STDOUT,
        bufsize=1,
        universal_newlines=True,
    )
    if tail_output:
        threading.Thread(
            target=_tail_process_output,
            args=(logger, name, proc, tail_lines),
            daemon=True,
        ).start()
    return proc


def _tail_process_output(logger: Node, name: str, proc: subprocess.Popen, max_lines: int = 50) -> None:
    try:
        for i, line in enumerate(proc.stdout or []):
            if i >= max_lines:
                break
            line = (line or "").rstrip()
            if line:
                logger.get_logger().info(f"[{name}] {line}")
    except Exception:
        pass


def _stop_process(
    proc: Optional[subprocess.Popen],
    *,
    logger: Node,
    name: str,
    grace_sec: float,
    repeat_sigint: int = 1,
    sigint_interval_sec: float = 0.5,
) -> None:
    """Gracefully stop a process.

    Sequence:
    - Send SIGINT up to repeat_sigint times, waiting grace_sec on the first send and
      sigint_interval_sec between subsequent sends. If process exits, return.
    - Send SIGTERM and wait up to 5s.
    - Send SIGKILL as last resort.
    """
    if proc is None:
        return
    if proc.poll() is not None:
        return

    try:
        pgid = os.getpgid(proc.pid)
    except Exception:
        pgid = None

    log = logger.get_logger()
    # First SIGINT
    log.info(f"Stopping {name} (SIGINT)...")
    try:
        if pgid is not None:
            os.killpg(pgid, signal.SIGINT)
        else:
            proc.send_signal(signal.SIGINT)
    except ProcessLookupError:
        return
    except Exception:
        pass

    try:
        proc.wait(timeout=grace_sec)
        return
    except subprocess.TimeoutExpired:
        pass

    # Additional SIGINT attempts if configured
    if repeat_sigint > 1:
        for i in range(2, repeat_sigint + 1):
            if proc.poll() is not None:
                return
            log.warn(f"{name} still running; sending additional SIGINT ({i}/{repeat_sigint})...")
            try:
                if pgid is not None:
                    os.killpg(pgid, signal.SIGINT)
                else:
                    proc.send_signal(signal.SIGINT)
            except ProcessLookupError:
                return
            except Exception:
                pass
            # Short wait between repeated SIGINTs
            try:
                proc.wait(timeout=sigint_interval_sec)
                return
            except subprocess.TimeoutExpired:
                continue

    log.warn(f"{name} did not exit after SIGINT; sending SIGTERM...")
    try:
        if pgid is not None:
            os.killpg(pgid, signal.SIGTERM)
        else:
            proc.terminate()
        proc.wait(timeout=5)
        return
    except subprocess.TimeoutExpired:
        log.error(f"Force killing {name} (SIGKILL)")
        try:
            if pgid is not None:
                os.killpg(pgid, signal.SIGKILL)
            else:
                proc.kill()
        except Exception:
            pass
    except Exception:
        pass


class BatchOrchestrator(Node):
    def __init__(self, config: OrchestratorConfig | None = None) -> None:
        super().__init__("batch_experiment_orchestrator")

        # Config
        self._cfg = config or OrchestratorConfig()

        # Subscribe to experiment state topic (both relative and absolute, for safety)
        self._state_sub_rel = self.create_subscription(
            Int32, "log/experiment_state", self._on_state, 10
        )
        self._state_sub_abs = self.create_subscription(
            Int32, "/log/experiment_state", self._on_state, 10
        )

        self._state_lock = threading.Lock()
        self._current_state: Optional[int] = None
        self._seen_running: bool = False
        self._experiment_done_evt = threading.Event()
        self._run_start_time: float = 0.0
        self._stop_event = threading.Event()
        self._current_proc: Optional[subprocess.Popen] = None
        self._bag_proc: Optional[subprocess.Popen] = None
        # Last end state recorded when experiment finishes (DONE/FAILED)
        self._last_end_state = None

        # Base directory in HOME for batch experiment bags
        run_stamp = time.strftime("%Y%m%d_%H%M%S")
        self._data_dir = os.path.join(self._cfg.data_dir_root, run_stamp)
        os.makedirs(self._data_dir, exist_ok=True)
        self.get_logger().info(f"Bag files will be recorded under: {self._data_dir}")

        # Prepare experiment plan
        self._tasks = self._build_tasks()

        # Orchestration loop in background thread to avoid blocking ROS spin
        self._orchestrator_thread = threading.Thread(target=self._run_loop, daemon=True)
        self._orchestrator_thread.start()
        # Internal flag to avoid spamming warnings if fastdds is unavailable
        self._fastdds_warned_missing = False

    def _build_tasks(self) -> List[ExperimentTask]:
        # Discover launch files in the package share directory whose basenames
        # start with any of the configured prefixes (default: 'exp_') and that
        # end with either '.launch.xml' or '.py'. We store the path relative to
        # the package share so `ros2 launch <pkg> <relpath>` can be used.
        candidates: List[str] = []
        try:
            from ament_index_python.packages import get_package_share_directory

            pkg_share = get_package_share_directory(self._cfg.package_name)
            for root, _dirs, files in os.walk(pkg_share):
                for f in files:
                    if any(f.startswith(pref) for pref in self._cfg.launch_prefixes) and (
                        f.endswith(".launch.py")
                    ):
                        full = os.path.join(root, f)
                        rel = os.path.relpath(full, pkg_share)
                        candidates.append(_normalize_launch_arg(rel))
        except Exception:
            # Fallback: try current working directory
            for root, _dirs, files in os.walk(os.getcwd()):
                for f in files:
                    if any(f.startswith(pref) for pref in self._cfg.launch_prefixes) and (
                        f.endswith(".launch.py")
                    ):
                        full = os.path.join(root, f)
                        rel = os.path.relpath(full, os.getcwd())
                        candidates.append(_normalize_launch_arg(rel))

        # Remove duplicates and sort for deterministic order
        candidates = sorted(list(dict.fromkeys(candidates)))

        tasks: List[ExperimentTask] = []
        for name in candidates:
            for rep in range(1, self._cfg.number_of_runs_per_exp + 1):
                tasks.append(ExperimentTask(launch_file=name, repetition=rep))

        self.get_logger().info(f"Planned {len(tasks)} runs across {len(candidates)} launch files: " + ", ".join(candidates))
        return tasks

    def _on_state(self, msg: Int32) -> None:
        with self._state_lock:
            self._current_state = int(msg.data)
            if self._current_state in (STATE_RUNNING, STATE_MANEUVERING):
                self._seen_running = True

            # Only treat DONE/FAILED as terminal once we've seen RUNNING/MANEUVERING for this run
            if self._current_state in (STATE_DONE, STATE_FAILED):
                # Record the end state so the orchestrator can decide to retry on failure
                self._last_end_state = self._current_state
                if self._seen_running:
                    self._experiment_done_evt.set()

    def _reset_state_tracking(self) -> None:
        with self._state_lock:
            self._current_state = None
            self._seen_running = False
            self._experiment_done_evt.clear()
            self._run_start_time = time.time()
            self._last_end_state = None

    def _run_loop(self) -> None:
        try:
            for idx, task in enumerate(self._tasks, start=1):
                if self._stop_event.is_set():
                    break
                desc = f"[{idx}/{len(self._tasks)}] {task.launch_file} (rep {task.repetition})"
                self.get_logger().info(f"Starting {desc}")

                # Attempt loops with separate counters for timeout and FAILED end states
                timeout_retries = 0
                failed_retries = 0
                while True:
                    if self._stop_event.is_set():
                        break

                    # Start ros2 bag recording 5 seconds before launching the experiment
                    self._start_bag_recording(task.launch_file)
                    if self._stop_event.wait(5.0):
                        # Interrupted before launch
                        self._stop_bag_recording()
                        break

                    # Reset tracking before launch to catch early FAILED/DONE from this run
                    self._reset_state_tracking()
                    # Launch the experiment
                    proc = self._start_launch(task.launch_file, task.repetition)

                    # Wait until done or timeout or process exits
                    completed, timed_out = self._wait_for_completion(proc, self._cfg.experiment_timeout_sec)

                    # Stop bag recording immediately when experiment completes/terminates
                    self._stop_bag_recording()

                    # Ensure process is stopped between runs
                    self._stop_launch(proc)

                    if completed:
                        # Determine end state for logging and retry decision
                        end_state = self._last_end_state
                        # If process exited with non-zero and we didn't see a terminal flag, treat as FAILED
                        try:
                            ret_code = proc.poll()
                        except Exception:
                            ret_code = None
                        premature_exit = end_state is None and ret_code is not None
                        if premature_exit and (ret_code != 0):
                            end_state = STATE_FAILED
                        if end_state == STATE_FAILED:
                            self.get_logger().warn(f"{desc} ended with FAILED state")
                            if failed_retries < self._cfg.max_failed_retries:
                                failed_retries += 1
                                self.get_logger().info(
                                    f"Retrying due to FAILED (attempt {failed_retries}/{self._cfg.max_failed_retries}) for {desc}")
                                self._maybe_clean_fastdds_shm()
                                if self._stop_event.wait(self._cfg.sleep_between_runs_sec):
                                    break
                                continue
                            else:
                                self.get_logger().warn(
                                    f"Max FAILED retries reached for {desc}; proceeding to next")
                        elif end_state == STATE_DONE:
                            self.get_logger().info(f"Completed successfully: {desc}")
                        else:
                            self.get_logger().warn(
                                f"{desc} exited before publishing DONE/FAILED; treating as premature failure"
                            )
                            if premature_exit and failed_retries < self._cfg.max_failed_retries:
                                failed_retries += 1
                                self.get_logger().info(
                                    f"Retrying due to premature exit (attempt {failed_retries}/{self._cfg.max_failed_retries}) for {desc}"
                                )
                                self._maybe_clean_fastdds_shm()
                                if self._stop_event.wait(self._cfg.sleep_between_runs_sec):
                                    break
                                continue
                            self.get_logger().warn(
                                f"Max FAILED retries reached for {desc}; proceeding to next"
                            )
                        break
                    else:
                        if timed_out:
                            self.get_logger().warn(f"Timeout for {desc}")
                            if timeout_retries < self._cfg.max_timeout_retries:
                                timeout_retries += 1
                                self.get_logger().info(
                                    f"Retrying due to TIMEOUT (attempt {timeout_retries}/{self._cfg.max_timeout_retries}) for {desc}")
                                self._maybe_clean_fastdds_shm()
                                if self._stop_event.wait(self._cfg.sleep_between_runs_sec):
                                    break
                                continue
                            else:
                                self.get_logger().warn(
                                    f"Max TIMEOUT retries reached for {desc}; proceeding to next")
                        else:
                            # Interrupted or premature exit without timeout
                            self.get_logger().warn(
                                f"Premature exit or interrupted for {desc}; proceeding to next")
                        break

                self._maybe_clean_fastdds_shm()
                if self._stop_event.wait(self._cfg.sleep_between_runs_sec):
                    break

            self.get_logger().info("All planned experiments completed.")
        except Exception as e:
            self.get_logger().error(f"Orchestration error: {e}")
        finally:
            # Shutdown node after finishing the batch
            rclpy.shutdown()

    def _start_launch(self, launch_file: str, repetition: int) -> subprocess.Popen:
        # Use a new process group so we can signal the entire ROS launch.
        # Also create a per-run log file and pipe the launch output through
        # `tee` so we both record the output and still tail it to the node logger.
        try:
            unix_time = int(time.time())
            # Strip known suffixes to form a clean base name
            base_name = (
                launch_file[:-len(".launch.xml")] if launch_file.endswith(".launch.xml")
                else launch_file[:-len(".launch.py")] if launch_file.endswith(".launch.py")
                else launch_file[:-4] if launch_file.endswith(".xml")
                else os.path.splitext(launch_file)[0]
            )
            log_name = f"{unix_time}_{base_name}_rep{repetition}.log"
            log_path = os.path.join(self._data_dir, log_name)

            # Build a shell command that pipes output to tee. We quote values
            # to be safe with spaces and special characters.
            cmd_str = (
                "ros2 launch "
                + shlex.quote(self._cfg.package_name)
                + " "
                + shlex.quote(launch_file)
                + " use_gui:=false 2>&1 | tee "
                + shlex.quote(log_path)
            )
            cmd = ["bash", "-lc", cmd_str]
            proc = _start_process(cmd, logger=self, name="launch", tail_output=True, tail_lines=200)
            self._current_proc = proc
            return proc
        except Exception as e:
            self.get_logger().warn(f"Failed to start launch with tee logging: {e}")
            # Fallback to simple launch without tee
            cmd = ["ros2", "launch", self._cfg.package_name, launch_file, "use_gui:=false"]
            proc = _start_process(cmd, logger=self, name="launch", tail_output=True, tail_lines=200)
            self._current_proc = proc
            return proc

    def _wait_for_completion(self, proc: subprocess.Popen, timeout_sec: float) -> tuple[bool, bool]:
        start = time.time()
        while True:
            if self._stop_event.is_set():
                return False, False
            # Check if process exited on its own
            ret = proc.poll()
            if ret is not None:
                self.get_logger().info(f"ros2 launch exited with code {ret}")
                # Consider as completed even if non-zero; next run will proceed
                return True, False

            # Check for experiment done
            if self._experiment_done_evt.wait(timeout=0.5):
                return True, False

            # Check timeout
            if (time.time() - start) > timeout_sec:
                return False, True

    def _stop_launch(self, proc: Optional[subprocess.Popen]) -> None:
        _stop_process(
            proc,
            logger=self,
            name="launch",
            grace_sec=self._cfg.shutdown_grace_sec,
            repeat_sigint=self._cfg.launch_sigint_retries,
            sigint_interval_sec=self._cfg.launch_sigint_interval_sec,
        )
        self._current_proc = None

    def _start_bag_recording(self, launch_file: str) -> None:
        """Start ros2 bag recorder, naming bags as {unix_time}_{launch_base}."""
        try:
            unix_time = int(time.time())
            # Strip '.launch.xml' or '.launch.py' if present; otherwise strip a single '.xml'
            base_name = (
                launch_file[: -len(".launch.xml")] if launch_file.endswith(".launch.xml")
                else launch_file[: -len(".launch.py")] if launch_file.endswith(".launch.py")
                else launch_file[:-4] if launch_file.endswith(".xml")
                else launch_file
            )
            output_path = os.path.join(self._data_dir, f"{unix_time}_{base_name}")
            cmd = ["ros2", "bag", "record", "-a", "-o", output_path]
            self._bag_proc = _start_process(cmd, logger=self, name="bag", tail_output=False)
        except Exception as e:
            self.get_logger().warn(f"Failed to start bag recorder: {e}")
            self._bag_proc = None

    def _stop_bag_recording(self) -> None:
        _stop_process(self._bag_proc, logger=self, name="bag", grace_sec=self._cfg.shutdown_grace_sec)
        self._bag_proc = None

    # External interrupt handler to be registered in main
    def handle_interrupt(self, signum: int, frame) -> None:
        self.get_logger().warn(f"Received signal {signum}; stopping current launch and shutting down...")
        self._stop_event.set()
        # Stop any running child first
        try:
            self._stop_launch(self._current_proc)
        except Exception:
            pass
        # Stop bag recorder if running
        try:
            self._stop_bag_recording()
        except Exception:
            pass
        # Trigger experiment done to unblock waits
        self._experiment_done_evt.set()
        # Request rclpy shutdown (orchestration thread will also exit)
        try:
            rclpy.shutdown()
        except Exception:
            pass

    def _maybe_clean_fastdds_shm(self) -> None:
        if not self._cfg.clean_fastdds_shm:
            return
        self._run_fastdds_shm_clean()

    def _run_fastdds_shm_clean(self) -> None:
        """Run `fastdds shm clean` to clear shared memory segments between runs."""
        try:
            # If a stop has been requested, don't block here
            if self._stop_event.is_set():
                return
            cmd = [self._cfg.fastdds_binary, "shm", "clean"]
            result = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=self._cfg.fastdds_clean_timeout_sec,
                check=False,
            )
            if result.returncode != 0:
                # Avoid noisy logs; warn once if this keeps failing
                self.get_logger().warn(
                    f"fastdds shm clean exited with code {result.returncode}: {result.stderr.strip()}"
                )
        except FileNotFoundError:
            if not self._fastdds_warned_missing:
                self.get_logger().warn(
                    "'fastdds' command not found; skipping shared memory cleanup. Install eProsima Fast DDS CLI to enable."
                )
                self._fastdds_warned_missing = True
        except subprocess.TimeoutExpired:
            self.get_logger().warn("fastdds shm clean timed out; continuing anyway")
        except Exception as e:
            self.get_logger().warn(f"fastdds shm clean error: {e}")
def _parse_cli_args(argv: Optional[Sequence[str]]) -> OrchestratorConfig:
    """Parse non-ROS CLI args and return an OrchestratorConfig."""
    # Remove ROS args before parsing our own
    try:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(argv or [])
    except Exception:
        argv = argv or []

    p = argparse.ArgumentParser(add_help=True, description="Batch runner for vessel experiments")
    p.add_argument("--prefixes", nargs="*", default=None, help="Launch prefixes (e.g. exp_)")
    p.add_argument("--runs", "--reps", dest="runs", type=int, default=None, help="Number of runs per discovered experiment")
    p.add_argument("--timeout", type=float, default=None, help="Experiment timeout seconds")
    p.add_argument("--pause", type=float, default=None, help="Sleep between runs seconds")
    p.add_argument("--grace", type=float, default=None, help="SIGINT grace seconds")
    p.add_argument("--retry-timeout", type=int, default=None, help="Max timeout retries")
    p.add_argument("--retry-failed", type=int, default=None, help="Max FAILED retries")
    p.add_argument("--data-root", type=str, default=None, help="Root directory for bag files")
    p.add_argument("--package", type=str, default=None, help="ROS package name hosting launches")
    # Fast DDS cleanup
    p.add_argument("--clean-fastdds", action="store_true", help="Enable fastdds shm clean between runs")
    p.add_argument("--no-clean-fastdds", action="store_true", help="Disable fastdds shm clean between runs")
    p.add_argument("--fastdds-cmd", type=str, default=None, help="Override fastdds executable name/path")
    p.add_argument("--fastdds-timeout", type=float, default=None, help="Timeout for fastdds shm clean (s)")

    args, _ = p.parse_known_args(argv)
    base = OrchestratorConfig()
    # Resolve tri-state for clean-fastdds
    if args.clean_fastdds and args.no_clean_fastdds:
        # If both provided, prefer explicit disable to be safe
        clean_fastdds = False
    elif args.clean_fastdds:
        clean_fastdds = True
    elif args.no_clean_fastdds:
        clean_fastdds = False
    else:
        clean_fastdds = base.clean_fastdds_shm

    return OrchestratorConfig(
        launch_prefixes=tuple(args.prefixes) if args.prefixes else base.launch_prefixes,
        number_of_runs_per_exp=args.runs if args.runs is not None else base.number_of_runs_per_exp,
        experiment_timeout_sec=args.timeout if args.timeout is not None else base.experiment_timeout_sec,
        shutdown_grace_sec=args.grace if args.grace is not None else base.shutdown_grace_sec,
        sleep_between_runs_sec=args.pause if args.pause is not None else base.sleep_between_runs_sec,
        max_timeout_retries=args.retry_timeout if args.retry_timeout is not None else base.max_timeout_retries,
        max_failed_retries=args.retry_failed if args.retry_failed is not None else base.max_failed_retries,
        package_name=args.package if args.package is not None else base.package_name,
        data_dir_root=args.data_root if args.data_root is not None else base.data_dir_root,
        clean_fastdds_shm=clean_fastdds,
        fastdds_clean_timeout_sec=args.fastdds_timeout if args.fastdds_timeout is not None else base.fastdds_clean_timeout_sec,
        fastdds_binary=args.fastdds_cmd if args.fastdds_cmd is not None else base.fastdds_binary,
    )


def main(argv: Optional[Sequence[str]] = None) -> None:
    cfg = _parse_cli_args(list(argv or []))
    rclpy.init(args=argv)
    node = BatchOrchestrator(config=cfg)
    # Install signal handlers to propagate interrupts to the child launch
    try:
        signal.signal(signal.SIGINT, node.handle_interrupt)
        signal.signal(signal.SIGTERM, node.handle_interrupt)
    except Exception:
        node.get_logger().warn("Could not register OS signal handlers; fallback to KeyboardInterrupt only.")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted by user. Exiting...")
        node.handle_interrupt(signal.SIGINT, None)
    finally:
        # Node will attempt to stop any running process in its own cleanup when GC'd
        try:
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main(sys.argv)