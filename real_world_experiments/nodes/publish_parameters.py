#!/usr/bin/env python3

import importlib
import json
import os
import sys
import time
from typing import Any, Dict

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Float32, Float64

import run_monitoring

# Ensure project root on sys.path so 'pacSTL' is importable when run as a script
PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)
try:
    from pacSTL import predicates as predicates_mod
except Exception:
    predicates_mod = None


PARAM_KEYS = [
    "PRED_HORIZON",
    "DT_SIM",
    "DT",
    "MIN_TURNING_ANGLE",
    "TIME_TURNING",
    "TIME_PARALLEL",
]

PREDICATE_KEYS = [
    "S_DOT_MAX",
    "S_DDOT_MAX",
    "D_DOT_MAX",
    "T_H",
    "R_EGO",
]


def collect_params(mod, keys) -> Dict[str, Any]:
    data = {}
    for k in keys:
        if hasattr(mod, k):
            v = getattr(mod, k)
            # Ensure JSON serializable (e.g., numpy types -> native)
            if hasattr(v, "item"):
                try:
                    v = v.item()
                except Exception:
                    pass
            data[k] = v
    return data


class ParamPublisher(Node):
    def __init__(self):
        super().__init__("pacstl_param_publisher")

        self.declare_parameter("base_topic", "pacstl/parameters")
        self.declare_parameter("check_period", 0.5)
        self.declare_parameter("use_float64", False)

        base_topic = self.get_parameter("base_topic").get_parameter_value().string_value
        check_period = (
            self.get_parameter("check_period").get_parameter_value().double_value
            or 0.5
        )
        use_float64 = self.get_parameter("use_float64").get_parameter_value().bool_value

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,  # ROS2 equivalent of latch
        )
        # Create per-parameter publishers under base namespace
        self.use_float64 = use_float64
        self.param_publishers = {}
        for key in [*PARAM_KEYS, *PREDICATE_KEYS]:
            topic_name = f"{base_topic.rstrip('/')}/{key}"
            msg_type = Float64 if use_float64 else Float32
            self.param_publishers[key] = self.create_publisher(msg_type, topic_name, qos)

        # Resolve path to watched .py sources (avoid watching compiled .pyc)
        candidate = os.path.join(os.path.dirname(__file__), "run_monitoring.py")
        if os.path.isfile(candidate):
            self.target_path = os.path.abspath(candidate)
        else:
            # Fallback to module file
            self.target_path = os.path.abspath(getattr(run_monitoring, "__file__", candidate))

        # Predicates path
        pred_candidate = os.path.join(PROJECT_ROOT, "pacSTL", "predicates.py")
        if os.path.isfile(pred_candidate):
            self.predicates_path = os.path.abspath(pred_candidate)
        else:
            self.predicates_path = os.path.abspath(
                getattr(predicates_mod, "__file__", pred_candidate)
            )

        # Initialize mtimes and publish once on startup (no duplicate)
        try:
            self.last_mtime = os.path.getmtime(self.target_path)
        except Exception:
            self.last_mtime = None
        try:
            self.last_pred_mtime = os.path.getmtime(self.predicates_path)
        except Exception:
            self.last_pred_mtime = None
        self.publish_params(initial=True)

        # Periodic watcher
        self.timer = self.create_timer(check_period, self.check_and_publish)

        self.get_logger().info(
            f"Publishing PACSTL parameters on '{base_topic}/*' (latched). Watching: {self.target_path}"
        )

    def check_and_publish(self):
        try:
            mtime = os.path.getmtime(self.target_path)
        except FileNotFoundError:
            self.get_logger().warning(f"File not found: {self.target_path}")
            return
        except Exception as e:
            self.get_logger().error(f"Failed to stat file: {e}")
            return

        # Also check predicates file
        try:
            pred_mtime = os.path.getmtime(self.predicates_path)
        except Exception:
            pred_mtime = None

        if (
            self.last_mtime is None or mtime > self.last_mtime
            or self.last_pred_mtime is None or (pred_mtime is not None and pred_mtime > self.last_pred_mtime)
        ):
            self.publish_params()
            self.last_mtime = mtime
            self.last_pred_mtime = pred_mtime

    def publish_params(self, initial: bool = False):
        try:
            # Reload to capture changes to constants in both modules
            importlib.reload(run_monitoring)
            if predicates_mod is not None:
                importlib.reload(predicates_mod)
            payload_pacstl = collect_params(run_monitoring, PARAM_KEYS)
            payload_pred = collect_params(predicates_mod, PREDICATE_KEYS) if predicates_mod else {}
            count = 0
            for key, val in {**payload_pacstl, **payload_pred}.items():
                if key not in self.param_publishers:
                    continue
                try:
                    # Cast to float for std_msgs/Float32 or Float64
                    fval = float(val)
                except Exception:
                    self.get_logger().warning(f"Skipping non-float param '{key}': {val}")
                    continue
                msg = (Float64() if self.use_float64 else Float32())
                msg.data = fval
                self.param_publishers[key].publish(msg)
                count += 1
            action = "initial" if initial else "updated"
            self.get_logger().info(f"Published {action} {count} parameters")
        except Exception as e:
            self.get_logger().error(f"Failed to publish parameters: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = ParamPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()