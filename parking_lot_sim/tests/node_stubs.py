"""ROS-shaped stubs for loading node classes offline, without claiming a live ROS test."""

import ast
import copy
import json
import math
from pathlib import Path
import sys
import subprocess
import time
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from parking_system.common import geometry  # noqa: E402
from parking_system.wp5_mapping import map_grid  # noqa: E402


class Message:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class Twist(Message):
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class ParameterStub:
    def __init__(self, name, value=None, **kwargs):
        self.name, self.value = name, value

    def to_parameter_msg(self):
        return self


class Future:
    def __init__(self, value=None, done=False):
        self.value, self.complete = value, done

    def done(self):
        return self.complete

    def result(self):
        return self.value


class ServiceClient:
    def __init__(self):
        self.ready = False
        self.requests, self.futures = [], []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append(request)
        future = Future()
        self.futures.append(future)
        return future


class RosNodeStub:
    """Keep Node.handle protected, as it is in rclpy.Node."""

    @property
    def handle(self):
        return "underlying_ros_node"

    @handle.setter
    def handle(self, value):
        raise AttributeError("handle cannot be modified after node creation")

    def __init__(self, *args, **kwargs):
        self.logs = []
        self.subscriptions = []

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000))

    def get_logger(self):
        return SimpleNamespace(info=self.logs.append, error=self.logs.append)

    def create_publisher(self, *args, **kwargs):
        return Publisher()

    def create_subscription(self, *args, **kwargs):
        self.subscriptions.append(args)
        return object()

    def create_timer(self, *args, **kwargs):
        return object()

    def create_client(self, *args, **kwargs):
        return ServiceClient()


def load_node_class(module, class_name):
    """Compile one node class from parking_system/<module> against ROS stubs, without importing rclpy."""
    path = ROOT/"parking_system"/module
    tree = ast.parse(path.read_text(encoding="utf-8"))
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == class_name)
    namespace = dict(vars(geometry))
    namespace.update(vars(map_grid))
    namespace.update({
        "__file__": str(path), "__name__": "node_startup_regression", "PROJECT_ROOT": ROOT,
        "Node": RosNodeStub, "Parameter": ParameterStub,
        "Path": Path, "json": json, "math": math, "subprocess": subprocess, "time": time,
        "copy": copy,
        "QoSProfile": lambda **k: object(),
        "DurabilityPolicy": SimpleNamespace(TRANSIENT_LOCAL=1),
        "ReliabilityPolicy": SimpleNamespace(RELIABLE=1),
        "Buffer": lambda: object(), "TransformListener": lambda *a: object(),
        "ActionClient": lambda *a: SimpleNamespace(server_is_ready=lambda: False),
        "NavigateToPose": object, "RosPath": Message, "Bool": Message,
        "String": Message, "Int8": Message, "OccupancyGrid": Message, "Odometry": Message,
        "SetParameters": SimpleNamespace(Request=Message),
        "LaserScan": Message, "Twist": Twist, "qos_profile_sensor_data": object(),
        "GoalStatus": SimpleNamespace(STATUS_SUCCEEDED=4),
        "PointCloud2": Message,
        "PointField": type("PointField", (Message,), {"FLOAT32": 7, "UINT32": 6}),
    })
    helpers = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name != "main"]
    exec(compile(ast.Module(body=helpers+[node], type_ignores=[]), str(path), "exec"), namespace)
    return namespace[class_name]
