"""
rosfake.py - just enough of ROS 2's Python API (rclpy, messages, tf2, actions) to run this repo's
nodes in a plain Python process: a shared message bus, a controllable clock, timers you step by hand.
Used by tests/test_teleop_pipeline.py. Not a general ROS replacement.
"""
import sys
import types


# ----------------------------------------------------------------------------- clock and time
class Duration:
    def __init__(self, seconds=0.0, nanoseconds=0):
        self.nanoseconds = int(round(seconds * 1e9)) + int(nanoseconds)


class Time:
    def __init__(self, seconds=0.0, nanoseconds=0):
        self.nanoseconds = int(round(seconds * 1e9)) + int(nanoseconds)

    def __sub__(self, other):
        if isinstance(other, Duration):
            return Time(nanoseconds=self.nanoseconds - other.nanoseconds)
        return Duration(nanoseconds=self.nanoseconds - other.nanoseconds)

    def __add__(self, d):
        return Time(nanoseconds=self.nanoseconds + d.nanoseconds)

    def __lt__(self, o):
        return self.nanoseconds < o.nanoseconds

    def __le__(self, o):
        return self.nanoseconds <= o.nanoseconds

    def __gt__(self, o):
        return self.nanoseconds > o.nanoseconds

    def to_msg(self):
        return msg_types["builtin_interfaces.msg.Time"](sec=self.nanoseconds // 10**9, nanosec=self.nanoseconds % 10**9)


class World:
    """Shared state: time, topics, services, actions, nodes."""

    def __init__(self):
        self.t_ns = 0
        self.subs = {}            # topic -> [callback]
        self.published = {}       # topic -> [msg]
        self.services = {}        # name -> callback
        self.action_goals = {}    # action name -> [goal]
        self.action_servers = set()
        self.timers = []          # [node, period_ns, next_ns, callback]
        self.nodes = []
        self.tf_lookup = None     # function(parent, child) -> (xyz, quat xyzw) or None

    def now(self):
        return Time(nanoseconds=self.t_ns)

    def publish(self, topic, msg):
        self.published.setdefault(topic, []).append(msg)
        for cb in list(self.subs.get(topic, [])):
            cb(msg)

    def run_until(self, t_s, on_step=None):
        """Advance time, firing due timers in order. on_step(t) runs before each timer firing."""
        end = int(round(t_s * 1e9))
        while True:
            due = min((tm for tm in self.timers), key=lambda tm: tm[2], default=None)
            if due is None or due[2] > end:
                break
            self.t_ns = due[2]
            due[2] += due[1]
            if on_step:
                on_step(self.t_ns * 1e-9)
            due[3]()
        self.t_ns = end


WORLD = World()


def resolve(name, node_name):
    if name.startswith("~/"):
        return "/" + node_name + "/" + name[2:]
    return name if name.startswith("/") else "/" + name


# ----------------------------------------------------------------------------- messages
msg_types = {}


def msg(full_name, **fields):
    """Make a simple message class with default fields (callables are called for fresh defaults)."""
    def __init__(self, **kw):
        for k, v in fields.items():
            setattr(self, k, v() if callable(v) else v)
        for k, v in kw.items():
            setattr(self, k, v)
    cls = type(full_name.split(".")[-1], (), {"__init__": __init__, "__repr__": lambda s: f"<{full_name} {vars(s)}>"})
    msg_types[full_name] = cls
    return cls


Vec = msg("geometry_msgs.msg.Vector3", x=0.0, y=0.0, z=0.0)
Point = msg("geometry_msgs.msg.Point", x=0.0, y=0.0, z=0.0)
Quat = msg("geometry_msgs.msg.Quaternion", x=0.0, y=0.0, z=0.0, w=1.0)
TimeMsg = msg("builtin_interfaces.msg.Time", sec=0, nanosec=0)
DurMsg = msg("builtin_interfaces.msg.Duration", sec=0, nanosec=0)
Header = msg("std_msgs.msg.Header", stamp=TimeMsg, frame_id="")
Pose = msg("geometry_msgs.msg.Pose", position=Point, orientation=Quat)
PoseStamped = msg("geometry_msgs.msg.PoseStamped", header=Header, pose=Pose)
Twist = msg("geometry_msgs.msg.Twist", linear=Vec, angular=Vec)
TwistStamped = msg("geometry_msgs.msg.TwistStamped", header=Header, twist=Twist)
Transform = msg("geometry_msgs.msg.Transform", translation=Vec, rotation=Quat)
TransformStamped = msg("geometry_msgs.msg.TransformStamped", header=Header, child_frame_id="", transform=Transform)
Bool = msg("std_msgs.msg.Bool", data=False)
Float32 = msg("std_msgs.msg.Float32", data=0.0)
JointState = msg("sensor_msgs.msg.JointState", header=Header, name=list, position=list, velocity=list, effort=list)
JTPoint = msg("trajectory_msgs.msg.JointTrajectoryPoint", positions=list, velocities=list, time_from_start=DurMsg)
JointTrajectory = msg("trajectory_msgs.msg.JointTrajectory", header=Header, joint_names=list, points=list)
ServoStatus = msg("moveit_msgs.msg.ServoStatus", code=0, message="")


def srv(full_name, request_fields, response_fields, constants=None):
    Req = msg(full_name + ".Request", **request_fields)
    for k, v in (constants or {}).items():
        setattr(Req, k, v)
    Resp = msg(full_name + ".Response", **response_fields)
    return type(full_name.split(".")[-1], (), {"Request": Req, "Response": Resp})


ServoCommandType = srv("moveit_msgs.srv.ServoCommandType", {"command_type": 0}, {"success": False},
                       {"JOINT_JOG": 0, "TWIST": 1, "POSE": 2})
SetBool = srv("std_srvs.srv.SetBool", {"data": False}, {"success": False, "message": ""})
Trigger = srv("std_srvs.srv.Trigger", {}, {"success": False, "message": ""})
GripperCmd = msg("control_msgs.msg.GripperCommand", position=0.0, max_effort=0.0)
GripperCommandAction = type("GripperCommand", (), {"Goal": msg("control_msgs.action.GripperCommand.Goal", command=GripperCmd)})


# ----------------------------------------------------------------------------- rclpy
class Param:
    def __init__(self, value):
        self.value = value


class Future:
    def __init__(self, result=None):
        self._result = result

    def done(self):
        return True

    def result(self):
        return self._result


class Publisher:
    def __init__(self, topic):
        self.topic = topic

    def publish(self, m):
        WORLD.publish(self.topic, m)

    def get_subscription_count(self):
        return len(WORLD.subs.get(self.topic, []))


class Client:
    def __init__(self, name):
        self.name = name

    def service_is_ready(self):
        return self.name in WORLD.services

    def call_async(self, request):
        return Future(WORLD.services[self.name](request))


class Logger:
    def __init__(self, name):
        self.name, self.lines = name, []

    def _log(self, level, text):
        self.lines.append((WORLD.t_ns * 1e-9, level, text))
        if WORLD_PRINT_LOGS:
            print(f"  [{WORLD.t_ns * 1e-9:6.2f}s] [{self.name}] {level}: {text}")

    def info(self, t):
        self._log("INFO", t)

    def warn(self, t):
        self._log("WARN", t)

    warning = warn

    def error(self, t):
        self._log("ERROR", t)


WORLD_PRINT_LOGS = True


class Clock:
    def now(self):
        return WORLD.now()


class Node:
    def __init__(self, name, parameter_overrides=None):
        self._name = name
        self._params = dict(PARAMS.get(name, {}))
        self._logger = Logger(name)
        WORLD.nodes.append(self)

    def get_name(self):
        return self._name

    def declare_parameter(self, name, default):
        return Param(self._params.get(name, default))

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return Clock()

    def create_subscription(self, typ, topic, cb, qos):
        WORLD.subs.setdefault(resolve(topic, self._name), []).append(cb)

    def create_publisher(self, typ, topic, qos):
        return Publisher(resolve(topic, self._name))

    def create_timer(self, period, cb):
        WORLD.timers.append([self, int(round(period * 1e9)), WORLD.t_ns + int(round(period * 1e9)), cb])

    def create_client(self, typ, name):
        return Client(resolve(name, self._name))

    def create_service(self, typ, name, cb):
        req_cls = typ.Request
        resp_cls = typ.Response
        WORLD.services[resolve(name, self._name)] = lambda r: cb(r, resp_cls())
        _ = req_cls

    def destroy_node(self):
        pass


PARAMS = {}          # node name -> {param: value}, set by the test before creating nodes


class ActionClient:
    def __init__(self, node, typ, name):
        self.name = name

    def server_is_ready(self):
        return self.name in WORLD.action_servers

    def send_goal_async(self, goal):
        WORLD.action_goals.setdefault(self.name, []).append((WORLD.t_ns * 1e-9, goal))
        return Future()


class Buffer:
    def lookup_transform(self, parent, child, t):
        r = WORLD.tf_lookup(parent, child) if WORLD.tf_lookup else None
        if r is None:
            raise LookupError(f"{parent} -> {child}")
        (x, y, z), (qx, qy, qz, qw) = r
        ts = TransformStamped()
        ts.transform.translation = Vec(x=x, y=y, z=z)
        ts.transform.rotation = Quat(x=qx, y=qy, z=qz, w=qw)
        return ts


class TransformListener:
    def __init__(self, buffer, node):
        pass


class TransformBroadcaster:
    def __init__(self, node):
        self.sent = []

    def sendTransform(self, t):
        self.sent.append(t)


def install():
    """Put the fake modules into sys.modules so `import rclpy` etc. find them."""
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m
    mod("rclpy", init=lambda *a, **k: None, ok=lambda: True, shutdown=lambda: None, spin=lambda n: None)
    mod("rclpy.node", Node=Node)
    mod("rclpy.duration", Duration=Duration)
    mod("rclpy.time", Time=Time)
    mod("rclpy.qos", QoSProfile=lambda **k: None, DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1))
    mod("rclpy.action", ActionClient=ActionClient)
    mod("builtin_interfaces"); mod("builtin_interfaces.msg", Duration=DurMsg, Time=TimeMsg)
    mod("geometry_msgs"); mod("geometry_msgs.msg", PoseStamped=PoseStamped, TwistStamped=TwistStamped,
                              TransformStamped=TransformStamped)
    mod("std_msgs"); mod("std_msgs.msg", Bool=Bool, Float32=Float32)
    mod("sensor_msgs"); mod("sensor_msgs.msg", JointState=JointState)
    mod("trajectory_msgs"); mod("trajectory_msgs.msg", JointTrajectory=JointTrajectory, JointTrajectoryPoint=JTPoint)
    mod("moveit_msgs"); mod("moveit_msgs.msg", ServoStatus=ServoStatus); mod("moveit_msgs.srv", ServoCommandType=ServoCommandType)
    mod("std_srvs"); mod("std_srvs.srv", SetBool=SetBool, Trigger=Trigger)
    mod("control_msgs"); mod("control_msgs.action", GripperCommand=GripperCommandAction)
    mod("tf2_ros", Buffer=Buffer, TransformListener=TransformListener, TransformBroadcaster=TransformBroadcaster)
