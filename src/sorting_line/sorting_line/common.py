"""Shared helpers: topic names, QoS profiles, pose math and scenario loading."""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import yaml


# Latched topics (/line/state, /products/spawned ...): late subscribers get the last value.
LATCHED_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

VALID_QUALITIES = ('OK', 'NOK')

# Line states (section 5 of the specification)
WAIT_FOR_PRODUCT = 'WAIT_FOR_PRODUCT'
STOP_CONVEYOR = 'STOP_CONVEYOR'
INSPECT = 'INSPECT'
WAIT_AT_PICK_ZONE = 'WAIT_AT_PICK_ZONE'
PICK = 'PICK'
RESUME_CONVEYOR = 'RESUME_CONVEYOR'
ERROR = 'ERROR'
FINISHED = 'FINISHED'


# ---------------------------------------------------------------- quaternion math
def quat_multiply(a, b):
    """Hamilton product of two (x, y, z, w) quaternions."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_rotate(q, v):
    """Rotate vector v (x, y, z) by quaternion q (x, y, z, w)."""
    qv = (v[0], v[1], v[2], 0.0)
    qc = (-q[0], -q[1], -q[2], q[3])
    r = quat_multiply(quat_multiply(q, qv), qc)
    return (r[0], r[1], r[2])


def compose(parent_pos, parent_quat, child_pos, child_quat):
    """World pose of a child given parent world pose and child pose in the parent frame."""
    rotated = quat_rotate(parent_quat, child_pos)
    pos = (parent_pos[0] + rotated[0], parent_pos[1] + rotated[1], parent_pos[2] + rotated[2])
    return pos, quat_multiply(parent_quat, child_quat)


def pose_to_tuple(pose):
    p, o = pose.position, pose.orientation
    return (p.x, p.y, p.z), (o.x, o.y, o.z, o.w)


def logical_camera_models(msg, prefix='product_'):
    """
    Return {model_name: (x, y, z)} in WORLD frame from a LogicalCameraImage.

    The gz logical camera reports its own world pose in ``msg.pose`` and each
    model pose relative to the sensor frame.
    """
    cam_pos, cam_quat = pose_to_tuple(msg.pose)
    result = {}
    for model in msg.model:
        if not model.name.startswith(prefix):
            continue
        rel_pos, rel_quat = pose_to_tuple(model.pose)
        world_pos, _ = compose(cam_pos, cam_quat, rel_pos, rel_quat)
        result[model.name] = world_pos
    return result


def distance_xy(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


# ---------------------------------------------------------------- scenario
DEFAULT_COLORS = {
    'OK': [0.1, 0.75, 0.1],       # green
    'NOK': [0.85, 0.08, 0.08],    # red
    'UNKNOWN': [0.9, 0.8, 0.1],   # yellow: ambiguous, must end up in NOK
}


def load_scenario(path):
    """Load a scenario YAML: ``products: [OK, NOK, ...]`` and optional ``colors``."""
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    products = [str(p).strip().upper() for p in data.get('products', [])]
    colors = dict(DEFAULT_COLORS)
    colors.update({str(k).upper(): v for k, v in (data.get('colors') or {}).items()})
    return products, colors


def expected_bin(true_quality):
    """Ground truth bin for a product class (anything that is not OK is rejected)."""
    return 'OK' if true_quality == 'OK' else 'NOK'


def product_name(index):
    return f'product_{index:03d}'


# ---------------------------------------------------------------- node runner
def run(node_class, args=None, executor_factory=None):
    """Spin a node and shut down quietly on Ctrl+C (also when it is pressed twice)."""
    rclpy.init(args=args)
    node = node_class()
    try:
        if executor_factory is None:
            rclpy.spin(node)
        else:
            executor = executor_factory()
            executor.add_node(node)
            executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise   # a real error, not the rclpy shutdown race after Ctrl+C
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()
