"""State machine tests for line_manager (MVP and full mode), run in-process with rclpy."""

import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sorting_line import common as c
from sorting_line.line_manager import LineManager
from std_msgs.msg import Bool, String


class Probe(Node):

    def __init__(self):
        super().__init__('probe')
        self.conveyor = []
        self.requests = []
        self.states = []
        self.create_subscription(Bool, '/conveyor/command',
                                 lambda m: self.conveyor.append(m.data), c.LATCHED_QOS)
        self.create_subscription(String, '/robot/pick_request',
                                 lambda m: self.requests.append(m.data), 10)
        self.create_subscription(String, '/line/state',
                                 lambda m: self.states.append(m.data), c.LATCHED_QOS)
        self.pub = {
            '/quality_result': self.create_publisher(String, '/quality_result', 10),
            '/robot/pick_done': self.create_publisher(Bool, '/robot/pick_done', 10),
            '/gate/product_detected': self.create_publisher(String, '/gate/product_detected', 10),
            '/pick_zone/product_detected':
                self.create_publisher(String, '/pick_zone/product_detected', 10),
        }

    def send(self, topic, value):
        msg = Bool(data=value) if isinstance(value, bool) else String(data=value)
        self.pub[topic].publish(msg)


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def spin(executor, seconds=0.4):
    end = time.time() + seconds
    while time.time() < end:
        executor.spin_once(timeout_sec=0.02)


def make_line(overrides=None):
    params = [Parameter(k, value=v) for k, v in (overrides or {}).items()]
    manager = LineManager(parameter_overrides=params)
    probe = Probe()
    executor = SingleThreadedExecutor()
    executor.add_node(manager)
    executor.add_node(probe)
    spin(executor)
    return manager, probe, executor


def test_mvp_ok_cycle(ros):
    manager, probe, ex = make_line()
    assert manager.state == c.WAIT_FOR_PRODUCT
    assert probe.conveyor[-1] is True
    probe.send('/quality_result', 'OK')
    spin(ex)
    assert manager.state == c.PICK
    assert probe.requests == ['OK']
    assert probe.conveyor[-1] is False
    probe.send('/quality_result', 'NOK')          # robot busy -> ignored
    spin(ex)
    assert probe.requests == ['OK']
    probe.send('/robot/pick_done', True)
    spin(ex)
    assert manager.state == c.WAIT_FOR_PRODUCT
    assert probe.conveyor[-1] is True
    assert manager.stats['sorted'] == 1


def test_mvp_robot_error_stops_line(ros):
    manager, probe, ex = make_line()
    probe.send('/quality_result', 'NOK')
    spin(ex)
    assert probe.requests == ['NOK']
    probe.send('/robot/pick_done', False)
    spin(ex)
    assert manager.state == c.ERROR
    assert probe.conveyor[-1] is False
    probe.send('/quality_result', 'OK')           # nothing happens in ERROR
    spin(ex)
    assert probe.requests == ['NOK']


def test_unknown_is_rejected(ros):
    manager, probe, ex = make_line()
    probe.send('/quality_result', 'maybe')
    spin(ex)
    assert probe.requests == ['NOK']


def test_full_mode_with_pick_zone(ros):
    manager, probe, ex = make_line({'require_gate_trigger': True, 'require_pick_zone': True})
    probe.send('/quality_result', 'OK')           # no product at the gate -> ignored
    spin(ex)
    assert manager.state == c.WAIT_FOR_PRODUCT
    probe.send('/gate/product_detected', 'product_001')
    spin(ex)
    assert manager.state == c.INSPECT and probe.conveyor[-1] is False
    probe.send('/quality_result', 'OK')
    spin(ex)
    assert manager.state == c.WAIT_AT_PICK_ZONE and probe.conveyor[-1] is True
    assert probe.requests == []
    probe.send('/pick_zone/product_detected', 'product_001')
    spin(ex)
    assert manager.state == c.PICK and probe.requests == ['OK']
    probe.send('/robot/pick_done', True)
    spin(ex)
    assert manager.state == c.WAIT_FOR_PRODUCT


def test_full_mode_wrong_product_in_pick_zone(ros):
    manager, probe, ex = make_line({'require_gate_trigger': True, 'require_pick_zone': True})
    probe.send('/gate/product_detected', 'product_001')
    spin(ex)
    probe.send('/quality_result', 'NOK')
    spin(ex)
    probe.send('/pick_zone/product_detected', 'product_002')
    spin(ex)
    assert manager.state == c.ERROR and probe.conveyor[-1] is False


def test_inspect_timeout(ros):
    manager, probe, ex = make_line({'require_gate_trigger': True, 'inspect_timeout': 0.3})
    probe.send('/gate/product_detected', 'product_001')
    spin(ex, 0.8)
    assert manager.state == c.ERROR
