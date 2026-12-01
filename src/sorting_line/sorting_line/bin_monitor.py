"""
bin_monitor - checks where products really ended up and counts sorting results.

Uses the logical cameras above both bins. A product counts as placed once it is seen
in a bin in ``confirm_frames`` consecutive messages. Compares with ground truth from
/products/spawned and publishes:
    /bin/arrival   std_msgs/String  'product_007:OK'  (bin it landed in)
    /sorting/stats std_msgs/String  JSON with correct / wrong counts
"""

import json

from rclpy.node import Node
from ros_gz_interfaces.msg import LogicalCameraImage
from sorting_line import common as c
from std_msgs.msg import String


class BinMonitor(Node):

    def __init__(self):
        super().__init__('bin_monitor')
        self.declare_parameter('confirm_frames', 2)
        self.declare_parameter('max_height', 0.25)   # product must be below the bin rim
        self.confirm = int(self.get_parameter('confirm_frames').value)
        self.max_height = float(self.get_parameter('max_height').value)

        self.truth = {}
        self.counts = {'OK': {}, 'NOK': {}}
        self.located = {}           # product -> bin
        self.stats = {'placed': 0, 'correct': 0, 'wrong': 0, 'wrong_products': []}

        self.arrival_pub = self.create_publisher(String, '/bin/arrival', 10)
        self.stats_pub = self.create_publisher(String, '/sorting/stats', c.LATCHED_QOS)
        self.create_subscription(String, '/products/spawned', self.on_spawned, c.LATCHED_QOS)
        self.create_subscription(LogicalCameraImage, '/bin_ok/logical',
                                 lambda m: self.on_bin(m, 'OK'), 10)
        self.create_subscription(LogicalCameraImage, '/bin_nok/logical',
                                 lambda m: self.on_bin(m, 'NOK'), 10)

    def on_spawned(self, msg):
        name, _, quality = msg.data.partition(':')
        self.truth[name] = quality

    def on_bin(self, msg, bin_name):
        models = c.logical_camera_models(msg)
        counts = self.counts[bin_name]
        for name in list(counts):
            if name not in models:
                del counts[name]
        for name, pos in models.items():
            if name in self.located or pos[2] > self.max_height:
                continue
            counts[name] = counts.get(name, 0) + 1
            if counts[name] >= self.confirm:
                self.register(name, bin_name)

    def register(self, name, bin_name):
        self.located[name] = bin_name
        truth = self.truth.get(name)
        self.stats['placed'] += 1
        if truth is not None:
            if c.expected_bin(truth) == bin_name:
                self.stats['correct'] += 1
            else:
                self.stats['wrong'] += 1
                self.stats['wrong_products'].append(name)
        self.arrival_pub.publish(String(data=f'{name}:{bin_name}'))
        self.stats_pub.publish(String(data=json.dumps(self.stats)))
        verdict = '' if truth is None else (
            'POPRAWNIE' if c.expected_bin(truth) == bin_name else f'POMYLKA (prawda: {truth})')
        self.get_logger().info(
            f'{name} w pojemniku {bin_name} {verdict} | poprawne={self.stats["correct"]} '
            f'pomylki={self.stats["wrong"]}')


def main(args=None):
    c.run(BinMonitor, args)


if __name__ == '__main__':
    main()
