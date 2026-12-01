"""
fake_gate - test gate without Gazebo: publishes the quality of the next scenario product.

Waits until the line is in WAIT_FOR_PRODUCT, then (after ``period`` s) publishes one result
on /quality_result. One product = one decision.
"""

from rclpy.node import Node
from sorting_line import common as c
from std_msgs.msg import String


class FakeGate(Node):

    def __init__(self):
        super().__init__('fake_gate')
        self.declare_parameter('scenario_file', '')
        self.declare_parameter('sequence', ['OK', 'NOK'])
        self.declare_parameter('period', 2.0)
        self.declare_parameter('count', 0)   # 0 = whole scenario

        scenario = self.get_parameter('scenario_file').value
        if scenario:
            self.sequence, _ = c.load_scenario(scenario)
        else:
            self.sequence = [str(q).upper() for q in self.get_parameter('sequence').value]
        count = int(self.get_parameter('count').value)
        if count > 0:
            self.sequence = self.sequence[:count]
        self.period = float(self.get_parameter('period').value)

        self.index = 0
        self.line_state = ''
        self.ready_since = None
        self.pub = self.create_publisher(String, '/quality_result', 10)
        self.create_subscription(String, '/line/state', self.on_state, c.LATCHED_QOS)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'Scenariusz bramki: {len(self.sequence)} produktow.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        if msg.data != self.line_state:
            self.line_state = msg.data
            self.ready_since = self.now() if msg.data == c.WAIT_FOR_PRODUCT else None

    def tick(self):
        if self.index >= len(self.sequence) or self.ready_since is None:
            return
        if self.now() - self.ready_since < self.period:
            return
        quality = self.sequence[self.index]
        self.index += 1
        self.ready_since = None   # wait for the next WAIT_FOR_PRODUCT
        self.pub.publish(String(data=quality))
        self.get_logger().info(f'Produkt {self.index}/{len(self.sequence)}: {quality}')


def main(args=None):
    c.run(FakeGate, args)


if __name__ == '__main__':
    main()
