"""
fake_robot - replaces robot_executor when testing the line logic.

On /robot/pick_request waits ``duration`` seconds and publishes /robot/pick_done.
``failure_rate`` > 0 injects random errors. With ``remove_product`` = true (Gazebo without
the arm) the product from /line/current_product is deleted from the world, so the belt
can carry the next one.
"""

import random

from rclpy.node import Node
from sorting_line import common as c
from std_msgs.msg import Bool, String


class FakeRobot(Node):

    def __init__(self):
        super().__init__('fake_robot')
        self.declare_parameter('duration', 3.0)
        self.declare_parameter('failure_rate', 0.0)
        self.declare_parameter('remove_product', False)
        self.declare_parameter('world', 'production_line')
        self.duration = float(self.get_parameter('duration').value)
        self.failure_rate = float(self.get_parameter('failure_rate').value)
        self.remove_product = bool(self.get_parameter('remove_product').value)

        self.current_product = ''
        self.timer = None
        self.pub = self.create_publisher(Bool, '/robot/pick_done', 10)
        self.create_subscription(String, '/robot/pick_request', self.on_request, 10)
        self.create_subscription(String, '/line/current_product', self.on_product, c.LATCHED_QOS)

        self.remove_client = None
        if self.remove_product:
            from ros_gz_interfaces.srv import DeleteEntity
            world = self.get_parameter('world').value
            self.remove_client = self.create_client(DeleteEntity, f'/world/{world}/remove')

    def on_product(self, msg):
        self.current_product = msg.data

    def on_request(self, msg):
        if self.timer is not None:
            self.get_logger().warn('Robot zajety - pomijam zlecenie.')
            return
        self.get_logger().info(f'Odbior {self.current_product} -> pojemnik {msg.data} '
                               f'({self.duration:.1f} s)')
        self.timer = self.create_timer(self.duration, self.finish)

    def finish(self):
        self.timer.cancel()
        self.destroy_timer(self.timer)
        self.timer = None
        ok = random.random() >= self.failure_rate
        if ok and self.remove_client is not None and self.current_product:
            from ros_gz_interfaces.msg import Entity
            from ros_gz_interfaces.srv import DeleteEntity
            req = DeleteEntity.Request()
            req.entity.name = self.current_product
            req.entity.type = Entity.MODEL
            self.remove_client.call_async(req)
        self.pub.publish(Bool(data=ok))
        self.get_logger().info('Gotowe.' if ok else 'Symulowany BLAD robota.')


def main(args=None):
    c.run(FakeRobot, args)


if __name__ == '__main__':
    main()
