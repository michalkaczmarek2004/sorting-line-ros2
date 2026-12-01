"""
presence_sensor - turns a Gazebo logical camera into a debounced "product arrived" sensor.

Used twice: at the gate (/gate/product_detected) and at the pick zone
(/pick_zone/product_detected). Publishes the product ID exactly once per product
when its origin crosses ``trigger_x`` (belt runs along +X) within ``max_offset``.
"""

from rclpy.node import Node
from ros_gz_interfaces.msg import LogicalCameraImage
from sorting_line import common as c
from std_msgs.msg import Bool, String


class PresenceSensor(Node):

    def __init__(self):
        super().__init__('presence_sensor')
        self.declare_parameter('input_topic', '/gate/logical')
        self.declare_parameter('output_topic', '/gate/product_detected')
        self.declare_parameter('occupied_topic', '/gate/occupied')
        self.declare_parameter('model_prefix', 'product_')
        self.declare_parameter('trigger_x', 0.0)      # world X where the product is reported
        self.declare_parameter('lead', 0.01)          # report this much before trigger_x
        self.declare_parameter('max_offset', 0.06)    # max |x - trigger_x| to accept
        self.declare_parameter('confirm_frames', 2)   # debouncing

        g = self.get_parameter
        self.prefix = g('model_prefix').value
        self.trigger_x = float(g('trigger_x').value)
        self.lead = float(g('lead').value)
        self.max_offset = float(g('max_offset').value)
        self.confirm = int(g('confirm_frames').value)

        self.seen_count = {}
        self.reported = set()
        self.pub = self.create_publisher(String, g('output_topic').value, 10)
        self.occ_pub = self.create_publisher(Bool, g('occupied_topic').value, 10)
        self.create_subscription(LogicalCameraImage, g('input_topic').value, self.on_image, 10)
        self.get_logger().info(f'{g("input_topic").value} -> {g("output_topic").value} '
                               f'(x = {self.trigger_x:.2f})')

    def on_image(self, msg):
        models = c.logical_camera_models(msg, self.prefix)
        self.occ_pub.publish(Bool(data=bool(models)))
        for name in list(self.seen_count):
            if name not in models:
                del self.seen_count[name]
        for name, pos in models.items():
            if name in self.reported:
                continue
            dx = pos[0] - self.trigger_x
            if dx < -self.lead or abs(dx) > self.max_offset:
                continue
            self.seen_count[name] = self.seen_count.get(name, 0) + 1
            if self.seen_count[name] >= self.confirm:
                self.reported.add(name)
                self.pub.publish(String(data=name))
                self.get_logger().info(f'Wykryto {name} (x={pos[0]:.3f}, y={pos[1]:.3f})')


def main(args=None):
    c.run(PresenceSensor, args)


if __name__ == '__main__':
    main()
