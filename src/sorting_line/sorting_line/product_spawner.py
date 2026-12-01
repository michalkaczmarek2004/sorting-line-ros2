"""
product_spawner - puts scenario products on the belt entrance, one per line cycle.

Each product is a 6 cm cube with collision, mass and a unique name ``product_NNN``.
Its colour encodes the true quality (green = OK, red = NOK, yellow = ambiguous).
``/products/spawned`` carries ``name:QUALITY`` (ground truth for evaluation).
"""

import random

from rclpy.node import Node
from ros_gz_interfaces.srv import SpawnEntity
from sorting_line import common as c
from std_msgs.msg import String


PRODUCT_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <link name="link">
      <inertial>
        <mass>{mass}</mass>
        <inertia><ixx>{inertia}</ixx><iyy>{inertia}</iyy><izz>{inertia}</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="collision">
        <geometry><box><size>{size} {size} {size}</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="visual">
        <geometry><box><size>{size} {size} {size}</size></box></geometry>
        <material>
          <ambient>{r} {g} {b} 1</ambient>
          <diffuse>{r} {g} {b} 1</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


class ProductSpawner(Node):

    def __init__(self):
        super().__init__('product_spawner')
        self.declare_parameter('scenario_file', '')
        self.declare_parameter('count', 0)
        self.declare_parameter('world', 'production_line')
        self.declare_parameter('spawn_x', -1.5)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_z', 0.535)
        self.declare_parameter('jitter_y', 0.02)
        self.declare_parameter('size', 0.06)
        self.declare_parameter('mass', 0.15)
        self.declare_parameter('start_delay', 3.0)
        self.declare_parameter('spawn_delay', 1.0)
        self.declare_parameter('seed', 42)

        g = self.get_parameter
        self.sequence, self.colors = c.load_scenario(g('scenario_file').value)
        count = int(g('count').value)
        if count > 0:
            self.sequence = self.sequence[:count]
        self.spawn_x = float(g('spawn_x').value)
        self.spawn_y = float(g('spawn_y').value)
        self.spawn_z = float(g('spawn_z').value)
        self.jitter_y = float(g('jitter_y').value)
        self.size = float(g('size').value)
        self.mass = float(g('mass').value)
        self.start_delay = float(g('start_delay').value)
        self.spawn_delay = float(g('spawn_delay').value)
        random.seed(int(g('seed').value))

        self.index = 0
        self.line_state = ''
        self.ready_since = None
        self.in_flight = False     # spawned, line has not completed the cycle yet
        self.busy = False
        self.start_time = None

        world = g('world').value
        self.client = self.create_client(SpawnEntity, f'/world/{world}/create')
        self.pub = self.create_publisher(String, '/products/spawned', c.LATCHED_QOS)
        self.create_subscription(String, '/line/state', self.on_state, c.LATCHED_QOS)
        self.create_timer(0.2, self.tick)
        n_ok, n_nok = self.sequence.count('OK'), self.sequence.count('NOK')
        self.get_logger().info(f'Scenariusz: {len(self.sequence)} produktow ({n_ok} OK, '
                               f'{n_nok} NOK, {len(self.sequence) - n_ok - n_nok} '
                               'niejednoznacznych).')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        if msg.data == self.line_state:
            return
        self.line_state = msg.data
        if msg.data == c.WAIT_FOR_PRODUCT:
            self.ready_since = self.now()
        elif self.in_flight:
            self.in_flight = False   # the product reached the gate -> next one may follow
            self.ready_since = None

    def tick(self):
        if self.start_time is None:
            if self.get_clock().now().nanoseconds == 0:
                return   # waiting for /clock
            self.start_time = self.now()
        if self.busy or self.in_flight or self.index >= len(self.sequence):
            return
        if self.line_state != c.WAIT_FOR_PRODUCT or self.ready_since is None:
            return
        if self.now() - self.start_time < self.start_delay:
            return
        if self.now() - self.ready_since < self.spawn_delay:
            return
        if not self.client.service_is_ready():
            self.get_logger().info('Czekam na serwis spawn...', throttle_duration_sec=5.0)
            return
        self.spawn()

    def spawn(self):
        quality = self.sequence[self.index]
        name = c.product_name(self.index + 1)
        r, g, b = self.colors.get(quality, c.DEFAULT_COLORS['UNKNOWN'])
        inertia = self.mass * 2 * self.size ** 2 / 12.0
        req = SpawnEntity.Request()
        req.entity_factory.name = name
        req.entity_factory.allow_renaming = False
        req.entity_factory.sdf = PRODUCT_SDF.format(
            name=name, size=self.size, mass=self.mass, inertia=inertia, r=r, g=g, b=b)
        req.entity_factory.pose.position.x = self.spawn_x
        req.entity_factory.pose.position.y = self.spawn_y + random.uniform(
            -self.jitter_y, self.jitter_y)
        req.entity_factory.pose.position.z = self.spawn_z
        req.entity_factory.pose.orientation.w = 1.0
        self.busy = True
        future = self.client.call_async(req)
        future.add_done_callback(lambda f: self.on_spawned(f, name, quality))

    def on_spawned(self, future, name, quality):
        self.busy = False
        result = future.result()
        if result is None or not result.success:
            self.get_logger().error(f'Nie udalo sie dodac {name} - ponowie.')
            return
        self.index += 1
        self.in_flight = True
        self.pub.publish(String(data=f'{name}:{quality}'))
        self.get_logger().info(f'[{self.index}/{len(self.sequence)}] {name} ({quality})')
        if self.index >= len(self.sequence):
            self.get_logger().info('Wszystkie produkty ze scenariusza zostaly podane.')


def main(args=None):
    c.run(ProductSpawner, args)


if __name__ == '__main__':
    main()
