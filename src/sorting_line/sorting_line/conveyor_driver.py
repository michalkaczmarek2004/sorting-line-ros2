"""
conveyor_driver - /conveyor/command (Bool START/STOP) -> belt velocity for Gazebo.

Publishes std_msgs/Float64 on /conveyor/belt_velocity, bridged to the TrackController
topic /model/conveyor/link/base_link/track_cmd_vel. The command is re-sent periodically
so a message lost during start-up of the bridge does not leave the belt in a wrong state.
"""

from rclpy.node import Node
from sorting_line import common as c
from std_msgs.msg import Bool, Float64


class ConveyorDriver(Node):

    def __init__(self):
        super().__init__('conveyor_driver')
        self.declare_parameter('speed', 0.15)   # m/s
        self.speed = float(self.get_parameter('speed').value)
        self.enabled = False
        self.vel_pub = self.create_publisher(Float64, '/conveyor/belt_velocity', 10)
        self.state_pub = self.create_publisher(Bool, '/conveyor/running', c.LATCHED_QOS)
        # Reliable + transient local: receives the last command latched by line_manager.
        self.create_subscription(Bool, '/conveyor/command', self.on_command, c.LATCHED_QOS)
        self.create_subscription(Bool, '/conveyor/command_manual', self.on_command, 10)
        self.create_timer(0.5, self.send)
        self.send()

    def on_command(self, msg):
        if msg.data != self.enabled:
            self.get_logger().info('Tasma START' if msg.data else 'Tasma STOP')
        self.enabled = msg.data
        self.send()

    def send(self):
        self.vel_pub.publish(Float64(data=self.speed if self.enabled else 0.0))
        self.state_pub.publish(Bool(data=self.enabled))


def main(args=None):
    c.run(ConveyorDriver, args)


if __name__ == '__main__':
    main()
