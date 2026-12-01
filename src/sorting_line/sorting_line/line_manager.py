"""
line_manager - state machine of the sorting line (sections 4, 5, 12 of the spec).

States:
    WAIT_FOR_PRODUCT -> STOP_CONVEYOR -> INSPECT -> WAIT_AT_PICK_ZONE -> PICK
    -> (robot does PLACE_OK / PLACE_NOK) -> RESUME_CONVEYOR -> WAIT_FOR_PRODUCT
    any failure / timeout -> ERROR (conveyor stopped, call /line/reset)

MVP mode (defaults, identical to the spec skeleton - one product per cycle):
    /quality_result 'OK'|'NOK'  -> stop conveyor, /robot/pick_request
    /robot/pick_done true       -> resume conveyor
    /robot/pick_done false      -> ERROR

Full mode (``require_gate_trigger`` and ``require_pick_zone`` = true, used in Gazebo):
    /gate/product_detected id   -> stop conveyor, INSPECT (wait for /quality_result)
    /quality_result             -> resume conveyor, WAIT_AT_PICK_ZONE
    /pick_zone/product_detected id (must match) -> stop conveyor, PICK
"""

import json

from rclpy.node import Node
from sorting_line import common as c
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class LineManager(Node):

    def __init__(self, **node_kwargs):
        super().__init__('line_manager', **node_kwargs)
        self.declare_parameter('require_gate_trigger', False)
        self.declare_parameter('require_pick_zone', False)
        # What to do with a result that is not OK/NOK: 'NOK' (reject), 'ERROR' or 'IGNORE'
        self.declare_parameter('unknown_policy', 'NOK')
        self.declare_parameter('inspect_timeout', 10.0)      # gate trigger -> quality result
        self.declare_parameter('transfer_timeout', 30.0)     # quality -> product in pick zone
        self.declare_parameter('robot_timeout', 90.0)        # pick request -> pick done
        self.declare_parameter('arrival_timeout', 0.0)       # spawn -> gate (0 = disabled)
        self.declare_parameter('command_republish_period', 0.0)  # 0 = publish on change only
        self.declare_parameter('expected_products', 0)       # >0: FINISHED after N sorted

        p = self.get_parameter
        self.require_gate = p('require_gate_trigger').value
        self.require_pick_zone = p('require_pick_zone').value
        self.unknown_policy = str(p('unknown_policy').value).upper()
        self.inspect_timeout = float(p('inspect_timeout').value)
        self.transfer_timeout = float(p('transfer_timeout').value)
        self.robot_timeout = float(p('robot_timeout').value)
        self.arrival_timeout = float(p('arrival_timeout').value)
        self.expected_products = int(p('expected_products').value)

        self.state = None
        self.state_since = self.now()
        self.conveyor_enabled = None
        self.product_id = ''
        self.quality = ''
        self.cycle_start = None
        self.waiting_spawn = None       # (name, time) of a spawned product not yet at the gate
        self.counter = 0
        self.stats = {'sorted': 0, 'OK': 0, 'NOK': 0, 'errors': 0, 'cycle_times': []}

        self.conveyor_pub = self.create_publisher(Bool, '/conveyor/command', c.LATCHED_QOS)
        self.robot_pub = self.create_publisher(String, '/robot/pick_request', 10)
        self.state_pub = self.create_publisher(String, '/line/state', c.LATCHED_QOS)
        self.product_pub = self.create_publisher(String, '/line/current_product', c.LATCHED_QOS)
        self.event_pub = self.create_publisher(String, '/line/event', 10)
        self.error_pub = self.create_publisher(String, '/line/error', c.LATCHED_QOS)

        self.create_subscription(String, '/quality_result', self.on_quality, 10)
        self.create_subscription(Bool, '/robot/pick_done', self.on_done, 10)
        self.create_subscription(String, '/gate/product_detected', self.on_gate, 10)
        self.create_subscription(String, '/pick_zone/product_detected', self.on_pick_zone, 10)
        self.create_subscription(String, '/products/spawned', self.on_spawned, c.LATCHED_QOS)
        self.create_service(Trigger, '/line/reset', self.on_reset)

        self.create_timer(0.1, self.check_timeouts)
        period = float(p('command_republish_period').value)
        if period > 0.0:
            self.create_timer(period, self.republish)

        self.set_state(c.WAIT_FOR_PRODUCT)
        self.set_conveyor(True)
        mode = 'pelny (bramka + strefa odbioru)' if self.require_gate else 'MVP'
        self.get_logger().info(f'Linia gotowa [{mode}]. Czekam na produkt / wynik bramki.')

    # ------------------------------------------------------------------ helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state):
        if state != self.state:
            self.get_logger().info(f'[{self.state} -> {state}]')
        self.state = state
        self.state_since = self.now()
        self.state_pub.publish(String(data=state))

    def set_conveyor(self, enabled):
        self.conveyor_enabled = enabled
        self.conveyor_pub.publish(Bool(data=enabled))

    def republish(self):
        if self.conveyor_enabled is not None:
            self.conveyor_pub.publish(Bool(data=self.conveyor_enabled))

    def event(self, **data):
        self.event_pub.publish(String(data=json.dumps(data)))

    def fail(self, reason):
        self.stats['errors'] += 1
        self.set_conveyor(False)
        self.set_state(c.ERROR)
        self.error_pub.publish(String(data=reason))
        self.event(event='error', product=self.product_id, reason=reason)
        self.get_logger().error(f'BLAD: {reason}. Linia zatrzymana (ros2 service call '
                                f'/line/reset std_srvs/srv/Trigger po usunieciu przyczyny).')

    def new_product(self, product_id=''):
        self.counter += 1
        self.product_id = product_id or c.product_name(self.counter)
        self.quality = ''
        self.cycle_start = self.now()
        self.product_pub.publish(String(data=self.product_id))

    def request_pick(self):
        self.set_conveyor(False)
        self.set_state(c.PICK)
        self.robot_pub.publish(String(data=self.quality))
        self.get_logger().info(f'Zlecono odbior produktu {self.product_id}: {self.quality}')

    # ------------------------------------------------------------------ callbacks
    def on_spawned(self, msg):
        name = msg.data.split(':')[0]
        self.waiting_spawn = (name, self.now())

    def on_gate(self, msg):
        product_id = msg.data.strip()
        if not self.require_gate:
            return
        if self.state != c.WAIT_FOR_PRODUCT:
            self.get_logger().warn(f'Bramka wykryla {product_id} w stanie {self.state} - pomijam.')
            return
        self.waiting_spawn = None
        self.new_product(product_id)
        self.set_state(c.STOP_CONVEYOR)
        self.set_conveyor(False)
        self.set_state(c.INSPECT)
        self.get_logger().info(f'Produkt {product_id} w bramce - kontrola jakosci.')

    def on_quality(self, msg):
        quality = msg.data.strip().upper()
        expected_state = c.INSPECT if self.require_gate else c.WAIT_FOR_PRODUCT
        if self.state != expected_state:
            self.get_logger().warn(f'Pominieto wynik {quality}: stan {self.state} '
                                   '(robot zajety lub brak produktu w bramce).')
            return
        if quality not in c.VALID_QUALITIES:
            if self.unknown_policy == 'NOK':
                self.get_logger().warn(f'Niejednoznaczna ocena "{quality}" -> traktuje jako NOK.')
                quality = 'NOK'
            elif self.unknown_policy == 'ERROR':
                if not self.require_gate:
                    self.new_product()
                self.fail(f'niejednoznaczna ocena bramki: {quality}')
                return
            else:
                self.get_logger().warn(f'Nieznana ocena: {quality}')
                return

        if not self.require_gate:
            self.new_product()
            self.set_state(c.STOP_CONVEYOR)
        self.quality = quality
        self.event(event='inspected', product=self.product_id, quality=quality)

        if self.require_pick_zone:
            self.set_conveyor(True)
            self.set_state(c.WAIT_AT_PICK_ZONE)
            self.get_logger().info(f'{self.product_id} = {quality}. Transport do strefy odbioru.')
        else:
            self.request_pick()

    def on_pick_zone(self, msg):
        product_id = msg.data.strip()
        if not self.require_pick_zone or self.state != c.WAIT_AT_PICK_ZONE:
            return
        if product_id != self.product_id:
            self.fail(f'w strefie odbioru jest {product_id}, oczekiwano {self.product_id}')
            return
        self.request_pick()

    def on_done(self, msg):
        if self.state != c.PICK:
            self.get_logger().warn('Potwierdzenie robota poza stanem PICK - pomijam.')
            return
        if not msg.data:
            self.fail(f'robot nie odlozyl produktu {self.product_id}')
            return
        cycle = self.now() - self.cycle_start if self.cycle_start is not None else 0.0
        self.stats['sorted'] += 1
        self.stats[self.quality] += 1
        self.stats['cycle_times'].append(cycle)
        self.event(event='sorted', product=self.product_id, quality=self.quality,
                   cycle_time=round(cycle, 2))
        self.set_state(c.RESUME_CONVEYOR)
        self.get_logger().info(
            f'Produkt {self.product_id} odlozony do {self.quality} (cykl {cycle:.1f} s, '
            f'razem {self.stats["sorted"]}: OK={self.stats["OK"]} NOK={self.stats["NOK"]}). '
            'Wznowiono tasme.')
        if self.expected_products and self.stats['sorted'] >= self.expected_products:
            self.finish()
            return
        self.set_conveyor(True)
        self.set_state(c.WAIT_FOR_PRODUCT)

    def finish(self):
        self.set_conveyor(False)
        self.set_state(c.FINISHED)
        times = self.stats['cycle_times']
        mean = sum(times) / len(times) if times else 0.0
        self.get_logger().info(
            f'KONIEC: posortowano {self.stats["sorted"]} szt. (OK={self.stats["OK"]}, '
            f'NOK={self.stats["NOK"]}), bledy={self.stats["errors"]}, '
            f'sredni czas cyklu {mean:.1f} s.')
        self.event(event='finished', sorted=self.stats['sorted'], ok=self.stats['OK'],
                   nok=self.stats['NOK'], errors=self.stats['errors'],
                   mean_cycle_time=round(mean, 2))

    def on_reset(self, request, response):
        if self.state != c.ERROR:
            response.success = False
            response.message = f'Linia nie jest w stanie ERROR (stan: {self.state}).'
            return response
        self.product_id = ''
        self.quality = ''
        self.waiting_spawn = None
        self.set_state(c.WAIT_FOR_PRODUCT)
        self.set_conveyor(True)
        self.error_pub.publish(String(data=''))
        response.success = True
        response.message = 'Linia wznowiona.'
        self.get_logger().info('Reset - linia wznowiona.')
        return response

    def check_timeouts(self):
        elapsed = self.now() - self.state_since
        if self.state == c.INSPECT and elapsed > self.inspect_timeout:
            self.fail(f'brak wyniku kontroli dla {self.product_id} ({self.inspect_timeout:.0f} s)')
        elif self.state == c.WAIT_AT_PICK_ZONE and elapsed > self.transfer_timeout:
            self.fail(f'{self.product_id} nie dotarl do strefy odbioru '
                      f'({self.transfer_timeout:.0f} s)')
        elif self.state == c.PICK and elapsed > self.robot_timeout:
            self.fail(f'robot nie potwierdzil cyklu ({self.robot_timeout:.0f} s)')
        elif (self.state == c.WAIT_FOR_PRODUCT and self.arrival_timeout > 0.0
              and self.waiting_spawn is not None
              and self.now() - self.waiting_spawn[1] > self.arrival_timeout):
            name = self.waiting_spawn[0]
            self.waiting_spawn = None
            self.product_id = name
            self.fail(f'{name} nie dotarl do bramki ({self.arrival_timeout:.0f} s)')


def main(args=None):
    c.run(LineManager, args)


if __name__ == '__main__':
    main()
