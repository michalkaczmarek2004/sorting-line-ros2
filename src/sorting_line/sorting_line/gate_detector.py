"""
gate_detector - quality inspection at the gate (section 11 of the spec).

Trigger: /gate/product_detected (product ID from the presence sensor). The line manager
stops the belt; the detector waits ``settle_time``, evaluates ``frames`` camera images and
publishes ONE result per product on /quality_result ('OK' | 'NOK' | 'UNKNOWN').

mode = 'camera'  : OpenCV HSV - ROI in the image centre, share of green / red pixels.
mode = 'scenario': quality read from /products/spawned (ground truth from the spawner).
"""

import json

import cv2
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image
from sorting_line import common as c
from std_msgs.msg import String


def image_to_bgr(msg):
    """sensor_msgs/Image (rgb8 / bgr8) -> numpy BGR array without cv_bridge."""
    channels = 3
    data = np.frombuffer(msg.data, dtype=np.uint8)
    img = data.reshape((msg.height, msg.step // channels, channels))[:, :msg.width, :]
    if msg.encoding.lower() in ('rgb8', 'r8g8b8'):
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    return img


def classify(bgr, roi_fraction=0.4, min_object_ratio=0.05, min_color_ratio=0.7):
    """Return (quality, details) for one image."""
    h, w = bgr.shape[:2]
    rh, rw = int(h * roi_fraction), int(w * roi_fraction)
    y0, x0 = (h - rh) // 2, (w - rw) // 2
    roi = bgr[y0:y0 + rh, x0:x0 + rw]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    hue, sat, val = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

    colored = (sat > 90) & (val > 50)            # product pixels (belt is dark grey)
    green = colored & (hue >= 40) & (hue <= 85)
    red = colored & ((hue <= 8) | (hue >= 172))
    n_roi = float(roi.shape[0] * roi.shape[1])
    n_obj = float(np.count_nonzero(colored))
    details = {
        'object_ratio': round(n_obj / n_roi, 3),
        'green_ratio': round(np.count_nonzero(green) / n_obj, 3) if n_obj else 0.0,
        'red_ratio': round(np.count_nonzero(red) / n_obj, 3) if n_obj else 0.0,
    }
    if n_obj / n_roi < min_object_ratio:
        return 'UNKNOWN', dict(details, reason='no product in ROI')
    if details['green_ratio'] >= min_color_ratio:
        return 'OK', details
    if details['red_ratio'] >= min_color_ratio:
        return 'NOK', details
    return 'UNKNOWN', dict(details, reason='ambiguous colour')


class GateDetector(Node):

    def __init__(self):
        super().__init__('gate_detector')
        self.declare_parameter('mode', 'camera')
        self.declare_parameter('image_topic', '/gate/image')
        self.declare_parameter('settle_time', 0.8)
        self.declare_parameter('frames', 3)
        self.declare_parameter('roi_fraction', 0.4)
        self.declare_parameter('min_object_ratio', 0.05)
        self.declare_parameter('min_color_ratio', 0.7)
        self.declare_parameter('save_images_dir', '')

        g = self.get_parameter
        self.mode = g('mode').value
        self.settle_time = float(g('settle_time').value)
        self.frames = int(g('frames').value)
        self.roi_fraction = float(g('roi_fraction').value)
        self.min_object_ratio = float(g('min_object_ratio').value)
        self.min_color_ratio = float(g('min_color_ratio').value)
        self.save_dir = g('save_images_dir').value

        self.truth = {}
        self.pending = None       # product ID under inspection
        self.trigger_time = None
        self.votes = []
        self.done = set()

        self.pub = self.create_publisher(String, '/quality_result', 10)
        self.detail_pub = self.create_publisher(String, '/gate/inspection', 10)
        self.create_subscription(String, '/gate/product_detected', self.on_trigger, 10)
        self.create_subscription(String, '/products/spawned', self.on_spawned, c.LATCHED_QOS)
        if self.mode == 'camera':
            self.create_subscription(Image, g('image_topic').value, self.on_image, 5)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'Bramka kontroli jakosci, tryb: {self.mode}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_spawned(self, msg):
        name, _, quality = msg.data.partition(':')
        self.truth[name] = quality

    def on_trigger(self, msg):
        product_id = msg.data.strip()
        if product_id in self.done or self.pending is not None:
            return   # one detection = one decision
        self.pending = product_id
        self.trigger_time = self.now()
        self.votes = []

    def tick(self):
        if self.pending is None or self.mode != 'scenario':
            return
        if self.now() - self.trigger_time < self.settle_time:
            return
        quality = self.truth.get(self.pending, 'UNKNOWN')
        quality = quality if quality in c.VALID_QUALITIES else 'UNKNOWN'
        self.publish(quality, {'source': 'scenario'})

    def on_image(self, msg):
        if self.pending is None or self.now() - self.trigger_time < self.settle_time:
            return
        bgr = image_to_bgr(msg)
        quality, details = classify(bgr, self.roi_fraction, self.min_object_ratio,
                                    self.min_color_ratio)
        self.votes.append((quality, details))
        if self.save_dir:
            cv2.imwrite(f'{self.save_dir}/{self.pending}_{len(self.votes)}.png', bgr)
        if len(self.votes) < self.frames:
            return
        results = [v[0] for v in self.votes]
        best = max(set(results), key=results.count)
        if results.count(best) <= len(results) // 2:
            best = 'UNKNOWN'   # no majority -> ambiguous reading
        self.publish(best, {'votes': results, **self.votes[-1][1]})

    def publish(self, quality, details):
        product_id = self.pending
        self.pending = None
        self.done.add(product_id)
        self.pub.publish(String(data=quality))
        self.detail_pub.publish(String(data=json.dumps(
            {'product': product_id, 'quality': quality, **details})))
        truth = self.truth.get(product_id, '?')
        self.get_logger().info(f'{product_id}: {quality} (prawda: {truth}) {details}')


def main(args=None):
    c.run(GateDetector, args)


if __name__ == '__main__':
    main()
