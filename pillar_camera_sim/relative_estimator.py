"""ROS 2 adapter: save a reference from Florence-2 and estimate relative motion."""
import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .relative_geometry import observation_from_detections, estimate_relative


class RelativeEstimator(Node):
    def __init__(self):
        super().__init__('relative_estimator')
        defaults = {
            'initial_distance_m': 0.0,
            'pillar_spacing_m': 0.66,
            'min_separation_px': 10.0,
            'max_detection_age_sec': 60.0,
            'auto_reference': True,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.reference = None
        self.reference_stamp = None
        self.scales = (0.0, 0.0)
        self.pending = bool(self.p('auto_reference'))
        self.not_before = self.now_ns()
        self.last_stamp = None
        self.last_valid = False
        self.publisher = self.create_publisher(String, '/camera/relative_estimate', 10)
        self.create_subscription(String, '/florence2/detections', self.on_detection, 10)
        self.create_service(Trigger, '/camera/reset_reference', self.reset_reference)
        self.create_timer(0.5, self.watchdog)
        self.get_logger().info('Relative estimator ready. Keep the camera still until the reference is saved.')

    def p(self, key):
        return self.get_parameter(key).value

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def max_age_ns(self):
        value = float(self.p('max_detection_age_sec'))
        if not math.isfinite(value) or value <= 0:
            raise ValueError('max_detection_age_sec must be positive')
        return int(value * 1e9)

    @staticmethod
    def stamp(payload):
        sec, nano = payload['stamp_sec'], payload['stamp_nanosec']
        if not isinstance(sec, int) or not isinstance(nano, int) or not 0 <= nano < 10**9:
            raise ValueError('Invalid source timestamp')
        stamp = sec * 10**9 + nano
        if stamp <= 0:
            raise ValueError('Missing source timestamp')
        return stamp

    def publish(self, valid, reason, stamp=None, observation=None, values=None):
        data = {
            'valid': valid,
            'reference_initialized': self.reference is not None,
            'reference_pending': self.pending,
            'reason': reason,
            'stamp_sec': stamp // 10**9 if stamp is not None else None,
            'stamp_nanosec': stamp % 10**9 if stamp is not None else None,
            'reference_stamp_sec': self.reference_stamp // 10**9 if self.reference_stamp is not None else None,
            'reference_stamp_nanosec': self.reference_stamp % 10**9 if self.reference_stamp is not None else None,
            'initial_distance_m': self.scales[0] if self.reference is not None and self.scales[0] > 0 else None,
            'pillar_spacing_m': self.scales[1] if self.reference is not None and self.scales[1] > 0 else None,
            'reference_separation_px': self.reference.separation_px if self.reference is not None else None,
            'reference_offset_px': self.reference.offset_px if self.reference is not None else None,
            'current_separation_px': observation.separation_px if observation is not None else None,
            'current_offset_px': observation.offset_px if observation is not None else None,
            'range_ratio': None, 'approach_ratio': None, 'right_ratio': None,
            'forward_m': None, 'right_m': None, 'current_range_m': None,
        }
        if values is not None:
            data.update(values)
        self.publisher.publish(String(data=json.dumps(data, allow_nan=False)))
        self.last_valid = valid

    def reset_reference(self, request, response):
        # Reject frames captured before this service request, even if inference finishes later.
        self.reference = None
        self.reference_stamp = None
        self.scales = (0.0, 0.0)
        self.pending = True
        self.not_before = self.now_ns()
        self.last_stamp = None
        self.publish(False, 'waiting_for_new_reference')
        response.success = True
        response.message = 'Reference reset requested; the next fresh valid two-pillar frame will be saved.'
        return response

    def on_detection(self, msg):
        stamp = None
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                raise ValueError('Expected detection object')
            stamp = self.stamp(payload)
            now = self.now_ns()
            if stamp < self.not_before or (self.last_stamp is not None and stamp <= self.last_stamp):
                # A delayed frame must not replace a newer result or become a reference.
                return
            if stamp > now or now - stamp > self.max_age_ns():
                self.publish(False, 'stale_or_future_detection', stamp)
                return
            self.last_stamp = stamp
            if payload.get('error'):
                self.publish(False, 'inference_failed: ' + str(payload['error']), stamp)
                return
            minimum = float(self.p('min_separation_px'))
            if not math.isfinite(minimum) or minimum <= 0:
                raise ValueError('min_separation_px must be positive')
            current = observation_from_detections(payload, minimum)
            if self.reference is None:
                if not self.pending:
                    self.publish(False, 'reference_not_initialized', stamp, current)
                    return
                scales = (float(self.p('initial_distance_m')), float(self.p('pillar_spacing_m')))
                # Validate before committing the reference.
                values = estimate_relative(current, current, *scales)
                self.reference = current
                self.reference_stamp = stamp
                self.scales = scales
                self.pending = False
                self.get_logger().info(f'Reference saved: separation={current.separation_px:.1f}px, offset={current.offset_px:+.1f}px')
                self.publish(True, 'reference_saved', stamp, current, values)
                return
            values = estimate_relative(self.reference, current, *self.scales)
            self.publish(True, 'ok', stamp, current, values)
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            self.publish(False, str(exc), stamp)

    def watchdog(self):
        # Florence may fail without publishing detections. Never keep a valid result indefinitely.
        if self.last_valid and self.last_stamp is not None:
            try:
                age = self.now_ns() - self.last_stamp
                if age < 0 or age > self.max_age_ns():
                    self.publish(False, 'detection_timeout', self.last_stamp)
            except ValueError as exc:
                self.publish(False, str(exc), self.last_stamp)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RelativeEstimator()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
