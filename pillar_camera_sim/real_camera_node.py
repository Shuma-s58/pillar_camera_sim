"""Publish USB/UVC camera frames and manual pinhole intrinsics as ROS 2 topics.

Relative estimation uses the image only; calibrated intrinsics are optional.
The legacy absolute range estimator requires calibrated intrinsics.
"""
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo


class RealCameraNode(Node):
    def __init__(self):
        super().__init__('real_camera_node')
        defaults = {
            'device': '/dev/video0',
            'width': 800,
            'height': 600,
            'fps': 15.0,
            'fx': 0.0,
            'fy': 0.0,
            'cx': -1.0,
            'cy': -1.0,
            'frame_id': 'camera_optical_frame',
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        device = str(self.get_parameter('device').value)
        device_arg = int(device) if device.isdigit() else device
        self.cap = cv2.VideoCapture(device_arg, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError(f'Cannot open camera device: {device}')
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.p('width')))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.p('height')))
        self.cap.set(cv2.CAP_PROP_FPS, float(self.p('fps')))
        self.image_pub = self.create_publisher(Image, '/camera/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 10)
        self.failures = 0
        rate = max(0.5, float(self.p('fps')))
        self.create_timer(1.0 / rate, self.publish_frame)
        self.get_logger().info(f'Opened camera {device}; relative estimation does not require focal length.')

    def p(self, name):
        return self.get_parameter(name).value

    def publish_frame(self):
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.failures += 1
            if self.failures % 30 == 1:
                self.get_logger().warning('Camera read failed; check device / permissions.')
            return
        self.failures = 0
        h, w = frame.shape[:2]
        if w <= 0 or h <= 0:
            return
        if frame.ndim == 2:
            frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
        elif frame.shape[2] == 4:
            frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
        frame = frame.copy(order='C')
        stamp = self.get_clock().now().to_msg()
        frame_id = str(self.p('frame_id'))
        image = Image()
        image.header.stamp = stamp
        image.header.frame_id = frame_id
        image.height, image.width = h, w
        image.encoding = 'bgr8'
        image.is_bigendian = 0
        image.step = w * 3
        image.data = frame.tobytes()
        self.image_pub.publish(image)

        fx, fy = float(self.p('fx')), float(self.p('fy'))
        cx = float(self.p('cx')) if float(self.p('cx')) >= 0 else w / 2.0
        cy = float(self.p('cy')) if float(self.p('cy')) >= 0 else h / 2.0
        info = CameraInfo()
        info.header = image.header
        info.width, info.height = w, h
        info.distortion_model = 'plumb_bob'
        # Placeholder zero-distortion: only correct if images are rectified or lens distortion is negligible.
        info.d = [0.0] * 5
        if fx > 0 and fy > 0:
            info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        else:
            info.k = [0.0] * 9
            info.r = [0.0] * 9
            info.p = [0.0] * 12
        self.info_pub.publish(info)

    def destroy_node(self):
        if hasattr(self, 'cap'):
            self.cap.release()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RealCameraNode()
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
