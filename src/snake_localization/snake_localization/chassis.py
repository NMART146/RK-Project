import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from snake_interfaces.msg import RPY
from snake_math.geometry import estimate_orientation
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


def array(items, fields='xyz'):
    return np.array([[getattr(item, f) for f in fields] for item in items])


def transform(stamp, parent, child, rotation, position=(0, 0, 0)):
    msg = TransformStamped(child_frame_id=child)
    msg.header.stamp, msg.header.frame_id = stamp, parent
    t, r = msg.transform.translation, msg.transform.rotation
    t.x, t.y, t.z = map(float, position)
    r.x, r.y, r.z, r.w = map(float, rotation.as_quat())
    return msg


class ChassisNode(Node):
    def __init__(self, name):
        super().__init__(name)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.rpy_pub = self.create_publisher(RPY, '/rpy', 10)
        self.previous = None

    def estimate(self, base, link_up=False):
        try:
            links = [self.buffer.lookup_transform(base, f'link_{i}', Time()).transform for i in range(1, 11)]
        except TransformException as e:
            self.get_logger().warning(str(e), throttle_duration_sec=2.0)
            return None
        rotations = Rotation.from_quat(array([link.rotation for link in links], 'xyzw'))
        axes = rotations.as_matrix()
        centroids = array([link.translation for link in links]) - 0.05 * axes[:, :, 0]
        up = axes[:, :, 2].mean(axis=0) if link_up else (0.0, 0.0, 1.0)
        self.previous = estimate_orientation(centroids, axes[:, :, 0], self.previous, up)
        return centroids.mean(axis=0), Rotation.from_matrix(self.previous), rotations

    def publish_rpy(self, rotation):
        roll, pitch, yaw = map(float, rotation.as_euler('xyz'))
        self.rpy_pub.publish(RPY(roll=roll, pitch=pitch, yaw=yaw))


def run(node):
    rclpy.init()
    try:
        rclpy.spin(node())
    except KeyboardInterrupt:
        pass
