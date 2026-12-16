import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformBroadcaster, TransformException
from tf2_ros import TransformListener

from snake_interfaces.msg import RPY


from snake_math.geometry import (
    estimate_orientation, matrix_to_quaternion, quaternion_to_matrix, rotation_to_rpy,
)


class VirtualChassis(Node):
    def __init__(self):
        super().__init__('virtual_chassis')

        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('link_count', 10)
        self.declare_parameter('centroid_offset', -0.05)
        self.declare_parameter('update_rate', 50.0)
        self.declare_parameter('virtual_frame', 'virtual_chassis')

        self.world_frame = self.get_parameter('world_frame').value
        link_count = int(self.get_parameter('link_count').value)
        self.centroid_offset = float(self.get_parameter('centroid_offset').value)
        self.virtual_frame = self.get_parameter('virtual_frame').value
        update_rate = float(self.get_parameter('update_rate').value)

        if link_count < 3 or update_rate <= 0.0:
            raise ValueError('link_count must be >= 3 and update_rate must be > 0.')

        self.link_frames = [f'link_{i}' for i in range(1, link_count + 1)]
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.rpy_publisher = self.create_publisher(RPY, '/rpy', 10)
        self.previous_rotation = None
        self.timer = self.create_timer(1.0 / update_rate,
                                       self.calculate_virtual_chassis)

        self.get_logger().info(
            f'Estimating {self.virtual_frame} from {link_count} links in '
            f'{self.world_frame} at {update_rate:.1f} Hz.'
        )

    def get_link_geometry(self):
        centroids = []
        x_axes = []

        for frame in self.link_frames:
            transform = self.tf_buffer.lookup_transform(
                self.world_frame, frame, Time()
            ).transform

            translation = transform.translation
            rotation = quaternion_to_matrix([
                transform.rotation.x,
                transform.rotation.y,
                transform.rotation.z,
                transform.rotation.w,
            ])

            origin = np.array([translation.x, translation.y, translation.z])
            local_centroid = np.array([self.centroid_offset, 0.0, 0.0])
            centroids.append(origin + rotation @ local_centroid)
            x_axes.append(rotation[:, 0])

        return np.asarray(centroids), np.asarray(x_axes)

    def calculate_virtual_chassis(self):
        try:
            centroids, x_axes = self.get_link_geometry()
            center = np.mean(centroids, axis=0)
            rotation = estimate_orientation(
                centroids, x_axes, self.previous_rotation
            )
        except TransformException as ex:
            self.get_logger().warning(
                f'Waiting for link transforms: {ex}',
                throttle_duration_sec=2.0,
            )
            return
        except (ValueError, np.linalg.LinAlgError) as ex:
            self.get_logger().warning(
                f'Virtual chassis orientation unavailable: {ex}',
                throttle_duration_sec=2.0,
            )
            return

        self.previous_rotation = rotation.copy()
        roll, pitch, yaw = rotation_to_rpy(rotation)
        quaternion = matrix_to_quaternion(rotation)

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.world_frame
        transform.child_frame_id = self.virtual_frame
        transform.transform.translation.x = float(center[0])
        transform.transform.translation.y = float(center[1])
        transform.transform.translation.z = float(center[2])
        transform.transform.rotation.x = float(quaternion[0])
        transform.transform.rotation.y = float(quaternion[1])
        transform.transform.rotation.z = float(quaternion[2])
        transform.transform.rotation.w = float(quaternion[3])
        self.tf_broadcaster.sendTransform(transform)

        msg = RPY()
        msg.roll = roll
        msg.pitch = pitch
        msg.yaw = yaw
        self.rpy_publisher.publish(msg)

        self.get_logger().info(
            'Virtual chassis RPY [deg]: '
            f'{np.degrees(roll):.1f}, '
            f'{np.degrees(pitch):.1f}, '
            f'{np.degrees(yaw):.1f}',
            throttle_duration_sec=1.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = VirtualChassis()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
