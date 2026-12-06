import math
import numpy as np
import time

from geometry_msgs.msg import Twist

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from geometry_msgs.msg import PointStamped
import tf2_geometry_msgs

from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation


# Each link's center in its own frame. The link frame sits at the joint and the
# link extends along -x, so the center (inertial origin) is 5 cm back.
CENTROID_IN_LINK = np.array([-0.05, 0.0, 0.0])


class VirtChassis(Node):

    def __init__(self):
        super().__init__('virt_chassis_pub')

        #define parameters (make this ros accessible soon)
        rate = 100
        link_count = 11
        self.reference_frame = 'link_1'

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.centroids = None

        self.timer = self.create_timer(1.0 / rate, self.tf_listener_callback)

        self.linknames = [f'link_{i}' for i in range(1, link_count)]
        self.Vlast = None

    def tf_listener_callback(self):
        
        centroids = np.zeros((len(self.linknames), 3))

        for i, link in enumerate(self.linknames):
            # The link's center, expressed in the link's own frame
            center = PointStamped()
            center.header.frame_id = link
            center.point.x = CENTROID_IN_LINK[0]   # -0.05
            # header.stamp left at 0 = "use the latest available transform"

            try:
                # Looks up link -> reference_frame and applies it to the point in one step
                p = self.tf_buffer.transform(center, self.reference_frame).point
            except TransformException as ex:
                # Normal right after startup, before /tf has data
                self.get_logger().info(
                    f'Could not transform {link} to {self.reference_frame}: {ex}',
                    throttle_duration_sec=2.0)
                return

            centroids[i] = [p.x, p.y, p.z]

        self.centroids = centroids

        geo_center = centroids.mean(axis=0) #gives per column means
        U, S, Vtrans = np.linalg.svd(centroids - geo_center, full_matrices=False) #full matricies reduces u
        V = Vtrans.T

        if self.Vlast is not None:
            if np.dot(V[:,0], self.Vlast[:,0]) < 0: V[:,0] = -V[:,0]
            if np.dot(V[:,1], self.Vlast[:,1]) < 0: V[:,1] = -V[:,1]
        else:
            if np.dot(V[:,0], centroids[0] - geo_center) < 0: V[:,0] = -V[:,0]  # first frame: x toward head
            if np.cross(V[:,0], V[:,1])[2] < 0: V[:,1] = -V[:,1] # ensure second axis is pointing up

        V[:,2] = np.cross(V[:, 0], V[:, 1])
        self.Vlast = V

        T = np.vstack([np.column_stack([V, geo_center]), #final virt chassis transform
                       [0, 0, 0, 1]])

        # ripped example code for transform publishing given a transform matrix
        t = TransformStamped()

        # Set timestamp and frame IDs
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.reference_frame      # parent: link_1 (T is expressed in this frame)
        t.child_frame_id = 'virtual_chassis'          # child: the new frame

        # Translation = last column of T (geo_center)
        t.transform.translation.x = T[0, 3]
        t.transform.translation.y = T[1, 3]
        t.transform.translation.z = T[2, 3]

        # Rotation = top-left 3x3 of T, converted to a quaternion
        qx, qy, qz, qw = Rotation.from_matrix(T[:3, :3]).as_quat()   # scipy order: x, y, z, w (same as ROS)
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)

    
        




def main():
    rclpy.init()
    node = VirtChassis()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()