import math
from numpy import np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from sensor_msgs.msg import JointState

#taken from an online dynamic publisher example
class DynamicFramePublisher(Node):

    def __init__(self):
        super().__init__('snake_virt_chassis_publisher')
        # Initialize the transform broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)
        self.joint_state_sub = self.subscription = self.create_subscription(
                JointState,
                'joint_states',
                self.joint_state_callback,
                10,
            )
        self.joint_state_latest_pos = None

        # Publish a transform every 0.05 seconds (20 Hz)
        self.timer = self.create_timer(0.05, self.broadcast_timer_callback)

        self.dl = 0.1

    def joint_state_callback(self, msg: JointState):
        self.joint_state_latest_pos = np.array(len(msg.position))
        for i, name in enumerate(msg.name):
            joint_state_latest_pos.append(msg.position[i]) if i < len(msg.position) else None

    def broadcast_timer_callback(self):
        t = TransformStamped()

        #virt chassis math

        #cumulative sum over the angles
        phi = [0, list(accumulate(joint_state_latest_pos))]

        #link points
        points = [zeros(1,3); cumsum(dl*[cos(phi)', sin(phi)', zeros(nJ+1,1)], 1)]

        # Set timestamp and frame IDs
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = 'robot_base'



        # Set translation (x, y, z in meters)
        t.transform.translation.x = math.cos(self.angle)
        t.transform.translation.y = math.sin(self.angle)
        t.transform.translation.z = 0.0

        # Set rotation as a quaternion (yaw rotation around Z axis)
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(self.angle / 2.0)
        t.transform.rotation.w = math.cos(self.angle / 2.0)

        # Send the transformation
        self.tf_broadcaster.sendTransform(t)
        self.angle += 0.05


    def main():
        rclpy.init()
        node = DynamicFramePublisher()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
        pass
            rclpy.shutdown()


        if __name__ == '__main__':
    main()