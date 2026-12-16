import numpy as np
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64

from snake_localization.chassis import ChassisNode, array, run, transform


class MultiImuFusion(ChassisNode):
    def __init__(self):
        super().__init__('multi_imu_fusion')
        self.imu_pub = self.create_publisher(Imu, '/snake/imu/fused', 20)
        self.distance_pub = self.create_publisher(Float64, '/snake/distance', 20)
        self.velocity, self.distance, self.last = np.zeros(2), 0.0, None
        subscribers = [Subscriber(self, Imu, f'/snakebot/link_{i}/imu', qos_profile=qos_profile_sensor_data)
                       for i in range(1, 11)]
        self.sync = ApproximateTimeSynchronizer(subscribers, 10, 0.03)
        self.sync.registerCallback(self.fuse)

    def fuse(self, *imus):
        if not (result := self.estimate('link_1', link_up=True)):
            return
        center, body, links = result
        links = body.inv() * links
        orientations = Rotation.from_quat(array([imu.orientation for imu in imus], 'xyzw'))
        rotation = (orientations * links.inv()).mean()
        gyro = links.apply(array([imu.angular_velocity for imu in imus])).mean(axis=0)
        accel = links.apply(array([imu.linear_acceleration for imu in imus])).mean(axis=0)
        stamp = imus[0].header.stamp

        fused = Imu()
        fused.header.stamp, fused.header.frame_id = stamp, 'virtual_chassis'
        q, w, a = fused.orientation, fused.angular_velocity, fused.linear_acceleration
        q.x, q.y, q.z, q.w = map(float, rotation.as_quat())
        w.x, w.y, w.z = map(float, gyro)
        a.x, a.y, a.z = map(float, accel)
        self.imu_pub.publish(fused)

        self.integrate(Time.from_msg(stamp).nanoseconds * 1e-9, rotation.apply(accel)[:2])
        self.publish_rpy(rotation)
        self.broadcaster.sendTransform([
            transform(stamp, 'link_1', 'virtual_chassis', body, center),
            transform(stamp, 'odom_imu', 'virtual_chassis_attitude', rotation),
        ])

    def integrate(self, time, accel):
        dt = time - self.last[0] if self.last else 0.0
        if 0 < dt <= 0.5:
            velocity = self.velocity + (self.last[1] + accel) * dt / 2
            self.distance += float(np.linalg.norm(self.velocity) + np.linalg.norm(velocity)) * dt / 2
            self.velocity = velocity
        else:
            self.velocity = np.zeros(2)
        self.last = time, accel
        self.distance_pub.publish(Float64(data=self.distance))


def main():
    run(MultiImuFusion)
