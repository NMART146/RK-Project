import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64
from snake_interfaces.msg import RPY
from snake_math.geometry import (
    estimate_orientation,
    matrix_to_quaternion,
    quaternion_to_matrix,
    rotation_to_rpy,
)
from tf2_ros import Buffer, TransformBroadcaster, TransformException
from tf2_ros import TransformListener


def normalize_quaternion(q):
    q = np.asarray(q, dtype=float)
    n = np.linalg.norm(q)
    if n < 1.0e-9:
        raise ValueError('zero-norm quaternion')
    return q / n


def average_quaternions(quaternions, reference=None):
    ref = normalize_quaternion(quaternions[0] if reference is None else reference)
    aligned = []
    for value in quaternions:
        q = normalize_quaternion(value)
        if np.dot(q, ref) < 0.0:
            q = -q
        aligned.append(q)
    matrix = sum(np.outer(q, q) for q in aligned) / len(aligned)
    values, vectors = np.linalg.eigh(matrix)
    result = vectors[:, int(np.argmax(values))]
    if np.dot(result, ref) < 0.0:
        result = -result
    return normalize_quaternion(result)


def skew(v):
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ], dtype=float)


def orthonormalize_rotation(rotation):
    u, _, vt = np.linalg.svd(rotation)
    r = u @ vt
    if np.linalg.det(r) < 0.0:
        u[:, -1] *= -1.0
        r = u @ vt
    return r


def exp_so3(vec):
    vec = np.asarray(vec, dtype=float)
    angle = float(np.linalg.norm(vec))
    if angle < 1.0e-9:
        return orthonormalize_rotation(np.eye(3) + skew(vec))
    axis = vec / angle
    k = skew(axis)
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)


def log_so3(rotation):
    q = matrix_to_quaternion(rotation)
    if q[3] < 0.0:
        q = -q
    v = q[:3]
    sin_half = float(np.linalg.norm(v))
    if sin_half < 1.0e-9:
        return 2.0 * v
    angle = 2.0 * float(np.arctan2(sin_half, np.clip(q[3], -1.0, 1.0)))
    return (angle / sin_half) * v


def rotation_from_gravity(accel):
    norm = float(np.linalg.norm(accel))
    if norm < 1.0e-6:
        return np.eye(3)
    u = np.asarray(accel, dtype=float) / norm
    pitch = float(np.arcsin(np.clip(-u[0], -1.0, 1.0)))
    roll = float(np.arctan2(u[1], u[2]))
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    return ry @ rx


def sample_covariance_3x3(vectors, min_variance=0.0):
    arr = np.asarray(vectors, dtype=float)
    if arr.ndim != 2 or arr.shape[0] < 2:
        return np.eye(3, dtype=float) * float(min_variance)
    centered = arr - np.mean(arr, axis=0)
    cov = (centered.T @ centered) / (arr.shape[0] - 1)
    return cov + np.eye(3, dtype=float) * float(min_variance)


def compute_orientation_spread(fused_rotation, candidate_rotations):
    if len(candidate_rotations) < 2:
        return np.zeros((3, 3), dtype=float)
    residuals = [log_so3(fused_rotation.T @ rot) for rot in candidate_rotations]
    arr = np.asarray(residuals, dtype=float)
    return (arr.T @ arr) / (len(residuals) - 1)


def align_link_measurements(
    link_measurements,
    link_rotations_in_vc,
    link_positions_in_vc=None,
    link_rel_omegas_in_vc=None,
    reference_quaternion=None,
):
    gyros = []
    accels_raw = []
    candidate_rotations = []
    candidate_quaternions = []
    indices = []

    for idx, meas in link_measurements.items():
        if idx not in link_rotations_in_vc:
            continue
        r_vc_i = link_rotations_in_vc[idx]
        omega_i = r_vc_i @ np.asarray(meas['gyro'], dtype=float)
        if link_rel_omegas_in_vc is not None and idx in link_rel_omegas_in_vc:
            omega_i = omega_i - np.asarray(link_rel_omegas_in_vc[idx], dtype=float)
        gyros.append(omega_i)
        accels_raw.append((idx, r_vc_i @ np.asarray(meas['accel'], dtype=float)))
        indices.append(idx)

        q_in = meas.get('orientation')
        if q_in is not None:
            r_w_i = quaternion_to_matrix(q_in)
            r_w_vc_i = r_w_i @ r_vc_i.T
            candidate_rotations.append(r_w_vc_i)
            candidate_quaternions.append(matrix_to_quaternion(r_w_vc_i))

    if not gyros:
        raise ValueError('no matching link measurements')

    gyro_vc = np.mean(gyros, axis=0)
    gyro_cov = sample_covariance_3x3(gyros)

    accels = []
    for idx, accel_i in accels_raw:
        if link_positions_in_vc is not None and idx in link_positions_in_vc:
            p_i = np.asarray(link_positions_in_vc[idx], dtype=float)
            centripetal = np.cross(gyro_vc, np.cross(gyro_vc, p_i))
            accel_i = accel_i - centripetal
        accels.append(accel_i)

    accel_vc = np.mean(accels, axis=0)
    accel_cov = sample_covariance_3x3(accels)

    if candidate_quaternions:
        q_meas = average_quaternions(
            candidate_quaternions, reference=reference_quaternion
        )
        r_meas = quaternion_to_matrix(q_meas)
        orient_spread = compute_orientation_spread(r_meas, candidate_rotations)
        orient_meas_cov = orient_spread / max(1, len(candidate_rotations))
    else:
        q_meas = None
        r_meas = None
        orient_meas_cov = None

    return {
        'gyro': gyro_vc,
        'gyro_cov': gyro_cov,
        'accel': accel_vc,
        'accel_cov': accel_cov,
        'measured_quaternion': q_meas,
        'measured_rotation': r_meas,
        'measured_orientation_cov': orient_meas_cov,
        'sensor_count': len(indices),
    }


class OrientationESKF:
    def __init__(
        self,
        gyro_noise=0.02,
        gyro_bias_noise=1.0e-4,
        accel_noise=0.15,
        accel_dynamic_gain=2.0,
        accel_gate=2.5,
        orientation_noise=0.02,
        gravity=9.80665,
    ):
        self.gyro_noise = float(gyro_noise)
        self.gyro_bias_noise = float(gyro_bias_noise)
        self.accel_noise = float(accel_noise)
        self.accel_dynamic_gain = float(accel_dynamic_gain)
        self.accel_gate = float(accel_gate)
        self.orientation_noise = float(orientation_noise)
        self.gravity = float(gravity)
        self.reset()

    def reset(self):
        self.rotation = np.eye(3, dtype=float)
        self.gyro_bias = np.zeros(3, dtype=float)
        self.covariance = np.diag([0.1, 0.1, 0.1, 0.01, 0.01, 0.01])
        self.initialized = False

    def initialize(self, accel, measured_rotation=None):
        if measured_rotation is not None:
            self.rotation = orthonormalize_rotation(measured_rotation)
            self.covariance = np.diag([0.01, 0.01, 0.01, 0.01, 0.01, 0.01])
        else:
            self.rotation = rotation_from_gravity(accel)
            self.covariance = np.diag([0.05, 0.05, 0.5, 0.01, 0.01, 0.01])
        self.gyro_bias = np.zeros(3, dtype=float)
        self.initialized = True

    def predict(self, gyro, dt):
        if not self.initialized or dt <= 0.0:
            return
        omega = np.asarray(gyro, dtype=float) - self.gyro_bias
        delta_r = exp_so3(omega * dt)
        self.rotation = orthonormalize_rotation(self.rotation @ delta_r)

        f = np.eye(6, dtype=float)
        f[:3, :3] = delta_r.T
        f[:3, 3:] = -np.eye(3, dtype=float) * float(dt)

        q = np.zeros((6, 6), dtype=float)
        q[:3, :3] = (self.gyro_noise ** 2) * float(dt) * np.eye(3, dtype=float)
        q[3:, 3:] = (self.gyro_bias_noise ** 2) * float(dt) * np.eye(3, dtype=float)

        self.covariance = f @ self.covariance @ f.T + q
        self.covariance = 0.5 * (self.covariance + self.covariance.T)

    def _update(self, h, residual, r_meas):
        p = self.covariance
        s = h @ p @ h.T + r_meas
        k = p @ h.T @ np.linalg.inv(s)
        dx = k @ residual
        self.rotation = orthonormalize_rotation(self.rotation @ exp_so3(dx[:3]))
        self.gyro_bias = self.gyro_bias + dx[3:]
        i_kh = np.eye(6, dtype=float) - k @ h
        p_new = i_kh @ p @ i_kh.T + k @ r_meas @ k.T
        self.covariance = 0.5 * (p_new + p_new.T)

    def update_accel(self, accel):
        if not self.initialized:
            return
        accel = np.asarray(accel, dtype=float)
        norm = float(np.linalg.norm(accel))
        if norm < 1.0e-6:
            return
        deviation = abs(norm - self.gravity)
        if deviation > self.accel_gate:
            return
        z_a = accel / norm
        h_a = self.rotation.T @ np.array([0.0, 0.0, 1.0])
        if float(np.dot(z_a, h_a)) < -0.9:
            return
        residual = z_a - h_a
        h = np.zeros((3, 6), dtype=float)
        h[:, :3] = skew(h_a)
        sigma = self.accel_noise + self.accel_dynamic_gain * (deviation / self.gravity)
        r_meas = (sigma ** 2) * np.eye(3, dtype=float)
        self._update(h, residual, r_meas)

    def update_orientation(self, measured_rotation, extra_cov=None):
        if not self.initialized or measured_rotation is None:
            return
        residual = log_so3(self.rotation.T @ measured_rotation)
        h = np.zeros((3, 6), dtype=float)
        h[:, :3] = np.eye(3, dtype=float)
        r_meas = (self.orientation_noise ** 2) * np.eye(3, dtype=float)
        if extra_cov is not None:
            r_meas = r_meas + np.asarray(extra_cov, dtype=float)
        self._update(h, residual, r_meas)

    def step(self, gyro, accel, dt, measured_rotation=None, measured_orientation_cov=None):
        if not self.initialized:
            self.initialize(accel, measured_rotation=measured_rotation)
            return self.rotation.copy(), self.covariance[:3, :3].copy()
        self.predict(gyro, dt)
        if measured_rotation is not None:
            self.update_orientation(measured_rotation, extra_cov=measured_orientation_cov)
        else:
            self.update_accel(accel)
        return self.rotation.copy(), self.covariance[:3, :3].copy()


class MultiImuFusion(Node):
    def __init__(self):
        super().__init__('multi_imu_fusion')
        self.declare_parameter('link_count', 10)
        self.declare_parameter('input_prefix', '/snakebot/link_')
        self.declare_parameter('output_topic', '/snake/imu/fused')
        self.declare_parameter('rpy_topic', '/rpy')
        self.declare_parameter('minimum_sensors', 10)
        self.declare_parameter('publish_rate', 100.0)
        self.declare_parameter('base_link', 'link_1')
        self.declare_parameter('link_frame_prefix', 'link_')
        self.declare_parameter('centroid_offset', -0.05)
        self.declare_parameter('world_frame', 'odom')
        self.declare_parameter('imu_frame', 'virtual_chassis')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('use_kinematics', True)
        self.declare_parameter('use_imu_orientation', True)
        self.declare_parameter('max_sensor_age', 0.5)
        self.declare_parameter('kinematics_vel_alpha', 0.5)
        self.declare_parameter('gyro_noise', 0.02)
        self.declare_parameter('gyro_bias_noise', 1.0e-4)
        self.declare_parameter('accel_noise', 0.15)
        self.declare_parameter('accel_dynamic_gain', 2.0)
        self.declare_parameter('accel_gate', 2.5)
        self.declare_parameter('orientation_noise', 0.02)

        self.link_count = int(self.get_parameter('link_count').value)
        prefix = self.get_parameter('input_prefix').value
        self.minimum_sensors = int(self.get_parameter('minimum_sensors').value)
        rate = float(self.get_parameter('publish_rate').value)
        self.base_link = self.get_parameter('base_link').value
        self.link_frame_prefix = self.get_parameter('link_frame_prefix').value
        self.centroid_offset = float(self.get_parameter('centroid_offset').value)
        self.world_frame = self.get_parameter('world_frame').value
        self.imu_frame = self.get_parameter('imu_frame').value
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.use_kinematics = bool(self.get_parameter('use_kinematics').value)
        self.use_imu_orientation = bool(self.get_parameter('use_imu_orientation').value)
        self.max_sensor_age = float(self.get_parameter('max_sensor_age').value)
        self.kinematics_vel_alpha = float(self.get_parameter('kinematics_vel_alpha').value)

        if not 1 <= self.minimum_sensors <= self.link_count or rate <= 0.0:
            raise ValueError(
                'minimum_sensors must be within link_count and publish_rate positive'
            )

        self.eskf = OrientationESKF(
            gyro_noise=float(self.get_parameter('gyro_noise').value),
            gyro_bias_noise=float(self.get_parameter('gyro_bias_noise').value),
            accel_noise=float(self.get_parameter('accel_noise').value),
            accel_dynamic_gain=float(self.get_parameter('accel_dynamic_gain').value),
            accel_gate=float(self.get_parameter('accel_gate').value),
            orientation_noise=float(self.get_parameter('orientation_noise').value),
        )

        self.latest = {}
        self.last_sample_stamp = None
        self.distance = 0.0
        self.velocity = np.zeros(2)
        self.previous_acceleration = None
        self.previous_internal_rotation = None
        self.previous_quaternion = None
        self.last_update_time = None
        self.prev_link_rotations_in_vc = None
        self.prev_kinematics_stamp_ns = None
        self.prev_link_rel_omegas_in_vc = {}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.imu_subscriptions = []
        for index in range(1, self.link_count + 1):
            topic = f'{prefix}{index}/imu'
            self.imu_subscriptions.append(self.create_subscription(
                Imu, topic, lambda msg, i=index: self._receive(i, msg), qos_profile_sensor_data))

        output = self.get_parameter('output_topic').value
        rpy_topic = self.get_parameter('rpy_topic').value
        self.publisher = self.create_publisher(Imu, output, 20)
        self.distance_publisher = self.create_publisher(Float64, '/snake/distance', 20)
        self.rpy_publisher = self.create_publisher(RPY, rpy_topic, 20)
        self.compat_rpy_publisher = (self.create_publisher(RPY, '/snake/imu/rpy', 20)
                                     if rpy_topic != '/snake/imu/rpy' else None)
        self.timer = self.create_timer(1.0 / rate, self._publish_fused)
        self.get_logger().info(
            f'Subscribing to {self.link_count} IMUs; publishing {output} and '
            f'{rpy_topic} after at least {self.minimum_sensors} sensors report.'
        )

    def _receive(self, index, msg):
        stamp = Time.from_msg(msg.header.stamp, clock_type=self.get_clock().clock_type)
        if not np.all(np.isfinite([msg.angular_velocity.x, msg.angular_velocity.y,
                                   msg.angular_velocity.z, msg.linear_acceleration.x,
                                   msg.linear_acceleration.y, msg.linear_acceleration.z])):
            return
        self.latest[index] = (msg, stamp)

    def _get_link_kinematics_in_vc(self, stamp):
        if not self.use_kinematics:
            rotations = {i: np.eye(3) for i in range(1, self.link_count + 1)}
            positions = {i: np.zeros(3) for i in range(1, self.link_count + 1)}
            omegas = {i: np.zeros(3) for i in range(1, self.link_count + 1)}
            return rotations, positions, omegas, np.zeros(3), np.eye(3)

        centroids = []
        x_axes = []
        origins_in_base = {}
        rotations_in_base = {}
        local_centroid = np.array([self.centroid_offset, 0.0, 0.0])
        latest_tf_stamp_ns = 0

        for i in range(1, self.link_count + 1):
            frame = f'{self.link_frame_prefix}{i}'
            if frame == self.base_link:
                origin = np.zeros(3)
                rot = np.eye(3)
            else:
                tf_stamped = self.tf_buffer.lookup_transform(
                    self.base_link, frame, stamp
                )
                stamp_ns = (
                    int(tf_stamped.header.stamp.sec) * 1_000_000_000
                    + int(tf_stamped.header.stamp.nanosec)
                )
                if stamp_ns > latest_tf_stamp_ns:
                    latest_tf_stamp_ns = stamp_ns
                transform = tf_stamped.transform
                origin = np.array([
                    transform.translation.x,
                    transform.translation.y,
                    transform.translation.z,
                ])
                rot = quaternion_to_matrix([
                    transform.rotation.x,
                    transform.rotation.y,
                    transform.rotation.z,
                    transform.rotation.w,
                ])
            origins_in_base[i] = origin
            rotations_in_base[i] = rot
            centroids.append(origin + rot @ local_centroid)
            x_axes.append(rot[:, 0])

        centroids = np.asarray(centroids)
        center_in_base = np.mean(centroids, axis=0)
        if self.link_count >= 3:
            r_base_vc = estimate_orientation(
                centroids,
                np.asarray(x_axes),
                previous_rotation=self.previous_internal_rotation,
                world_up=np.mean([rot[:, 2] for rot in rotations_in_base.values()], axis=0),
            )
            self.previous_internal_rotation = r_base_vc.copy()
        else:
            r_base_vc = np.eye(3)

        rotations_in_vc = {
            i: r_base_vc.T @ rot for i, rot in rotations_in_base.items()
        }
        positions_in_vc = {
            i: r_base_vc.T @ (origin - center_in_base)
            for i, origin in origins_in_base.items()
        }

        if (
            self.prev_link_rotations_in_vc is None
            or self.prev_kinematics_stamp_ns is None
            or latest_tf_stamp_ns < self.prev_kinematics_stamp_ns
        ):
            omegas_in_vc = {i: np.zeros(3) for i in rotations_in_vc}
            self.prev_link_rotations_in_vc = {
                i: r.copy() for i, r in rotations_in_vc.items()
            }
            self.prev_kinematics_stamp_ns = latest_tf_stamp_ns
            self.prev_link_rel_omegas_in_vc = omegas_in_vc
        elif latest_tf_stamp_ns > self.prev_kinematics_stamp_ns:
            kin_dt = (latest_tf_stamp_ns - self.prev_kinematics_stamp_ns) * 1.0e-9
            omegas_in_vc = {}
            alpha = np.clip(self.kinematics_vel_alpha, 0.0, 1.0)
            for i, r_curr in rotations_in_vc.items():
                if 1.0e-4 < kin_dt < 0.5:
                    raw = log_so3(r_curr @ self.prev_link_rotations_in_vc[i].T) / kin_dt
                    prev_w = self.prev_link_rel_omegas_in_vc.get(i, np.zeros(3))
                    omegas_in_vc[i] = alpha * raw + (1.0 - alpha) * prev_w
                else:
                    omegas_in_vc[i] = np.zeros(3)
            self.prev_link_rotations_in_vc = {
                i: r.copy() for i, r in rotations_in_vc.items()
            }
            self.prev_kinematics_stamp_ns = latest_tf_stamp_ns
            self.prev_link_rel_omegas_in_vc = omegas_in_vc
        else:
            omegas_in_vc = self.prev_link_rel_omegas_in_vc

        return rotations_in_vc, positions_in_vc, omegas_in_vc, center_in_base, r_base_vc

    def _publish_fused(self):
        now = self.get_clock().now()
        if self.max_sensor_age > 0.0 and now.nanoseconds > 0:
            active = {
                idx: msg for idx, (msg, stamp) in self.latest.items()
                if 0.0 <= (now - stamp).nanoseconds * 1.0e-9 <= self.max_sensor_age
            }
        else:
            active = {idx: msg for idx, (msg, _) in self.latest.items()}

        if len(active) < self.minimum_sensors:
            self.get_logger().warning(
                f'Waiting for IMUs: {len(active)}/{self.minimum_sensors}',
                throttle_duration_sec=3.0,
            )
            return

        stamps = [Time.from_msg(msg.header.stamp, clock_type=now.clock_type) for msg in active.values()]
        stamp = min(stamps, key=lambda t: t.nanoseconds)
        if max(t.nanoseconds for t in stamps) - stamp.nanoseconds > 30_000_000:
            return
        if self.last_sample_stamp == stamp.nanoseconds:
            return
        try:
            rotations_in_vc, positions_in_vc, omegas_in_vc, center_in_base, r_base_vc = (
                self._get_link_kinematics_in_vc(stamp)
            )
        except TransformException as ex:
            self.get_logger().warning(
                f'Waiting for internal link transforms: {ex}',
                throttle_duration_sec=2.0,
            )
            return
        except (ValueError, np.linalg.LinAlgError) as ex:
            self.get_logger().warning(
                f'Internal kinematics unavailable: {ex}',
                throttle_duration_sec=2.0,
            )
            return

        dt = 0.0
        if self.last_update_time is not None:
            dt = (stamp - self.last_update_time).nanoseconds * 1.0e-9
            if dt < 0.0:
                dt = 0.0
                self.distance = 0.0
                self.velocity = np.zeros(2)
                self.previous_acceleration = None
                self.eskf.reset()
                self.previous_quaternion = None
        self.last_update_time = stamp
        self.last_sample_stamp = stamp.nanoseconds

        measurements = {}
        for idx, sample in active.items():
            q = [
                sample.orientation.x,
                sample.orientation.y,
                sample.orientation.z,
                sample.orientation.w,
            ]
            has_orientation = (
                self.use_imu_orientation
                and sample.orientation_covariance[0] >= 0.0
                and np.all(np.isfinite(q))
                and np.linalg.norm(q) > 1.0e-6
            )
            measurements[idx] = {
                'orientation': q if has_orientation else None,
                'gyro': [
                    sample.angular_velocity.x,
                    sample.angular_velocity.y,
                    sample.angular_velocity.z,
                ],
                'accel': [
                    sample.linear_acceleration.x,
                    sample.linear_acceleration.y,
                    sample.linear_acceleration.z,
                ],
            }

        aligned = align_link_measurements(
            measurements,
            rotations_in_vc,
            link_positions_in_vc=positions_in_vc,
            link_rel_omegas_in_vc=omegas_in_vc,
            reference_quaternion=self.previous_quaternion,
        )

        r_vc, orient_cov = self.eskf.step(
            aligned['gyro'],
            aligned['accel'],
            dt,
            measured_rotation=aligned['measured_rotation'],
            measured_orientation_cov=aligned['measured_orientation_cov'],
        )
        q_vc = matrix_to_quaternion(r_vc)
        if self.previous_quaternion is not None and np.dot(q_vc, self.previous_quaternion) < 0.0:
            q_vc = -q_vc
        self.previous_quaternion = q_vc.copy()

        gyro_unbiased = aligned['gyro'] - self.eskf.gyro_bias
        stamp_msg = stamp.to_msg()

        fused = Imu()
        fused.header.stamp = stamp_msg
        fused.header.frame_id = self.imu_frame
        fused.orientation.x = float(q_vc[0])
        fused.orientation.y = float(q_vc[1])
        fused.orientation.z = float(q_vc[2])
        fused.orientation.w = float(q_vc[3])
        fused.orientation_covariance = [float(v) for v in orient_cov.reshape(9)]
        fused.angular_velocity.x = float(gyro_unbiased[0])
        fused.angular_velocity.y = float(gyro_unbiased[1])
        fused.angular_velocity.z = float(gyro_unbiased[2])
        fused.angular_velocity_covariance = [
            float(v) for v in aligned['gyro_cov'].reshape(9)
        ]
        fused.linear_acceleration.x = float(aligned['accel'][0])
        fused.linear_acceleration.y = float(aligned['accel'][1])
        fused.linear_acceleration.z = float(aligned['accel'][2])
        fused.linear_acceleration_covariance = [
            float(v) for v in aligned['accel_cov'].reshape(9)
        ]
        self.publisher.publish(fused)

        acceleration = (r_vc @ aligned['accel'])[:2]
        if self.previous_acceleration is not None and 0.0 < dt <= 0.5:
            velocity = self.velocity + 0.5 * (self.previous_acceleration + acceleration) * dt
            self.distance += 0.5 * (np.linalg.norm(self.velocity) + np.linalg.norm(velocity)) * dt
            self.velocity = velocity
        elif dt > 0.5:
            self.velocity = np.zeros(2)
        self.previous_acceleration = acceleration
        distance_msg = Float64()
        distance_msg.data = float(self.distance)
        self.distance_publisher.publish(distance_msg)

        roll, pitch, yaw = rotation_to_rpy(r_vc)
        rpy_msg = RPY()
        rpy_msg.roll = roll
        rpy_msg.pitch = pitch
        rpy_msg.yaw = yaw
        self.rpy_publisher.publish(rpy_msg)
        if self.compat_rpy_publisher is not None:
            self.compat_rpy_publisher.publish(rpy_msg)

        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp_msg
            tf_msg.header.frame_id = self.base_link
            tf_msg.child_frame_id = self.imu_frame
            q_relative = matrix_to_quaternion(r_base_vc)
            tf_msg.transform.translation.x = float(center_in_base[0])
            tf_msg.transform.translation.y = float(center_in_base[1])
            tf_msg.transform.translation.z = float(center_in_base[2])
            tf_msg.transform.rotation.x = float(q_relative[0])
            tf_msg.transform.rotation.y = float(q_relative[1])
            tf_msg.transform.rotation.z = float(q_relative[2])
            tf_msg.transform.rotation.w = float(q_relative[3])
            attitude = TransformStamped()
            attitude.header.stamp = stamp_msg
            attitude.header.frame_id = self.world_frame + "_imu"
            attitude.child_frame_id = self.imu_frame + "_attitude"
            attitude.transform.rotation = fused.orientation
            self.tf_broadcaster.sendTransform([tf_msg, attitude])


def main(args=None):
    rclpy.init(args=args)
    node = MultiImuFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
