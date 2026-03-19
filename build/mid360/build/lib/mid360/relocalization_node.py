import csv
import math
import struct
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


def quaternion_matrix(quaternion):
    x, y, z, w = quaternion
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    s = 2.0 / n
    xx = x * x * s
    yy = y * y * s
    zz = z * z * s
    xy = x * y * s
    xz = x * z * s
    yz = y * z * s
    wx = w * x * s
    wy = w * y * s
    wz = w * z * s
    return np.array([
        [1.0 - (yy + zz), xy - wz, xz + wy],
        [xy + wz, 1.0 - (xx + zz), yz - wx],
        [xz - wy, yz + wx, 1.0 - (xx + yy)],
    ], dtype=np.float64)


def matrix_to_quaternion(rotation):
    trace = np.trace(rotation)
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (rotation[2, 1] - rotation[1, 2]) / s
        y = (rotation[0, 2] - rotation[2, 0]) / s
        z = (rotation[1, 0] - rotation[0, 1]) / s
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        s = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
        w = (rotation[2, 1] - rotation[1, 2]) / s
        x = 0.25 * s
        y = (rotation[0, 1] + rotation[1, 0]) / s
        z = (rotation[0, 2] + rotation[2, 0]) / s
    elif rotation[1, 1] > rotation[2, 2]:
        s = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
        w = (rotation[0, 2] - rotation[2, 0]) / s
        x = (rotation[0, 1] + rotation[1, 0]) / s
        y = 0.25 * s
        z = (rotation[1, 2] + rotation[2, 1]) / s
    else:
        s = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
        w = (rotation[1, 0] - rotation[0, 1]) / s
        x = (rotation[0, 2] + rotation[2, 0]) / s
        y = (rotation[1, 2] + rotation[2, 1]) / s
        z = 0.25 * s
    quat = np.array([x, y, z, w], dtype=np.float64)
    norm = np.linalg.norm(quat)
    if norm < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    return quat / norm


def pose_to_matrix(position, quaternion):
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = quaternion_matrix(quaternion)
    transform[:3, 3] = position
    return transform


def message_pose_to_matrix(pose):
    position = np.array([pose.position.x, pose.position.y, pose.position.z], dtype=np.float64)
    quaternion = np.array([
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    ], dtype=np.float64)
    return pose_to_matrix(position, quaternion)


def parameter_as_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in {'1', 'true', 'yes', 'on'}
    return bool(value)


def transform_points(points, transform):
    return points @ transform[:3, :3].T + transform[:3, 3]


def sample_points(points, max_points):
    if max_points <= 0 or points.shape[0] <= max_points:
        return points
    indices = np.linspace(0, points.shape[0] - 1, num=max_points, dtype=np.int64)
    return points[indices]


def voxel_downsample(points, voxel_size):
    if voxel_size <= 0.0 or points.shape[0] == 0:
        return points
    voxel_indices = np.floor(points / voxel_size).astype(np.int64)
    _, unique_indices = np.unique(voxel_indices, axis=0, return_index=True)
    unique_indices.sort()
    return points[unique_indices]


def best_fit_transform(source, target):
    source_center = np.mean(source, axis=0)
    target_center = np.mean(target, axis=0)
    source_zero = source - source_center
    target_zero = target - target_center
    covariance = source_zero.T @ target_zero
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0.0:
        vt[-1, :] *= -1.0
        rotation = vt.T @ u.T
    translation = target_center - rotation @ source_center
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    return transform


def nearest_neighbors(source, target, max_distance):
    if source.shape[0] == 0 or target.shape[0] == 0:
        empty = np.empty((0, 3), dtype=np.float64)
        return empty, empty, np.empty((0,), dtype=np.float64)

    max_distance_sq = max_distance * max_distance
    matched_source = []
    matched_target = []
    matched_distance = []
    chunk_size = 128

    for start in range(0, source.shape[0], chunk_size):
        chunk = source[start:start + chunk_size]
        distances = np.sum((chunk[:, None, :] - target[None, :, :]) ** 2, axis=2)
        indices = np.argmin(distances, axis=1)
        values = distances[np.arange(chunk.shape[0]), indices]
        mask = values <= max_distance_sq
        if not np.any(mask):
            continue
        matched_source.append(chunk[mask])
        matched_target.append(target[indices[mask]])
        matched_distance.append(values[mask])

    if not matched_source:
        empty = np.empty((0, 3), dtype=np.float64)
        return empty, empty, np.empty((0,), dtype=np.float64)

    return (
        np.vstack(matched_source),
        np.vstack(matched_target),
        np.concatenate(matched_distance),
    )


def rotation_angle(rotation):
    value = (np.trace(rotation) - 1.0) * 0.5
    value = float(np.clip(value, -1.0, 1.0))
    return abs(math.acos(value))


def icp(source_points, target_points, initial_transform, max_iterations,
        max_correspondence_distance, translation_epsilon, rotation_epsilon):
    transform = initial_transform.copy()
    previous_rmse = None

    for _ in range(max_iterations):
        transformed_source = transform_points(source_points, transform)
        matched_source, matched_target, distances = nearest_neighbors(
            transformed_source, target_points, max_correspondence_distance
        )
        if matched_source.shape[0] < 3:
            break

        delta = best_fit_transform(matched_source, matched_target)
        transform = delta @ transform

        delta_translation = np.linalg.norm(delta[:3, 3])
        delta_rotation = rotation_angle(delta[:3, :3])
        rmse = math.sqrt(float(np.mean(distances)))

        if (
            delta_translation <= translation_epsilon
            and delta_rotation <= rotation_epsilon
        ):
            previous_rmse = rmse
            break

        previous_rmse = rmse

    final_source = transform_points(source_points, transform)
    matched_source, _, distances = nearest_neighbors(
        final_source, target_points, max_correspondence_distance
    )
    if matched_source.shape[0] < 3:
        return transform, 0.0, float('inf'), 0

    rmse = math.sqrt(float(np.mean(distances))) if previous_rmse is None else previous_rmse
    fitness = matched_source.shape[0] / max(1, source_points.shape[0])
    return transform, float(fitness), float(rmse), int(matched_source.shape[0])


def read_csv_points(path):
    points = []
    with path.open('r', newline='') as handle:
        reader = csv.reader(handle)
        for row in reader:
            if len(row) < 3:
                continue
            try:
                points.append([float(row[0]), float(row[1]), float(row[2])])
            except ValueError:
                continue
    if not points:
        raise ValueError(f'No XYZ rows found in {path}')
    return np.asarray(points, dtype=np.float64)


def read_pcd_points(path):
    with path.open('rb') as handle:
        header_lines = []
        while True:
            line = handle.readline()
            if not line:
                raise ValueError(f'Invalid PCD file: {path}')
            decoded = line.decode('ascii').strip()
            header_lines.append(decoded)
            if decoded.startswith('DATA '):
                break

        metadata = {}
        for line in header_lines:
            parts = line.split()
            if len(parts) >= 2:
                metadata[parts[0].upper()] = parts[1:]

        fields = metadata.get('FIELDS')
        sizes = [int(v) for v in metadata.get('SIZE', [])]
        types = metadata.get('TYPE', [])
        counts = [int(v) for v in metadata.get('COUNT', ['1'] * len(fields or []))]
        point_count = int(metadata.get('POINTS', ['0'])[0])
        data_type = metadata.get('DATA', [''])[0].lower()

        if not fields or 'x' not in fields or 'y' not in fields or 'z' not in fields:
            raise ValueError(f'PCD file must contain x y z fields: {path}')

        field_offsets = {}
        offset = 0
        for field, size, count in zip(fields, sizes, counts):
            field_offsets[field] = (offset, size, count)
            offset += size * count
        point_step = offset

        if data_type == 'ascii':
            ascii_data = handle.read().decode('ascii', errors='ignore').splitlines()
            loaded = []
            x_index = fields.index('x')
            y_index = fields.index('y')
            z_index = fields.index('z')
            for line in ascii_data:
                values = line.split()
                if len(values) < len(fields):
                    continue
                loaded.append([
                    float(values[x_index]),
                    float(values[y_index]),
                    float(values[z_index]),
                ])
            return np.asarray(loaded, dtype=np.float64)

        if data_type != 'binary':
            raise ValueError(f'Unsupported PCD DATA type {data_type} in {path}')

        raw = handle.read(point_count * point_step)
        if len(raw) < point_count * point_step:
            raise ValueError(f'Incomplete binary PCD payload in {path}')

        dtype_map = {
            ('F', 4): '<f',
            ('F', 8): '<d',
            ('I', 1): '<b',
            ('I', 2): '<h',
            ('I', 4): '<i',
            ('U', 1): '<B',
            ('U', 2): '<H',
            ('U', 4): '<I',
        }
        xyz = np.empty((point_count, 3), dtype=np.float64)
        for axis_index, field_name in enumerate(('x', 'y', 'z')):
            field_index = fields.index(field_name)
            field_type = types[field_index]
            field_size = sizes[field_index]
            fmt = dtype_map.get((field_type, field_size))
            if fmt is None:
                raise ValueError(f'Unsupported field format {field_type}{field_size} in {path}')
            field_offset = field_offsets[field_name][0]
            for point_index in range(point_count):
                start = point_index * point_step + field_offset
                xyz[point_index, axis_index] = struct.unpack_from(fmt, raw, start)[0]
        return xyz


def load_map_points(path_str):
    path = Path(path_str)
    if not path.exists():
        raise FileNotFoundError(f'Map file does not exist: {path}')

    suffix = path.suffix.lower()
    if suffix == '.npy':
        points = np.load(path)
    elif suffix == '.npz':
        loaded = np.load(path)
        points = loaded['points'] if 'points' in loaded else loaded[loaded.files[0]]
    elif suffix == '.pcd':
        points = read_pcd_points(path)
    elif suffix in {'.csv', '.txt'}:
        points = read_csv_points(path)
    else:
        raise ValueError(
            f'Unsupported map format {suffix}. Use .pcd, .npy, .npz, .csv, or .txt.'
        )

    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError(f'Map file must contain Nx3 points: {path}')
    points = points[:, :3]
    points = points[np.isfinite(points).all(axis=1)]
    if points.shape[0] == 0:
        raise ValueError(f'Map file contains no finite XYZ points: {path}')
    return points


def crop_map_points(points, center, radius):
    if radius <= 0.0 or points.shape[0] == 0:
        return points
    distances = np.linalg.norm(points - center[None, :], axis=1)
    cropped = points[distances <= radius]
    return cropped if cropped.shape[0] >= 3 else points


class RelocalizationNode(Node):
    def __init__(self):
        super().__init__('mid360_relocalization')

        self.declare_parameter('scan_topic', '/livox/lidar')
        self.declare_parameter('initial_pose_topic', '/initialpose')
        self.declare_parameter('service_name', 'relocalize')
        self.declare_parameter('pose_topic', 'relocalized_pose')
        self.declare_parameter('global_pose_topic', 'global_pose')
        self.declare_parameter('map_path', '')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('lidar_frame', 'mid360_frame')
        self.declare_parameter('odom_topic', '/fastlio2/lio_odom')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('tf_rate_hz', 5.0)
        self.declare_parameter('map_voxel_size', 0.4)
        self.declare_parameter('scan_voxel_size', 0.2)
        self.declare_parameter('max_map_points', 30000)
        self.declare_parameter('max_scan_points', 6000)
        self.declare_parameter('map_crop_radius', 25.0)
        self.declare_parameter('max_iterations', 20)
        self.declare_parameter('max_correspondence_distance', 1.5)
        self.declare_parameter('translation_epsilon', 0.02)
        self.declare_parameter('rotation_epsilon', 0.01)
        self.declare_parameter('fitness_threshold', 0.35)
        self.declare_parameter('guess_timeout_sec', 60.0)

        self.scan_topic = str(self.get_parameter('scan_topic').value or '/livox/lidar')
        self.initial_pose_topic = str(self.get_parameter('initial_pose_topic').value or '/initialpose')
        self.service_name = str(self.get_parameter('service_name').value or 'relocalize')
        self.pose_topic = str(self.get_parameter('pose_topic').value or 'relocalized_pose')
        self.global_pose_topic = str(self.get_parameter('global_pose_topic').value or 'global_pose')
        self.map_frame = str(self.get_parameter('map_frame').value or 'map')
        self.odom_frame = str(self.get_parameter('odom_frame').value or 'odom')
        self.lidar_frame = str(self.get_parameter('lidar_frame').value or 'mid360_frame')
        self.odom_topic = str(self.get_parameter('odom_topic').value or '/fastlio2/lio_odom')
        self.publish_tf = parameter_as_bool(self.get_parameter('publish_tf').value)
        self.guess_timeout_sec = float(self.get_parameter('guess_timeout_sec').value or 60.0)
        self.map_voxel_size = float(self.get_parameter('map_voxel_size').value or 0.4)
        self.scan_voxel_size = float(self.get_parameter('scan_voxel_size').value or 0.2)
        self.max_map_points = int(self.get_parameter('max_map_points').value or 30000)
        self.max_scan_points = int(self.get_parameter('max_scan_points').value or 6000)
        self.map_crop_radius = float(self.get_parameter('map_crop_radius').value or 25.0)
        self.max_iterations = int(self.get_parameter('max_iterations').value or 20)
        self.max_correspondence_distance = float(
            self.get_parameter('max_correspondence_distance').value or 1.5
        )
        self.translation_epsilon = float(self.get_parameter('translation_epsilon').value or 0.02)
        self.rotation_epsilon = float(self.get_parameter('rotation_epsilon').value or 0.01)
        self.fitness_threshold = float(self.get_parameter('fitness_threshold').value or 0.35)

        self.latest_scan_points = None
        self.initial_guess = None
        self.initial_guess_time = None
        self.last_solution = None
        self.latest_odom_transform = None
        self.map_to_odom = None

        map_path = str(self.get_parameter('map_path').value or '')
        self.map_points = None
        if map_path:
            map_points = load_map_points(map_path)
            map_points = voxel_downsample(map_points, self.map_voxel_size)
            self.map_points = sample_points(map_points, self.max_map_points)
            self.get_logger().info(f'Loaded {self.map_points.shape[0]} map points from {map_path}')
        else:
            self.get_logger().warn('Parameter map_path is empty; relocalization requests will fail.')

        self.pose_publisher = self.create_publisher(PoseStamped, self.pose_topic, 10)
        self.global_pose_publisher = self.create_publisher(PoseStamped, self.global_pose_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.create_subscription(PointCloud2, self.scan_topic, self.scan_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, self.initial_pose_topic, self.initial_pose_callback, 10)
        self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 10)
        self.create_service(Trigger, self.service_name, self.handle_relocalize)

        if self.publish_tf:
            period = 1.0 / max(0.1, float(self.get_parameter('tf_rate_hz').value or 5.0))
            self.create_timer(period, self.publish_solution_tf)

    def scan_callback(self, msg):
        raw_points = point_cloud2.read_points(msg, field_names=['x', 'y', 'z'], skip_nans=True)
        if isinstance(raw_points, np.ndarray) and raw_points.dtype.names:
            points = np.column_stack([
                raw_points['x'],
                raw_points['y'],
                raw_points['z'],
            ]).astype(np.float64, copy=False)
        else:
            points = np.asarray(list(raw_points), dtype=np.float64)
        if points.size == 0:
            return
        points = voxel_downsample(points, self.scan_voxel_size)
        points = sample_points(points, self.max_scan_points)
        self.latest_scan_points = points

    def initial_pose_callback(self, msg):
        self.initial_guess = message_pose_to_matrix(msg.pose.pose)
        self.initial_guess_time = self.get_clock().now()
        self.get_logger().info('Received initial pose guess from /initialpose')

    def odom_callback(self, msg):
        self.latest_odom_transform = message_pose_to_matrix(msg.pose.pose)
        if self.map_to_odom is None:
            return
        global_transform = self.map_to_odom @ self.latest_odom_transform
        self.publish_pose(global_transform, self.global_pose_publisher, self.map_frame, msg.header.stamp)

    def handle_relocalize(self, _request, response):
        if self.map_points is None:
            response.success = False
            response.message = 'No map loaded. Set map_path before starting the node.'
            return response
        if self.latest_scan_points is None:
            response.success = False
            response.message = 'No scan received yet on scan_topic.'
            return response
        if self.initial_guess is None:
            response.success = False
            response.message = 'No initial guess received yet on /initialpose.'
            return response

        guess_age = (self.get_clock().now() - self.initial_guess_time).nanoseconds / 1e9
        if guess_age > self.guess_timeout_sec:
            response.success = False
            response.message = f'Initial guess is stale ({guess_age:.1f}s old). Publish /initialpose again.'
            return response

        cropped_map_points = crop_map_points(
            self.map_points,
            self.initial_guess[:3, 3],
            self.map_crop_radius,
        )
        cropped_map_points = sample_points(cropped_map_points, self.max_map_points)

        transform, fitness, rmse, correspondences = icp(
            self.latest_scan_points,
            cropped_map_points,
            self.initial_guess,
            self.max_iterations,
            self.max_correspondence_distance,
            self.translation_epsilon,
            self.rotation_epsilon,
        )

        if fitness < self.fitness_threshold:
            response.success = False
            response.message = (
                f'Relocalization rejected: fitness={fitness:.3f}, '
                f'rmse={rmse:.3f}, matches={correspondences}'
            )
            return response

        self.last_solution = transform
        if self.latest_odom_transform is not None:
            self.map_to_odom = self.last_solution @ np.linalg.inv(self.latest_odom_transform)
        else:
            self.map_to_odom = None
        self.publish_solution_pose()
        self.publish_solution_tf()

        response.success = True
        response.message = (
            f'Relocalized with fitness={fitness:.3f}, rmse={rmse:.3f}, '
            f'matches={correspondences}'
        )
        self.get_logger().info(response.message)
        return response

    def publish_pose(self, transform_matrix, publisher, frame_id, stamp=None):
        if transform_matrix is None:
            return
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg() if stamp is None else stamp
        message.header.frame_id = frame_id
        message.pose.position.x = float(transform_matrix[0, 3])
        message.pose.position.y = float(transform_matrix[1, 3])
        message.pose.position.z = float(transform_matrix[2, 3])
        quaternion = matrix_to_quaternion(transform_matrix[:3, :3])
        message.pose.orientation.x = float(quaternion[0])
        message.pose.orientation.y = float(quaternion[1])
        message.pose.orientation.z = float(quaternion[2])
        message.pose.orientation.w = float(quaternion[3])
        publisher.publish(message)

    def publish_solution_pose(self):
        if self.last_solution is None:
            return
        self.publish_pose(self.last_solution, self.pose_publisher, self.map_frame)
        if self.latest_odom_transform is not None and self.map_to_odom is not None:
            self.publish_pose(self.map_to_odom @ self.latest_odom_transform, self.global_pose_publisher, self.map_frame)

    def publish_solution_tf(self):
        if self.last_solution is None or self.tf_broadcaster is None:
            return
        stamp = self.get_clock().now().to_msg()
        if self.map_to_odom is not None:
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = self.map_frame
            transform.child_frame_id = self.odom_frame
            transform.transform.translation.x = float(self.map_to_odom[0, 3])
            transform.transform.translation.y = float(self.map_to_odom[1, 3])
            transform.transform.translation.z = float(self.map_to_odom[2, 3])
            quaternion = matrix_to_quaternion(self.map_to_odom[:3, :3])
            transform.transform.rotation.x = float(quaternion[0])
            transform.transform.rotation.y = float(quaternion[1])
            transform.transform.rotation.z = float(quaternion[2])
            transform.transform.rotation.w = float(quaternion[3])
            self.tf_broadcaster.sendTransform(transform)
            return

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.lidar_frame
        transform.transform.translation.x = float(self.last_solution[0, 3])
        transform.transform.translation.y = float(self.last_solution[1, 3])
        transform.transform.translation.z = float(self.last_solution[2, 3])
        quaternion = matrix_to_quaternion(self.last_solution[:3, :3])
        transform.transform.rotation.x = float(quaternion[0])
        transform.transform.rotation.y = float(quaternion[1])
        transform.transform.rotation.z = float(quaternion[2])
        transform.transform.rotation.w = float(quaternion[3])
        self.tf_broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = RelocalizationNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
