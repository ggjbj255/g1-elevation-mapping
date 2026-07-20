#!/usr/bin/env python3

import math
import time

import rospy
import numpy as np
import tf
import tf2_ros
import tf2_py as tf2
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import TransformStamped
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud

class PointCloudFilter:
    def __init__(self):
        rospy.init_node('pointcloud_filter')

        self.distance_threshold = rospy.get_param('~distance_threshold', -0.5)  # Distance threshold parameter
        self.input_topic = rospy.get_param('~input_topic', '/cloud_registered')
        self.output_topic = rospy.get_param('~output_topic', '/cloud_registered/filtered')
        self.target_frame = rospy.get_param('~target_frame', 'odom')
        self.output_frame = rospy.get_param('~output_frame', self.target_frame)
        self.level_correction_origin_frame = rospy.get_param(
            '~level_correction_origin_frame', 'lidar_link'
        )
        self.level_correction_roll = float(rospy.get_param('~level_correction_roll', 0.0))
        self.level_correction_pitch = float(rospy.get_param('~level_correction_pitch', 0.261799))
        self.level_correction_yaw = float(rospy.get_param('~level_correction_yaw', 0.0))
        self.level_correction_enabled = rospy.get_param('~level_correction_enabled', True)
        if isinstance(self.level_correction_enabled, str):
            self.level_correction_enabled = self.level_correction_enabled.lower() in ('true', '1', 'yes', 'on')
        self.auto_level_enabled = rospy.get_param('~auto_level_enabled', False)
        if isinstance(self.auto_level_enabled, str):
            self.auto_level_enabled = self.auto_level_enabled.lower() in ('true', '1', 'yes', 'on')
        self.auto_level_delay = float(rospy.get_param('~auto_level_delay', 3.0))
        self.auto_level_duration = float(rospy.get_param('~auto_level_duration', 3.0))
        self.auto_level_timeout = float(rospy.get_param('~auto_level_timeout', 15.0))
        self.auto_level_min_samples = int(rospy.get_param('~auto_level_min_samples', 20))
        self.auto_level_x_min = float(rospy.get_param('~auto_level_x_min', 0.2))
        self.auto_level_x_max = float(rospy.get_param('~auto_level_x_max', 1.8))
        self.auto_level_y_min = float(rospy.get_param('~auto_level_y_min', -0.6))
        self.auto_level_y_max = float(rospy.get_param('~auto_level_y_max', 0.6))
        self.auto_level_z_min = float(rospy.get_param('~auto_level_z_min', -2.0))
        self.auto_level_z_max = float(rospy.get_param('~auto_level_z_max', -0.3))
        self.auto_level_grid_resolution = float(rospy.get_param('~auto_level_grid_resolution', 0.10))
        self.auto_level_cell_percentile = float(rospy.get_param('~auto_level_cell_percentile', 15.0))
        self.auto_level_min_cells = int(rospy.get_param('~auto_level_min_cells', 40))
        self.auto_level_max_rms = float(rospy.get_param('~auto_level_max_rms', 0.01))
        self.auto_level_max_abs_pitch = math.radians(
            float(rospy.get_param('~auto_level_max_abs_pitch_deg', 20.0))
        )
        self.auto_level_max_abs_roll = math.radians(
            float(rospy.get_param('~auto_level_max_abs_roll_deg', 10.0))
        )
        self.auto_level_ready = not (self.level_correction_enabled and self.auto_level_enabled)
        self.auto_level_started_at = None
        self.auto_level_collect_started_at = None
        self.auto_level_samples = []
        self.latest_correction_origin = None
        self.fixed_correction_origin = None
        self.level_transform_published = False
        self.top_surface_filter_enabled = rospy.get_param('~top_surface_filter_enabled', True)
        if isinstance(self.top_surface_filter_enabled, str):
            self.top_surface_filter_enabled = self.top_surface_filter_enabled.lower() in ('true', '1', 'yes', 'on')
        self.top_surface_resolution = float(rospy.get_param('~top_surface_resolution', 0.06))
        self.top_surface_keep_margin = float(rospy.get_param('~top_surface_keep_margin', 0.035))

        self.update_level_rotation()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.static_tf_broadcaster = tf2_ros.StaticTransformBroadcaster()
        self.publisher = rospy.Publisher(self.output_topic, PointCloud2, queue_size=10)
        self.subscriber = rospy.Subscriber(
            self.input_topic, PointCloud2, self.pointcloud_callback, queue_size=1
        )

        rospy.loginfo(
            "PointCloudFilter: %s -> %s target=%s output_frame=%s z<=%.3f level=%s auto_level=%s "
            "origin=%s fallback_rpy=(%.4f, %.4f, %.4f) top_surface=%s res=%.3f margin=%.3f",
            self.input_topic,
            self.output_topic,
            self.target_frame,
            self.output_frame,
            self.distance_threshold,
            str(self.level_correction_enabled),
            str(self.auto_level_enabled),
            self.level_correction_origin_frame,
            self.level_correction_roll,
            self.level_correction_pitch,
            self.level_correction_yaw,
            str(self.top_surface_filter_enabled),
            self.top_surface_resolution,
            self.top_surface_keep_margin,
        )
        if self.auto_level_enabled:
            rospy.logwarn(
                "PointCloudFilter: keep the robot and LiDAR stationary on known flat "
                "ground during startup auto-level (delay=%.1fs collect=%.1fs timeout=%.1fs).",
                self.auto_level_delay,
                self.auto_level_duration,
                self.auto_level_timeout,
            )

    def update_level_rotation(self):
        self.level_rotation = tf.transformations.euler_matrix(
            self.level_correction_roll,
            self.level_correction_pitch,
            self.level_correction_yaw,
        )[:3, :3].astype(np.float32)

    def pointcloud_callback(self, msg):
        # Convert the ROS PointCloud2 message to numpy array
        # points = self.pointcloud2_to_numpy(msg)

        if msg.header.frame_id == self.target_frame:
            tramsformed_pc_msg = msg
        else:
            try:
                trans = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    msg.header.frame_id,
                    msg.header.stamp,
                    rospy.Duration(0.1),
                )
            except (tf2.LookupException, tf2.ConnectivityException, tf2.ExtrapolationException) as ex:
                rospy.logwarn_throttle(
                    1.0,
                    "PointCloudFilter: no TF %s -> %s, skipping cloud (%s)",
                    self.target_frame,
                    msg.header.frame_id,
                    ex,
                )
                return

            tramsformed_pc_msg = do_transform_cloud(msg, trans)
        
        # tramsformed_pc_msg = self.tf_listener.transformPointCloud2("torso_link", msg)
        transformed_points = self.pointcloud2_to_numpy(tramsformed_pc_msg)
        correction_origin = None
        if self.level_correction_enabled:
            try:
                origin_tf = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    self.level_correction_origin_frame,
                    msg.header.stamp,
                    rospy.Duration(0.1),
                )
                correction_origin = np.array(
                    [
                        origin_tf.transform.translation.x,
                        origin_tf.transform.translation.y,
                        origin_tf.transform.translation.z,
                    ],
                    dtype=np.float32,
                )
                self.latest_correction_origin = correction_origin.copy()
            except (tf2.LookupException, tf2.ConnectivityException, tf2.ExtrapolationException) as ex:
                rospy.logwarn_throttle(
                    1.0,
                    "PointCloudFilter: no TF %s -> %s for level correction, skipping cloud (%s)",
                    self.target_frame,
                    self.level_correction_origin_frame,
                    ex,
                )
                correction_origin = None

        if self.level_correction_enabled and correction_origin is None:
            return

        if self.level_correction_enabled and self.auto_level_enabled and not self.auto_level_ready:
            if not self.update_auto_level(transformed_points, correction_origin):
                # Do not contaminate elevation_mapping with unlevelled startup clouds.
                return

        if self.level_correction_enabled and correction_origin is not None:
            if self.fixed_correction_origin is None:
                self.fixed_correction_origin = correction_origin.copy()
                self.publish_level_transform()
            transformed_points = self.level_points(
                transformed_points, self.fixed_correction_origin
            )
        filtered_points = self.filter_points(transformed_points)
        filtered_points = self.keep_top_surface(filtered_points)
        filtered_msg = self.numpy_to_pointcloud2(filtered_points, tramsformed_pc_msg.header)
        filtered_msg.header.frame_id = self.output_frame

        # Publish the filtered point cloud
        self.publisher.publish(filtered_msg)

    def update_auto_level(self, points, origin):
        now = time.monotonic()
        if self.auto_level_started_at is None:
            self.auto_level_started_at = now

        elapsed = now - self.auto_level_started_at
        if elapsed >= self.auto_level_timeout:
            self.finish_auto_level(use_fallback=True)
            return True

        if elapsed < self.auto_level_delay:
            rospy.loginfo_throttle(
                1.0,
                "PointCloudFilter: auto-level waiting for FAST-LIO stability (%.1f/%.1fs)",
                elapsed,
                self.auto_level_delay,
            )
            return False

        if self.auto_level_collect_started_at is None:
            self.auto_level_collect_started_at = now

        estimate = self.estimate_ground_tilt(points, origin)
        if estimate is not None:
            self.auto_level_samples.append(estimate)

        collect_elapsed = now - self.auto_level_collect_started_at
        rospy.loginfo_throttle(
            1.0,
            "PointCloudFilter: auto-level collecting %.1f/%.1fs valid=%d/%d",
            collect_elapsed,
            self.auto_level_duration,
            len(self.auto_level_samples),
            self.auto_level_min_samples,
        )
        if (
            collect_elapsed >= self.auto_level_duration
            and len(self.auto_level_samples) >= self.auto_level_min_samples
        ):
            self.finish_auto_level(use_fallback=False)
            return True
        return False

    def estimate_ground_tilt(self, points, origin):
        if points.size == 0:
            return None

        relative = points - origin.reshape(1, 3)
        mask = (
            (relative[:, 0] >= self.auto_level_x_min)
            & (relative[:, 0] <= self.auto_level_x_max)
            & (relative[:, 1] >= self.auto_level_y_min)
            & (relative[:, 1] <= self.auto_level_y_max)
            & (relative[:, 2] >= self.auto_level_z_min)
            & (relative[:, 2] <= self.auto_level_z_max)
        )
        roi = relative[mask]
        if roi.shape[0] < self.auto_level_min_cells:
            return None

        resolution = max(self.auto_level_grid_resolution, 1.0e-3)
        cell_index = np.floor(roi[:, :2] / resolution).astype(np.int32)
        cells = {}
        for index, point in zip(map(tuple, cell_index), roi):
            cells.setdefault(index, []).append(point)

        percentile = min(max(self.auto_level_cell_percentile, 0.0), 100.0)
        samples = []
        for cell_points in cells.values():
            cell_points = np.asarray(cell_points, dtype=np.float64)
            target_z = np.percentile(cell_points[:, 2], percentile)
            samples.append(cell_points[np.argmin(np.abs(cell_points[:, 2] - target_z))])

        if len(samples) < self.auto_level_min_cells:
            return None

        samples = np.asarray(samples, dtype=np.float64)
        design = np.c_[samples[:, 0], samples[:, 1], np.ones(samples.shape[0])]
        coeff, _, _, _ = np.linalg.lstsq(design, samples[:, 2], rcond=None)

        # One robust refit removes isolated non-ground cells before quality checks.
        residual = samples[:, 2] - design @ coeff
        residual_median = np.median(residual)
        mad = np.median(np.abs(residual - residual_median))
        residual_limit = max(0.02, 3.0 * 1.4826 * mad)
        inliers = np.abs(residual - residual_median) <= residual_limit
        if np.count_nonzero(inliers) < self.auto_level_min_cells:
            return None
        design = design[inliers]
        sample_z = samples[inliers, 2]
        coeff, _, _, _ = np.linalg.lstsq(design, sample_z, rcond=None)
        residual = sample_z - design @ coeff
        rms = math.sqrt(float(np.mean(residual ** 2)))

        pitch = math.atan(float(coeff[0]))
        roll = -math.atan(float(coeff[1]))
        if (
            rms > self.auto_level_max_rms
            or abs(pitch) > self.auto_level_max_abs_pitch
            or abs(roll) > self.auto_level_max_abs_roll
        ):
            return None
        return roll, pitch, rms, int(np.count_nonzero(inliers))

    def finish_auto_level(self, use_fallback):
        if use_fallback or len(self.auto_level_samples) < self.auto_level_min_samples:
            rospy.logerr(
                "PointCloudFilter: auto-level failed after %.1fs with %d valid samples; "
                "using fallback rpy=(%.4f, %.4f, %.4f).",
                self.auto_level_timeout,
                len(self.auto_level_samples),
                self.level_correction_roll,
                self.level_correction_pitch,
                self.level_correction_yaw,
            )
            rospy.set_param('~auto_level_status', 'fallback')
        else:
            values = np.asarray(self.auto_level_samples, dtype=np.float64)
            self.level_correction_roll = float(np.median(values[:, 0]))
            self.level_correction_pitch = float(np.median(values[:, 1]))
            self.update_level_rotation()
            rospy.set_param('~level_correction_roll_applied', self.level_correction_roll)
            rospy.set_param('~level_correction_pitch_applied', self.level_correction_pitch)
            rospy.set_param('~auto_level_status', 'calibrated')
            rospy.logwarn(
                "PointCloudFilter: auto-level frozen for this run: samples=%d "
                "roll=%.3fdeg pitch=%.3fdeg median_rms=%.4fm",
                len(self.auto_level_samples),
                math.degrees(self.level_correction_roll),
                math.degrees(self.level_correction_pitch),
                float(np.median(values[:, 2])),
            )
        if self.latest_correction_origin is not None:
            self.fixed_correction_origin = self.latest_correction_origin.copy()
            rospy.set_param(
                '~level_correction_origin',
                [float(value) for value in self.fixed_correction_origin],
            )
            self.publish_level_transform()
        self.auto_level_ready = True

    def publish_level_transform(self):
        if (
            self.level_transform_published
            or self.output_frame == self.target_frame
            or self.fixed_correction_origin is None
        ):
            return

        # q = R * (p - origin) + origin = R * p + translation.
        # Publish this same immutable transform as T_output_target so the map,
        # robot pose and sampling grid all use exactly the corrected geometry.
        origin = self.fixed_correction_origin.astype(np.float64)
        rotation = self.level_rotation.astype(np.float64)
        translation = origin - rotation @ origin
        homogeneous = np.eye(4, dtype=np.float64)
        homogeneous[:3, :3] = rotation
        quaternion = tf.transformations.quaternion_from_matrix(homogeneous)

        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = self.output_frame
        transform.child_frame_id = self.target_frame
        transform.transform.translation.x = float(translation[0])
        transform.transform.translation.y = float(translation[1])
        transform.transform.translation.z = float(translation[2])
        transform.transform.rotation.x = float(quaternion[0])
        transform.transform.rotation.y = float(quaternion[1])
        transform.transform.rotation.z = float(quaternion[2])
        transform.transform.rotation.w = float(quaternion[3])
        self.static_tf_broadcaster.sendTransform(transform)
        self.level_transform_published = True
        rospy.logwarn(
            "PointCloudFilter: published frozen TF %s -> %s at origin "
            "(%.3f, %.3f, %.3f)",
            self.output_frame,
            self.target_frame,
            origin[0],
            origin[1],
            origin[2],
        )

    def pointcloud2_to_numpy(self, msg):
        # Keep only points actually returned by read_points(). Preallocating
        # width*height leaves zero rows behind when NaNs are skipped.
        points = list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True))
        if not points:
            return np.empty((0, 3), dtype=np.float32)
        return np.asarray(points, dtype=np.float32)[:, :3]

    def numpy_to_pointcloud2(self, points, header):
        # Convert numpy array to ROS PointCloud2 message
        msg = PointCloud2()
        msg.header = header

        msg.height = 1
        msg.width = points.shape[0]

        msg.fields = [
            PointField('x', 0, PointField.FLOAT32, 1),
            PointField('y', 4, PointField.FLOAT32, 1),
            PointField('z', 8, PointField.FLOAT32, 1),
        ]

        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = msg.point_step * msg.width
        msg.is_dense = False
        msg.data = points.tobytes()

        return msg

    def level_points(self, points, origin=None):
        if not self.level_correction_enabled or points.size == 0:
            return points
        if origin is None:
            raise ValueError("level correction origin is required")

        # Always rotate around the startup calibration origin. Using the
        # LiDAR's current position here would give each cloud a different
        # translation and create a false height slope after robot motion.
        relative_points = points - origin.reshape(1, 3)
        return (
            np.matmul(relative_points, self.level_rotation.T)
            + origin.reshape(1, 3)
        ).astype(np.float32)

    def filter_points(self, points):
        
        # Calculate distance from the origin for each point
        # distances = np.sqrt(points[:, 0]**2 + points[:, 1]**2 + points[:, 2]**2)

        # Filter points based on distance threshold
        mask = points[:, 2] <= self.distance_threshold
        filtered_points = points[mask]

        return filtered_points

    def keep_top_surface(self, points):
        if not self.top_surface_filter_enabled or points.size == 0:
            return points

        resolution = max(self.top_surface_resolution, 1.0e-3)
        keep_margin = max(self.top_surface_keep_margin, 0.0)

        xy_index = np.floor(points[:, :2] / resolution).astype(np.int32)
        top_z_by_cell = {}
        for cell, z in zip(map(tuple, xy_index), points[:, 2]):
            previous = top_z_by_cell.get(cell)
            if previous is None or z > previous:
                top_z_by_cell[cell] = z

        top_z = np.array([top_z_by_cell[tuple(cell)] for cell in xy_index], dtype=np.float32)
        mask = points[:, 2] >= (top_z - keep_margin)
        return points[mask]

if __name__ == '__main__':
    try:
        PointCloudFilter()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
