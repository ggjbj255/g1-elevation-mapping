#!/usr/bin/env python3

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
import tf2_py as tf2
import tf2_ros
from sensor_msgs.msg import PointCloud2, PointField
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud


class PointCloudFilter:
    """Filter registered clouds without changing their world orientation.

    The MID360 is rigidly mounted on the D1. Its mounting rotation and
    translation must therefore be represented by the static robot-to-LiDAR
    transform. FAST-LIO owns the time-varying odom-to-LiDAR pose; this node
    must not level or otherwise rotate individual clouds.
    """

    def __init__(self):
        rospy.init_node('pointcloud_filter')

        self.distance_threshold = float(rospy.get_param('~distance_threshold', -0.5))
        self.input_topic = rospy.get_param('~input_topic', '/cloud_registered')
        self.output_topic = rospy.get_param(
            '~output_topic', '/cloud_registered/filtered'
        )
        self.target_frame = rospy.get_param('~target_frame', 'odom')
        self.top_surface_filter_enabled = self.as_bool(
            rospy.get_param('~top_surface_filter_enabled', True)
        )
        self.top_surface_resolution = float(
            rospy.get_param('~top_surface_resolution', 0.06)
        )
        self.top_surface_keep_margin = float(
            rospy.get_param('~top_surface_keep_margin', 0.035)
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.publisher = rospy.Publisher(self.output_topic, PointCloud2, queue_size=10)
        self.subscriber = rospy.Subscriber(
            self.input_topic, PointCloud2, self.pointcloud_callback, queue_size=1
        )

        rospy.loginfo(
            "PointCloudFilter: %s -> %s frame=%s z<=%.3f "
            "top_surface=%s res=%.3f margin=%.3f (level correction disabled)",
            self.input_topic,
            self.output_topic,
            self.target_frame,
            self.distance_threshold,
            str(self.top_surface_filter_enabled),
            self.top_surface_resolution,
            self.top_surface_keep_margin,
        )

    @staticmethod
    def as_bool(value):
        if isinstance(value, str):
            return value.lower() in ('true', '1', 'yes', 'on')
        return bool(value)

    def pointcloud_callback(self, msg):
        if msg.header.frame_id == self.target_frame:
            transformed_msg = msg
        else:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.target_frame,
                    msg.header.frame_id,
                    msg.header.stamp,
                    rospy.Duration(0.1),
                )
            except (
                tf2.LookupException,
                tf2.ConnectivityException,
                tf2.ExtrapolationException,
            ) as ex:
                rospy.logwarn_throttle(
                    1.0,
                    "PointCloudFilter: no TF %s -> %s, skipping cloud (%s)",
                    self.target_frame,
                    msg.header.frame_id,
                    ex,
                )
                return
            transformed_msg = do_transform_cloud(msg, transform)

        points = self.pointcloud2_to_numpy(transformed_msg)
        points = self.filter_points(points)
        points = self.keep_top_surface(points)
        filtered_msg = self.numpy_to_pointcloud2(points, transformed_msg.header)
        filtered_msg.header.frame_id = self.target_frame
        self.publisher.publish(filtered_msg)

    @staticmethod
    def pointcloud2_to_numpy(msg):
        points = list(
            pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        )
        if not points:
            return np.empty((0, 3), dtype=np.float32)
        return np.asarray(points, dtype=np.float32)[:, :3]

    @staticmethod
    def numpy_to_pointcloud2(points, header):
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
        msg.data = points.astype(np.float32, copy=False).tobytes()
        return msg

    def filter_points(self, points):
        if points.size == 0:
            return points
        return points[points[:, 2] <= self.distance_threshold]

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

        top_z = np.array(
            [top_z_by_cell[tuple(cell)] for cell in xy_index], dtype=np.float32
        )
        return points[points[:, 2] >= (top_z - keep_margin)]


if __name__ == '__main__':
    try:
        PointCloudFilter()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
