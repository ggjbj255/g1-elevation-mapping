#!/usr/bin/env python3

import math
import threading

import numpy as np
import rospy
import tf.transformations as tft
import tf2_ros
from geometry_msgs.msg import Point
from grid_map_msgs.msg import GridMap
from std_msgs.msg import ColorRGBA
from std_msgs.msg import Float32MultiArray, MultiArrayDimension, UInt8MultiArray
from visualization_msgs.msg import Marker


def quaternion_to_yaw(quat):
    _, _, yaw = tft.euler_from_quaternion(quat)
    return yaw


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def get_bool_param(name, default):
    value = rospy.get_param(name, default)
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ("true", "1", "yes", "on")
    return bool(value)


class GridMapToHeightArrayBridge:
    def __init__(self):
        rospy.init_node("grid_map_to_height_array")

        self.input_topic = rospy.get_param("~input_topic", "/elevation_mapping/elevation_map")
        self.output_topic = rospy.get_param("~output_topic", "/unitree/elevation_height_array")
        self.valid_topic = rospy.get_param("~valid_topic", "/unitree/elevation_height_array_valid")
        self.layer_name = rospy.get_param("~layer_name", "elevation")
        self.robot_frame = rospy.get_param("~robot_frame", "torso_link")
        self.grid_rows = int(rospy.get_param("~grid_rows", 17))
        self.grid_cols = int(rospy.get_param("~grid_cols", 11))
        self.grid_size_x = float(rospy.get_param("~grid_size_x", 1.6))
        self.grid_size_y = float(rospy.get_param("~grid_size_y", 1.0))
        self.offset_x = float(rospy.get_param("~offset_x", 0.5))
        self.offset_y = float(rospy.get_param("~offset_y", 0.0))
        self.height_offset = float(rospy.get_param("~height_offset", 0.5))
        self.ordering = str(rospy.get_param("~ordering", "xy")).lower()
        self.clip_min = float(rospy.get_param("~clip_min", -1.0))
        self.clip_max = float(rospy.get_param("~clip_max", 1.0))
        self.default_value = float(rospy.get_param("~default_value", 0.3285))
        self.normalize_to_flat = get_bool_param("~normalize_to_flat", True)
        self.normalization_mode = str(
            rospy.get_param("~normalization_mode", "dynamic" if self.normalize_to_flat else "off")
        ).strip().lower()
        self.flat_value = float(rospy.get_param("~flat_value", self.default_value))
        self.fixed_height_bias = float(rospy.get_param("~fixed_height_bias", 0.0))
        self.min_normalize_valid_points = int(rospy.get_param("~min_normalize_valid_points", 20))
        self.sampling_mode = str(rospy.get_param("~sampling_mode", "nearest")).strip().lower()
        self.min_interp_neighbors = int(rospy.get_param("~min_interp_neighbors", 2))
        self.nearest_fill_radius_cells = int(rospy.get_param("~nearest_fill_radius_cells", 2))
        self.output_fill_radius_cells = int(rospy.get_param("~output_fill_radius_cells", 0))
        self.output_fill_max_obstacle_height = float(rospy.get_param("~output_fill_max_obstacle_height", 0.20))
        self.isolated_outlier_filter_enabled = get_bool_param("~isolated_outlier_filter_enabled", True)
        self.isolated_outlier_edge_only = get_bool_param("~isolated_outlier_edge_only", True)
        self.isolated_outlier_threshold = float(rospy.get_param("~isolated_outlier_threshold", 0.10))
        self.isolated_outlier_support_tolerance = float(
            rospy.get_param("~isolated_outlier_support_tolerance", 0.05)
        )
        self.isolated_outlier_min_neighbors = int(
            rospy.get_param("~isolated_outlier_min_neighbors", 2)
        )
        self.isolated_outlier_min_support = int(rospy.get_param("~isolated_outlier_min_support", 2))
        self.debug_samples_enabled = get_bool_param("~debug_samples_enabled", True)
        self.debug_samples_topic = rospy.get_param("~debug_samples_topic", "/unitree/elevation_sample_points")
        self.debug_sample_z_lift = float(rospy.get_param("~debug_sample_z_lift", 0.05))
        self.pose_filter_alpha = float(rospy.get_param("~pose_filter_alpha", 0.25))
        self.height_filter_alpha = float(rospy.get_param("~height_filter_alpha", 1.0))
        self.valid_hold_frames = int(rospy.get_param("~valid_hold_frames", 3))
        self.tf_timeout = float(rospy.get_param("~tf_timeout", 0.1))
        self.publish_rate = float(rospy.get_param("~publish_rate", 50.0))
        self.sample_points_local = self._build_sample_points()
        self.last_values = np.full(self.grid_rows * self.grid_cols, self.default_value, dtype=np.float32)
        self.last_valid = np.zeros(self.grid_rows * self.grid_cols, dtype=np.uint8)
        self.hold_counts = np.zeros(self.grid_rows * self.grid_cols, dtype=np.int32)
        self.filtered_torso_translation = None
        self.filtered_torso_yaw = None
        self.cache_lock = threading.Lock()

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.height_pub = rospy.Publisher(self.output_topic, Float32MultiArray, queue_size=10)
        self.valid_pub = rospy.Publisher(self.valid_topic, UInt8MultiArray, queue_size=10)
        self.debug_samples_pub = None
        if self.debug_samples_enabled:
            self.debug_samples_pub = rospy.Publisher(self.debug_samples_topic, Marker, queue_size=1)
        self.sub = rospy.Subscriber(self.input_topic, GridMap, self._callback, queue_size=1)
        self.publish_timer = None
        if self.publish_rate > 0.0:
            self.publish_timer = rospy.Timer(rospy.Duration(1.0 / self.publish_rate), self._publish_cached)

        rospy.loginfo(
            "GridMapToHeightArray: %s -> %s (%dx%d, frame=%s, layer=%s, sampling=%s, publish_rate=%.1fHz)",
            self.input_topic,
            self.output_topic,
            self.grid_rows,
            self.grid_cols,
            self.robot_frame,
            self.layer_name,
            self.sampling_mode,
            self.publish_rate,
        )
        if self.debug_samples_enabled:
            rospy.loginfo("GridMapToHeightArray: debug sample markers on %s", self.debug_samples_topic)

    def _build_sample_points(self):
        xs = np.linspace(-0.5 * self.grid_size_x, 0.5 * self.grid_size_x, self.grid_rows, dtype=np.float64)
        ys = np.linspace(-0.5 * self.grid_size_y, 0.5 * self.grid_size_y, self.grid_cols, dtype=np.float64)
        if self.ordering == "xy":
            grid_x, grid_y = np.meshgrid(xs, ys, indexing="xy")
        elif self.ordering == "yx":
            grid_x, grid_y = np.meshgrid(xs, ys, indexing="ij")
        else:
            raise ValueError("ordering must be 'xy' or 'yx'")

        sample_points = np.stack(
            [
                grid_x.reshape(-1) + self.offset_x,
                grid_y.reshape(-1) + self.offset_y,
            ],
            axis=1,
        )
        return sample_points

    def _multiarray_to_matrix(self, layer_msg, outer_start_index, inner_start_index):
        rows = int(layer_msg.layout.dim[1].size)
        cols = int(layer_msg.layout.dim[0].size)
        if rows == 0 or cols == 0:
            raise ValueError("GridMap layer has zero-sized dimensions")

        raw = np.asarray(layer_msg.data, dtype=np.float32)
        if raw.size != rows * cols:
            raise ValueError("GridMap layer data size does not match dimensions")

        # grid_map stores layers as Eigen column-major matrices.
        matrix = raw.reshape((rows, cols), order="F")
        # The message comments define the start index in row/column order.
        matrix = np.roll(matrix, -int(outer_start_index), axis=0)
        matrix = np.roll(matrix, -int(inner_start_index), axis=1)
        return matrix

    def _sample_bilinear(self, matrix, local_x, local_y, length_x, length_y, resolution):
        rows, cols = matrix.shape
        # grid_map stores x along matrix rows and y along matrix columns.
        # Its unwrapped index zero is at the positive map boundary, so both
        # coordinates run from +half_length toward -half_length.
        row_f = (0.5 * length_x - local_x) / resolution - 0.5
        col_f = (0.5 * length_y - local_y) / resolution - 0.5

        if col_f < 0.0 or row_f < 0.0 or col_f > cols - 1 or row_f > rows - 1:
            return math.nan, False, False

        c0 = int(math.floor(col_f))
        r0 = int(math.floor(row_f))
        c1 = min(c0 + 1, cols - 1)
        r1 = min(r0 + 1, rows - 1)
        dc = col_f - c0
        dr = row_f - r0

        v00 = matrix[r0, c0]
        v01 = matrix[r0, c1]
        v10 = matrix[r1, c0]
        v11 = matrix[r1, c1]
        neighbors = np.array([v00, v01, v10, v11], dtype=np.float64)
        weights = np.array(
            [
                (1.0 - dr) * (1.0 - dc),
                (1.0 - dr) * dc,
                dr * (1.0 - dc),
                dr * dc,
            ],
            dtype=np.float64,
        )
        usable = np.isfinite(neighbors) & (weights > 1.0e-9)
        usable_count = int(np.count_nonzero(usable))
        exact_cell = usable_count == 1 and float(np.max(weights[usable])) > 1.0 - 1.0e-9
        if usable_count >= self.min_interp_neighbors or exact_cell:
            weight_sum = float(np.sum(weights[usable]))
            if weight_sum > 1.0e-9:
                return float(np.sum(neighbors[usable] * weights[usable]) / weight_sum), True, False

        # A small nearest-neighbor fallback closes isolated map holes without
        # spreading surfaces across large unknown regions.
        radius = max(0, self.nearest_fill_radius_cells)
        center_r = int(round(row_f))
        center_c = int(round(col_f))
        best_value = math.nan
        best_distance_sq = math.inf
        for r in range(max(0, center_r - radius), min(rows, center_r + radius + 1)):
            for c in range(max(0, center_c - radius), min(cols, center_c + radius + 1)):
                candidate = matrix[r, c]
                if not np.isfinite(candidate):
                    continue
                distance_sq = (r - row_f) ** 2 + (c - col_f) ** 2
                if distance_sq > radius ** 2:
                    continue
                if distance_sq < best_distance_sq:
                    best_distance_sq = distance_sq
                    best_value = float(candidate)

        if np.isfinite(best_value):
            return best_value, False, True
        return math.nan, False, False

    def _sample_nearest(self, matrix, local_x, local_y, length_x, length_y, resolution):
        rows, cols = matrix.shape
        row_f = (0.5 * length_x - local_x) / resolution - 0.5
        col_f = (0.5 * length_y - local_y) / resolution - 0.5

        if col_f < 0.0 or row_f < 0.0 or col_f > cols - 1 or row_f > rows - 1:
            return math.nan, False, False

        row = int(round(row_f))
        col = int(round(col_f))
        value = matrix[row, col]
        if np.isfinite(value):
            return float(value), True, False
        return math.nan, False, False

    def _fill_output_grid_from_direct(self, values, valid):
        radius = max(0, self.output_fill_radius_cells)
        filled = np.zeros_like(valid)
        if radius <= 0:
            return values, filled

        filled_values = values.copy()
        direct_grid = valid.reshape((self.grid_cols, self.grid_rows))
        value_grid = values.reshape((self.grid_cols, self.grid_rows))

        for y in range(self.grid_cols):
            for x in range(self.grid_rows):
                idx = y * self.grid_rows + x
                if direct_grid[y, x] == 1:
                    continue

                best_value = math.nan
                best_distance_sq = math.inf
                for yy in range(max(0, y - radius), min(self.grid_cols, y + radius + 1)):
                    for xx in range(max(0, x - radius), min(self.grid_rows, x + radius + 1)):
                        if direct_grid[yy, xx] != 1:
                            continue
                        distance_sq = (yy - y) ** 2 + (xx - x) ** 2
                        if distance_sq > radius ** 2 or distance_sq >= best_distance_sq:
                            continue

                        candidate = float(value_grid[yy, xx])
                        obstacle_height = self.flat_value - candidate
                        if obstacle_height > self.output_fill_max_obstacle_height:
                            continue

                        best_distance_sq = distance_sq
                        best_value = candidate

                if np.isfinite(best_value):
                    filled_values[idx] = best_value
                    filled[idx] = 1

        return filled_values, filled

    def _filter_pose(self, torso_translation, torso_yaw):
        alpha = min(max(self.pose_filter_alpha, 0.0), 1.0)
        if alpha <= 0.0:
            return torso_translation, torso_yaw

        if self.filtered_torso_translation is None or self.filtered_torso_yaw is None:
            self.filtered_torso_translation = torso_translation.copy()
            self.filtered_torso_yaw = float(torso_yaw)
            return self.filtered_torso_translation.copy(), self.filtered_torso_yaw

        self.filtered_torso_translation = (
            alpha * torso_translation + (1.0 - alpha) * self.filtered_torso_translation
        )
        yaw_delta = wrap_angle(float(torso_yaw) - self.filtered_torso_yaw)
        self.filtered_torso_yaw = wrap_angle(self.filtered_torso_yaw + alpha * yaw_delta)
        return self.filtered_torso_translation.copy(), self.filtered_torso_yaw

    def _suppress_isolated_edge_outliers(self, values, direct_valid):
        replaced = np.zeros_like(direct_valid)
        if not self.isolated_outlier_filter_enabled:
            return values, replaced

        value_grid = values.reshape((self.grid_cols, self.grid_rows))
        valid_grid = direct_valid.reshape((self.grid_cols, self.grid_rows))
        corrected = values.copy()
        threshold = max(0.0, self.isolated_outlier_threshold)
        tolerance = max(0.0, self.isolated_outlier_support_tolerance)
        min_neighbors = max(1, self.isolated_outlier_min_neighbors)
        min_support = max(0, self.isolated_outlier_min_support)

        for y in range(self.grid_cols):
            for x in range(self.grid_rows):
                if valid_grid[y, x] != 1:
                    continue

                neighbors = []
                touches_unknown = False
                for yy in range(y - 1, y + 2):
                    for xx in range(x - 1, x + 2):
                        if yy == y and xx == x:
                            continue
                        if yy < 0 or yy >= self.grid_cols or xx < 0 or xx >= self.grid_rows:
                            touches_unknown = True
                            continue
                        if valid_grid[yy, xx] != 1:
                            touches_unknown = True
                            continue
                        neighbors.append(float(value_grid[yy, xx]))

                if self.isolated_outlier_edge_only and not touches_unknown:
                    continue

                index = y * self.grid_rows + x
                candidate = float(value_grid[y, x])
                # A lone direct sample surrounded entirely by unknown cells
                # has no spatial support. Treat it as unknown/flat instead of
                # letting a clipped spike enter the policy observation.
                if not neighbors:
                    corrected[index] = self.default_value
                    replaced[index] = 1
                    continue

                neighbor_median = float(np.median(neighbors))
                # Smaller policy values mean higher terrain. Only suppress a
                # large isolated upward spike; coherent step/box tops have
                # neighboring samples at a similar value and are preserved.
                if candidate >= neighbor_median - threshold:
                    continue
                support = sum(abs(neighbor - candidate) <= tolerance for neighbor in neighbors)
                required_support = min(min_support, len(neighbors))
                if len(neighbors) >= min_neighbors and support >= required_support:
                    continue

                corrected[index] = neighbor_median
                replaced[index] = 1

        return corrected, replaced

    def _apply_temporal_filter(self, values, valid, supported=None):
        alpha = min(max(self.height_filter_alpha, 0.0), 1.0)
        hold_frames = max(0, self.valid_hold_frames)
        filtered_values = values.copy()
        temporal_valid = valid.copy()

        supported_indices = valid == 1 if supported is None else supported == 1
        if alpha > 0.0:
            previous_supported = self.hold_counts > 0
            ema_indices = supported_indices & previous_supported
            filtered_values[ema_indices] = (
                alpha * values[ema_indices] + (1.0 - alpha) * self.last_values[ema_indices]
            )

        self.hold_counts[supported_indices] = hold_frames
        missing_indices = ~supported_indices
        hold_indices = missing_indices & (self.hold_counts > 0)
        filtered_values[hold_indices] = self.last_values[hold_indices]
        self.hold_counts[hold_indices] -= 1
        self.hold_counts[missing_indices & ~hold_indices] = 0

        # Held cells stabilize the policy input but remain invalid in the mask.
        temporal_valid[hold_indices] = 0
        return filtered_values, temporal_valid, hold_indices.astype(np.uint8)

    def _publish(self, values, valid):
        height_msg = Float32MultiArray()
        height_msg.layout.dim = [
            MultiArrayDimension(label="rows_y", size=self.grid_cols, stride=self.grid_rows * self.grid_cols),
            MultiArrayDimension(label="cols_x", size=self.grid_rows, stride=self.grid_rows),
        ]
        height_msg.layout.data_offset = 0
        height_msg.data = values.astype(np.float32).tolist()
        self.height_pub.publish(height_msg)

        valid_msg = UInt8MultiArray()
        valid_msg.layout = height_msg.layout
        valid_msg.data = valid.astype(np.uint8).tolist()
        self.valid_pub.publish(valid_msg)

    def _publish_cached(self, _event=None):
        with self.cache_lock:
            values = self.last_values.copy()
            valid = self.last_valid.copy()
        self._publish(values, valid)

    def _publish_debug_samples(self, frame_id, stamp, points, states):
        if self.debug_samples_pub is None:
            return

        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = stamp
        marker.ns = "unitree_elevation_samples"
        marker.id = 0
        marker.type = Marker.POINTS
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.045
        marker.scale.y = 0.045
        marker.lifetime = rospy.Duration(0.25)

        for point, state in zip(points, states):
            marker.points.append(Point(x=float(point[0]), y=float(point[1]), z=float(point[2])))
            if state == 1:
                marker.colors.append(ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0))
            elif state == 2:
                marker.colors.append(ColorRGBA(r=1.0, g=0.8, b=0.0, a=1.0))
            else:
                marker.colors.append(ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0))

        self.debug_samples_pub.publish(marker)

    def _callback(self, msg):
        if self.layer_name not in msg.layers:
            rospy.logwarn_throttle(2.0, "GridMapToHeightArray: layer '%s' not found", self.layer_name)
            return

        frame_id = msg.info.header.frame_id
        stamp = msg.info.header.stamp
        if not frame_id:
            rospy.logwarn_throttle(2.0, "GridMapToHeightArray: empty GridMap info.header.frame_id")
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                frame_id,
                self.robot_frame,
                stamp,
                rospy.Duration(self.tf_timeout),
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as ex:
            rospy.logwarn_throttle(
                2.0,
                "GridMapToHeightArray: no TF %s -> %s (%s)",
                frame_id,
                self.robot_frame,
                ex,
            )
            return

        layer_index = msg.layers.index(self.layer_name)
        try:
            matrix = self._multiarray_to_matrix(msg.data[layer_index], msg.outer_start_index, msg.inner_start_index)
        except ValueError as ex:
            rospy.logwarn_throttle(2.0, "GridMapToHeightArray: invalid GridMap layer (%s)", ex)
            return

        map_center = np.array(
            [
                msg.info.pose.position.x,
                msg.info.pose.position.y,
                msg.info.pose.position.z,
            ],
            dtype=np.float64,
        )
        map_quat = np.array(
            [
                msg.info.pose.orientation.x,
                msg.info.pose.orientation.y,
                msg.info.pose.orientation.z,
                msg.info.pose.orientation.w,
            ],
            dtype=np.float64,
        )
        map_rot = tft.quaternion_matrix(map_quat)[:3, :3]

        torso_translation = np.array(
            [
                transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.translation.z,
            ],
            dtype=np.float64,
        )
        torso_quat = np.array(
            [
                transform.transform.rotation.x,
                transform.transform.rotation.y,
                transform.transform.rotation.z,
                transform.transform.rotation.w,
            ],
            dtype=np.float64,
        )
        torso_yaw = quaternion_to_yaw(torso_quat)
        torso_translation, torso_yaw = self._filter_pose(torso_translation, torso_yaw)
        yaw_rot = np.array(
            [
                [math.cos(torso_yaw), -math.sin(torso_yaw)],
                [math.sin(torso_yaw), math.cos(torso_yaw)],
            ],
            dtype=np.float64,
        )

        sample_xy = self.sample_points_local @ yaw_rot.T + torso_translation[:2]

        raw_values = np.full(self.grid_rows * self.grid_cols, np.nan, dtype=np.float32)
        values = np.full(self.grid_rows * self.grid_cols, self.default_value, dtype=np.float32)
        valid = np.zeros_like(self.last_valid)
        output_filled = np.zeros_like(self.last_valid)

        for i, world_xy in enumerate(sample_xy):
            world_xyz = np.array([world_xy[0], world_xy[1], map_center[2]], dtype=np.float64)
            local_map = map_rot.T @ (world_xyz - map_center)

            if self.sampling_mode == "nearest":
                sample_z, directly_valid, nearest_filled = self._sample_nearest(
                    matrix,
                    local_map[0],
                    local_map[1],
                    msg.info.length_x,
                    msg.info.length_y,
                    msg.info.resolution,
                )
            elif self.sampling_mode == "bilinear":
                sample_z, directly_valid, nearest_filled = self._sample_bilinear(
                    matrix,
                    local_map[0],
                    local_map[1],
                    msg.info.length_x,
                    msg.info.length_y,
                    msg.info.resolution,
                )
            else:
                rospy.logerr_throttle(
                    2.0,
                    "GridMapToHeightArray: unknown sampling_mode='%s'",
                    self.sampling_mode,
                )
                return
            if directly_valid:
                raw_values[i] = torso_translation[2] - sample_z - self.height_offset
                valid[i] = 1

        raw_valid = raw_values[valid == 1]
        raw_median = math.nan
        if raw_valid.size > 0:
            raw_median = float(np.median(raw_valid))

        bias = 0.0
        if self.normalization_mode == "dynamic":
            if raw_valid.size >= self.min_normalize_valid_points:
                bias = raw_median - self.flat_value
        elif self.normalization_mode == "fixed":
            bias = self.fixed_height_bias
        elif self.normalization_mode in ("off", "none", "false", "0"):
            bias = 0.0
        else:
            rospy.logwarn_throttle(
                2.0,
                "GridMapToHeightArray: unknown normalization_mode='%s', using off",
                self.normalization_mode,
            )
            bias = 0.0

        available = np.isfinite(raw_values)
        if available.any():
            values[available] = np.clip(raw_values[available] - bias, self.clip_min, self.clip_max)

        values, outlier_replaced = self._suppress_isolated_edge_outliers(values, valid)
        supported = np.maximum(valid, outlier_replaced)
        valid[outlier_replaced == 1] = 0
        values, output_filled = self._fill_output_grid_from_direct(values, valid)
        values, valid, held = self._apply_temporal_filter(values, valid, supported)
        output_filled = np.maximum(output_filled, outlier_replaced)

        debug_points = []
        debug_states = []
        for i, world_xy in enumerate(sample_xy):
            if valid[i] == 1:
                sample_z = torso_translation[2] - raw_values[i] - self.height_offset
                debug_state = 1
            elif held[i] == 1:
                sample_z = torso_translation[2] - (values[i] + bias) - self.height_offset
                debug_state = 2
            elif output_filled[i] == 1:
                sample_z = torso_translation[2] - (values[i] + bias) - self.height_offset
                debug_state = 2
            else:
                sample_z = map_center[2]
                debug_state = 0
            debug_points.append([world_xy[0], world_xy[1], sample_z + self.debug_sample_z_lift])
            debug_states.append(debug_state)

        with self.cache_lock:
            self.last_values = values.astype(np.float32)
            self.last_valid = valid.astype(np.uint8)

        rospy.loginfo_throttle(
            1.0,
            "GridMapToHeightArray: min=%.3f max=%.3f mean=%.3f direct=%d filled=%d outliers=%d missing=%d torso_z=%.3f raw_median=%.3f bias=%.3f norm=%s",
            float(np.min(self.last_values)),
            float(np.max(self.last_values)),
            float(np.mean(self.last_values)),
            int(np.sum(self.last_valid)),
            int(np.sum(output_filled) + np.sum(held)),
            int(np.sum(outlier_replaced)),
            int(self.last_valid.size - np.count_nonzero(available)),
            float(torso_translation[2]),
            float(raw_median),
            float(bias),
            self.normalization_mode,
        )

        self._publish_debug_samples(frame_id, stamp, debug_points, debug_states)


if __name__ == "__main__":
    try:
        GridMapToHeightArrayBridge()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
