#!/usr/bin/env python3

import rospy
import tf2_ros
import geometry_msgs.msg
import tf.transformations

class StaticTransformPublisher:
    def __init__(self):
        rospy.init_node('static_transform_publisher')

        self.broadcaster = tf2_ros.StaticTransformBroadcaster()

        # FAST-LIO publishes odom -> mid360_link, so the rigid D1 mounting
        # transform must be published in the inverse direction here.
        #
        # Measured/CAD nominal transform from the D1 single-module IMU to
        # the MID360 point-cloud origin O:
        #   xyz = (0.1151125, 0.0, 0.142501) m
        #   rpy = (0.0, +30 deg, 0.0)
        #
        # Geometry used above:
        #   x = 0.0495 m (IMU to bracket rear edge)
        #       + 0.0656125 m (bracket rear edge to point-cloud origin)
        #   z = 0.092 m (D1 IMU to top mounting surface, official mesh)
        #       + 0.050501 m (bracket bottom to point-cloud origin)
        #
        # FAST-LIO's body_frame is the MID360 built-in IMU origin. Compose
        # the mounting transform above with the inverse of mapping/extrinsic_T
        # (-0.011, -0.02329, 0.04412), yielding:
        #   d1_imu_link -> mid360_link(IMU)
        #   xyz = (0.102578778, 0.02329, 0.098791958) m
        #   rpy = (0.0, +30 deg, 0.0)
        self.transforms = [
            {
                'parent_frame': 'mid360_link',
                'child_frame': 'd1_imu_link',
                # Exact inverse of d1_imu_link -> MID360 built-in IMU above.
                'translation': (-0.0394398493, -0.02329, -0.1368457361),
                'rpy': (0.0, -0.5235987756, 0.0)
            },
        ]

    def publish_transforms(self):
        static_transforms = []
        for transform in self.transforms:
            t = geometry_msgs.msg.TransformStamped()
            t.header.stamp = rospy.Time.now()
            t.header.frame_id = transform['parent_frame']
            t.child_frame_id = transform['child_frame']

            t.transform.translation.x = transform['translation'][0]
            t.transform.translation.y = transform['translation'][1]
            t.transform.translation.z = transform['translation'][2]

            # Convert RPY to Quaternion
            quaternion = tf.transformations.quaternion_from_euler(
                transform['rpy'][0],
                transform['rpy'][1],
                transform['rpy'][2]
            )

            t.transform.rotation.x = quaternion[0]
            t.transform.rotation.y = quaternion[1]
            t.transform.rotation.z = quaternion[2]
            t.transform.rotation.w = quaternion[3]

            static_transforms.append(t)

        self.broadcaster.sendTransform(static_transforms)
        rospy.loginfo("Published static transforms")

if __name__ == '__main__':
    try:
        static_transform_publisher = StaticTransformPublisher()
        static_transform_publisher.publish_transforms()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
