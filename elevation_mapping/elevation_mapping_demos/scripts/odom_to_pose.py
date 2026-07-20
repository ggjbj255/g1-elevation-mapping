#!/usr/bin/env python3

import rospy
import tf2_ros
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped

class OdomToPoseConverter:
    def __init__(self):
        rospy.init_node('odom_to_pose_converter')
        
        # Get parameters
        self.input_topic = rospy.get_param('~input_topic', '/odom')
        self.output_topic = rospy.get_param('~output_topic', '/odom')
        self.target_frame = rospy.get_param('~target_frame', 'odom_level')
        self.robot_frame = rospy.get_param('~robot_frame', 'torso_link')
        self.tf_timeout = float(rospy.get_param('~tf_timeout', 0.1))

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # Subscriber and publisher
        self.subscriber = rospy.Subscriber(self.input_topic, Odometry, self.odom_callback)
        self.publisher = rospy.Publisher(self.output_topic, PoseWithCovarianceStamped, queue_size=10)
        
        rospy.loginfo(
            "OdomToPoseConverter: %s -> %s pose=%s -> %s",
            self.input_topic,
            self.output_topic,
            self.target_frame,
            self.robot_frame,
        )
    
    def odom_callback(self, msg):
        """Convert nav_msgs::Odometry to geometry_msgs::PoseWithCovarianceStamped"""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                self.robot_frame,
                msg.header.stamp,
                rospy.Duration(self.tf_timeout),
            )
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as ex:
            rospy.logwarn_throttle(
                1.0,
                "OdomToPoseConverter: no TF %s -> %s (%s)",
                self.target_frame,
                self.robot_frame,
                ex,
            )
            return

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = msg.header.stamp
        pose_msg.header.frame_id = self.target_frame
        pose_msg.pose.pose.position.x = transform.transform.translation.x
        pose_msg.pose.pose.position.y = transform.transform.translation.y
        pose_msg.pose.pose.position.z = transform.transform.translation.z
        pose_msg.pose.pose.orientation = transform.transform.rotation
        pose_msg.pose.covariance = msg.pose.covariance
        
        # Publish
        self.publisher.publish(pose_msg)

if __name__ == '__main__':
    try:
        converter = OdomToPoseConverter()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
