#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import (
    PoseStamped,
    PoseWithCovarianceStamped,
    TwistStamped,
)
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy

import numpy as np
from scipy.spatial.transform import Rotation as R


# Compile-time prediction lead. Positive values predict the pose farther into
# the future; negative values are clamped to zero.
PREDICTION_LEAD_SECONDS = 0.060


class OmniMocapPoseInit(Node):
    def __init__(self):
        super().__init__('omni_mocap_pose_init')

        self.input_pose_topic = '/vrpn_mocap/OmniNikolas/pose'
        self.input_twist_topic = '/vrpn_mocap/OmniNikolas/twist'
        self.output_topic = '/omni/vicon/pose'

        self.initial_position = None
        self.initial_rotation = None
        self.timing_offset_seconds = None

        self.latest_linear_velocity = np.zeros(3, dtype=float)
        self.latest_angular_velocity = np.zeros(3, dtype=float)
        self.latest_twist_stamp = None

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self.pose_sub = self.create_subscription(
            PoseStamped,
            self.input_pose_topic,
            self.pose_callback,
            qos_profile_sensor_data,
        )

        self.twist_sub = self.create_subscription(
            TwistStamped,
            self.input_twist_topic,
            self.twist_callback,
            qos_profile_sensor_data,
        )

        self.pub = self.create_publisher(
            PoseWithCovarianceStamped,
            self.output_topic,
            qos,
        )

        self.get_logger().info(f'Listening to {self.input_pose_topic}')
        self.get_logger().info(f'Listening to {self.input_twist_topic}')
        self.get_logger().info(f'Publishing zeroed pose to {self.output_topic}')

    def twist_callback(self, msg):
        v = msg.twist.linear
        w = msg.twist.angular

        self.latest_linear_velocity = np.array([v.x, v.y, v.z], dtype=float)
        self.latest_angular_velocity = np.array([w.x, w.y, w.z], dtype=float)
        self.latest_twist_stamp = Time.from_msg(msg.header.stamp)

    def pose_callback(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation

        current_position = np.array([p.x, p.y, p.z], dtype=float)

        current_rotation = R.from_quat([
            q.x,
            q.y,
            q.z,
            q.w,
        ])

        if self.initial_position is None:
            self.initial_position = current_position
            self.initial_rotation = current_rotation

            mocap_stamp = Time.from_msg(msg.header.stamp)
            message_age = max(
                0.0,
                (self.get_clock().now() - mocap_stamp).nanoseconds * 1e-9,
            )
            self.timing_offset_seconds = max(
                0.0,
                message_age - PREDICTION_LEAD_SECONDS,
            )

            self.get_logger().info(
                'Initial mocap pose captured. Timing offset: '
                f'{self.timing_offset_seconds:.6f} s; prediction lead: '
                f'{PREDICTION_LEAD_SECONDS:.6f} s.'
            )
            self.get_logger().info('Output pose reset to zero.')
            return

        relative_position = self.initial_rotation.inv().apply(
            current_position - self.initial_position
        )

        relative_rotation = self.initial_rotation.inv() * current_rotation

        # Predict from the mocap pose timestamp to current ROS time, after
        # removing the fixed timing offset measured from the first message.
        mocap_stamp = Time.from_msg(msg.header.stamp)
        now = self.get_clock().now()
        message_age = max(0.0, (now - mocap_stamp).nanoseconds * 1e-9)
        prediction_seconds = max(
            0.0,
            message_age - self.timing_offset_seconds,
        )

        if prediction_seconds > 0.0:
            fixed_linear_velocity = self.initial_rotation.inv().apply(
                self.latest_linear_velocity
            )
            fixed_angular_velocity = self.initial_rotation.inv().apply(
                self.latest_angular_velocity
            )

            relative_position += fixed_linear_velocity * prediction_seconds

            angular_increment = R.from_rotvec(
                fixed_angular_velocity * prediction_seconds
            )
            relative_rotation = angular_increment * relative_rotation

        relative_quat = relative_rotation.as_quat()

        out = PoseWithCovarianceStamped()
        out.header.stamp = now.to_msg()
        out.header.frame_id = 'odom'
        out.pose.pose.position.x = float(relative_position[0])
        out.pose.pose.position.y = float(relative_position[1])
        out.pose.pose.position.z = float(relative_position[2])

        out.pose.pose.orientation.x = float(relative_quat[0])
        out.pose.pose.orientation.y = float(relative_quat[1])
        out.pose.pose.orientation.z = float(relative_quat[2])
        out.pose.pose.orientation.w = float(relative_quat[3])

        cov = 1e-6
        out.pose.covariance = [
            cov, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, cov, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, cov, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, cov, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, cov, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, cov,
        ]

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = OmniMocapPoseInit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()