#!/usr/bin/env python3

import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from pymavlink import mavutil


class HighresImuNode(Node):
    def __init__(self):
        super().__init__("highres_imu_node")

        self.declare_parameter("port", "/dev/fcu")
        self.declare_parameter("baud", 921600)
        self.declare_parameter("frame_id", "FCU_link")
        self.declare_parameter("rate_hz", 200)

        self.port = self.get_parameter("port").value
        self.baud = int(self.get_parameter("baud").value)
        self.frame_id = self.get_parameter("frame_id").value
        self.rate_hz = int(self.get_parameter("rate_hz").value)

        self.pub = self.create_publisher(Imu, "/omni/highres_imu", 50)

        self.get_logger().info(f"Connecting to Pixhawk on {self.port} @ {self.baud}")
        self.master = mavutil.mavlink_connection(self.port, baud=self.baud)

        self.get_logger().info("Waiting for heartbeat...")
        self.master.wait_heartbeat()
        self.get_logger().info(
            f"Heartbeat received: system={self.master.target_system}, "
            f"component={self.master.target_component}"
        )

        self.request_highres_imu_stream(self.rate_hz)

        self.timer = self.create_timer(0.001, self.read_mavlink)

    def request_highres_imu_stream(self, rate_hz):
        interval_us = int(1_000_000 / rate_hz)

        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            mavutil.mavlink.MAVLINK_MSG_ID_HIGHRES_IMU,
            interval_us,
            0, 0, 0, 0, 0
        )

        self.get_logger().info(f"Requested HIGHRES_IMU at {rate_hz} Hz")

    def read_mavlink(self):
        while True:
            msg = self.master.recv_match(
                type="HIGHRES_IMU",
                blocking=False
            )

            if msg is None:
                break

            ros_msg = Imu()
            ros_msg.header.stamp = self.get_clock().now().to_msg()
            ros_msg.header.frame_id = self.frame_id

            # MAVLink HIGHRES_IMU acceleration: m/s^2
            ros_msg.linear_acceleration.x = float(msg.xacc)
            ros_msg.linear_acceleration.y = float(msg.yacc)
            ros_msg.linear_acceleration.z = float(msg.zacc)

            # MAVLink HIGHRES_IMU gyro: rad/s
            ros_msg.angular_velocity.x = float(msg.xgyro)
            ros_msg.angular_velocity.y = float(msg.ygyro)
            ros_msg.angular_velocity.z = float(msg.zgyro)
            
            # NOTE!!!! Changed to reflect from FRD to FLU?
            ros_msg.linear_acceleration.x = float(msg.xacc)
            ros_msg.linear_acceleration.y = -float(msg.yacc)
            ros_msg.linear_acceleration.z = -float(msg.zacc)

            ros_msg.angular_velocity.x = float(msg.xgyro)
            ros_msg.angular_velocity.y = -float(msg.ygyro)
            ros_msg.angular_velocity.z = -float(msg.zgyro)

            # No orientation in HIGHRES_IMU
            ros_msg.orientation_covariance[0] = -1.0
            gyro_cov = 1e-4
            accel_cov = 1e-2

            ros_msg.angular_velocity_covariance = [
                gyro_cov, 0.0, 0.0,
                0.0, gyro_cov, 0.0,
                0.0, 0.0, gyro_cov,
            ]

            ros_msg.linear_acceleration_covariance = [
                accel_cov, 0.0, 0.0,
                0.0, accel_cov, 0.0,
                0.0, 0.0, accel_cov,
            ]

            self.pub.publish(ros_msg)


def main(args=None):
    rclpy.init(args=args)
    node = HighresImuNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()