#!/usr/bin/env python3
"""Publish a fixed-joint URDF and use IMU orientation to rotate it in RViz."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def quaternion_from_rpy(roll, pitch, yaw):
    cr, cp, cy = (math.cos(angle / 2.0) for angle in (roll, pitch, yaw))
    sr, sp, sy = (math.sin(angle / 2.0) for angle in (roll, pitch, yaw))
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def set_rotation(rotation, values):
    rotation.x, rotation.y, rotation.z, rotation.w = values


class ImuVisualizer(Node):
    def __init__(self):
        super().__init__("robot_test_imu")
        self.declare_parameter("simulate_imu", True)
        self.declare_parameter("imu_topic", "/imu/data")
        simulate_imu = self.get_parameter("simulate_imu").value
        imu_topic = self.get_parameter("imu_topic").value

        self.static_tf = StaticTransformBroadcaster(self)
        self.dynamic_tf = TransformBroadcaster(self)
        self.description = self.create_publisher(
            String, "/robot_description",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.publish_robot()
        self.subscription = self.create_subscription(
            Imu, imu_topic, self.on_imu, qos_profile_sensor_data
        )

        if simulate_imu:
            self.demo_publisher = self.create_publisher(Imu, imu_topic, 10)
            self.start_time = self.get_clock().now()
            self.demo_timer = self.create_timer(1.0 / 30.0, self.publish_demo)
            self.get_logger().info("Publishing simulated orientation on {}".format(imu_topic))
        else:
            self.get_logger().info("Waiting for fused IMU orientation on {}".format(imu_topic))

    def publish_robot(self):
        urdf = Path(get_package_share_directory("robot_test")) / "urdf" / "robot_test.urdf"
        description = urdf.read_text(encoding="utf-8")
        transforms = []
        for joint in ET.fromstring(description).findall("joint"):
            if joint.get("type") != "fixed":
                raise ValueError("The test URDF supports fixed joints only.")
            parent = joint.find("parent").get("link")
            child = joint.find("child").get("link")
            origin = joint.find("origin")
            pose = origin.attrib if origin is not None else {}
            xyz = [float(value) for value in pose.get("xyz", "0 0 0").split()]
            rpy = [float(value) for value in pose.get("rpy", "0 0 0").split()]
            if child == "imu_link" and (parent != "base_link" or any(rpy)):
                raise ValueError("The test IMU axes must be aligned with base_link.")
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = parent
            transform.child_frame_id = child
            translation = transform.transform.translation
            translation.x, translation.y, translation.z = xyz
            set_rotation(transform.transform.rotation, quaternion_from_rpy(*rpy))
            transforms.append(transform)
        self.static_tf.sendTransform(transforms)
        self.description.publish(String(data=description))

    def on_imu(self, message):
        if message.header.frame_id != "imu_link":
            self.get_logger().warning("Set the IMU publisher's frame_id to imu_link.", once=True)
            return
        if message.orientation_covariance[0] == -1.0:
            self.get_logger().warning("IMU message contains no fused orientation.", once=True)
            return
        q = message.orientation
        values = (q.x, q.y, q.z, q.w)
        norm = math.sqrt(sum(value * value for value in values))
        if not math.isfinite(norm) or norm < 1e-9:
            self.get_logger().warning("Ignoring an invalid IMU quaternion.", once=True)
            return
        transform = TransformStamped()
        # Use reception time for this live visualization.
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "world"
        transform.child_frame_id = "base_link"
        transform.transform.translation.z = 0.20
        set_rotation(transform.transform.rotation, [value / norm for value in values])
        self.dynamic_tf.sendTransform(transform)

    def publish_demo(self):
        now = self.get_clock().now()
        seconds = (now - self.start_time).nanoseconds / 1e9
        message = Imu()
        message.header.stamp = now.to_msg()
        message.header.frame_id = "imu_link"
        message.angular_velocity_covariance[0] = -1.0
        message.linear_acceleration_covariance[0] = -1.0
        set_rotation(message.orientation, quaternion_from_rpy(
            0.42 * math.sin(seconds),
            0.32 * math.sin(0.7 * seconds),
            0.70 * math.sin(0.45 * seconds),
        ))
        self.demo_publisher.publish(message)


def main():
    rclpy.init()
    node = ImuVisualizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
