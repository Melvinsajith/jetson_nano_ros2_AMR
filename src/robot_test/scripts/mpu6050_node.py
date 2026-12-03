#!/usr/bin/env python3
"""Publish live MPU-6050 readings and a gravity-corrected orientation estimate."""

import ctypes
import fcntl
import math
import os
import struct
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from sensor_msgs.msg import Imu

I2C_SLAVE = 0x0703
I2C_RDWR = 0x0707
I2C_M_RD = 0x0001
GRAVITY = 9.80665
SAMPLE_PERIOD = 0.02
CALIBRATION_SAMPLES = 100


class I2CMessage(ctypes.Structure):
    _fields_ = [
        ("addr", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("length", ctypes.c_uint16),
        ("buffer", ctypes.POINTER(ctypes.c_uint8)),
    ]


class I2CTransfer(ctypes.Structure):
    _fields_ = [
        ("messages", ctypes.POINTER(I2CMessage)),
        ("count", ctypes.c_uint32),
    ]


class MPU6050:
    def __init__(self, bus, address):
        if bus < 0 or address not in (0x68, 0x69):
            raise ValueError("Use a valid I2C bus and an MPU-6050 address of 0x68 or 0x69.")
        self.address = address
        self.fd = os.open("/dev/i2c-{}".format(bus), os.O_RDWR)
        try:
            # Check whether a kernel driver already owns this address.
            fcntl.ioctl(self.fd, I2C_SLAVE, address)
            chip_id = self.read(0x75, 1)[0]
            if chip_id != 0x68:
                raise ValueError("Unexpected WHO_AM_I: 0x{:02x}, expected 0x68.".format(chip_id))
            self.write(0x6B, 0x01)  # Wake up and select the gyro PLL clock.
            time.sleep(0.1)
            self.write(0x1A, 0x03)  # Enable the digital low-pass filter.
            self.write(0x19, 0x09)  # Use a 100 Hz sample rate with the filter enabled.
            self.write(0x1B, 0x00)  # Gyro range: +/-250 degrees/s.
            self.write(0x1C, 0x00)  # Accelerometer range: +/-2 g.
        except (OSError, ValueError):
            self.close()
            raise

    def close(self):
        os.close(self.fd)

    def write(self, register, value):
        if os.write(self.fd, bytes((register, value))) != 2:
            raise OSError("Short write while configuring the MPU-6050.")

    def read(self, register, length):
        # Read the whole register burst in one combined transaction.
        pointer = (ctypes.c_uint8 * 1)(register)
        data = (ctypes.c_uint8 * length)()
        messages = (I2CMessage * 2)(
            I2CMessage(self.address, 0, len(pointer), pointer),
            I2CMessage(self.address, I2C_M_RD, len(data), data),
        )
        request = I2CTransfer(messages, len(messages))
        if fcntl.ioctl(self.fd, I2C_RDWR, request) != len(messages):
            raise OSError("Incomplete MPU-6050 I2C transaction.")
        return bytes(data)

    def sample(self):
        ax, ay, az, _, gx, gy, gz = struct.unpack(">7h", self.read(0x3B, 14))
        acceleration = tuple(value * GRAVITY / 16384.0 for value in (ax, ay, az))
        angular_velocity = tuple(math.radians(value / 131.0) for value in (gx, gy, gz))
        return acceleration, angular_velocity


def tilt_quaternion(acceleration):
    ax, ay, az = acceleration
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.hypot(ay, az))
    sr, cr = math.sin(roll / 2.0), math.cos(roll / 2.0)
    sp, cp = math.sin(pitch / 2.0), math.cos(pitch / 2.0)
    return sr * cp, cr * sp, -sr * sp, cr * cp


def update_orientation(quaternion, acceleration, gyro, dt):
    x, y, z, w = quaternion
    gx, gy, gz = gyro
    magnitude = math.sqrt(sum(value * value for value in acceleration))
    if 0.85 * GRAVITY <= magnitude <= 1.15 * GRAVITY:
        ax, ay, az = (value / magnitude for value in acceleration)
        # Express world up in the sensor frame, then correct measured tilt.
        up_x = 2.0 * (x * z - w * y)
        up_y = 2.0 * (y * z + w * x)
        up_z = 1.0 - 2.0 * (x * x + y * y)
        gain = 2.0
        gx += gain * (ay * up_z - az * up_y)
        gy += gain * (az * up_x - ax * up_z)
        gz += gain * (ax * up_y - ay * up_x)

    step = 0.5 * dt
    next_q = (
        x + step * (w * gx + y * gz - z * gy),
        y + step * (w * gy + z * gx - x * gz),
        z + step * (w * gz + x * gy - y * gx),
        w - step * (x * gx + y * gy + z * gz),
    )
    norm = math.sqrt(sum(value * value for value in next_q))
    return tuple(value / norm for value in next_q)


class MPU6050Node(Node):
    def __init__(self):
        super().__init__("robot_test_mpu6050")
        self.declare_parameter("bus", 1)
        self.declare_parameter("address", "0x68")
        bus = self.get_parameter("bus").value
        address = int(self.get_parameter("address").value, 0)
        self.publisher = self.create_publisher(Imu, "/imu/data", 10)
        self.sensor = MPU6050(bus, address)
        self.sample_count = 0
        self.gyro_sum = (0.0, 0.0, 0.0)
        self.acceleration_sum = (0.0, 0.0, 0.0)
        self.orientation = None
        self.last_sample = None
        self.get_logger().info(
            "MPU-6050 found on /dev/i2c-{} at 0x{:02x}. Keep it still for 2 seconds.".format(
                bus, address
            )
        )
        self.timer = self.create_timer(SAMPLE_PERIOD, self.publish_sample)

    def publish_sample(self):
        try:
            acceleration, gyro = self.sensor.sample()
        except OSError as error:
            self.last_sample = None
            self.get_logger().warning("I2C read failed: {}".format(error), throttle_duration_sec=2.0)
            return

        if self.orientation is None:
            self.sample_count += 1
            self.gyro_sum = tuple(a + b for a, b in zip(self.gyro_sum, gyro))
            self.acceleration_sum = tuple(a + b for a, b in zip(self.acceleration_sum, acceleration))
            if self.sample_count == CALIBRATION_SAMPLES:
                self.bias = tuple(value / self.sample_count for value in self.gyro_sum)
                self.orientation = tilt_quaternion(self.acceleration_sum)
                self.get_logger().info("Calibration complete. Publishing real IMU data on /imu/data.")
            return

        now = time.monotonic()
        dt = 0.0 if self.last_sample is None else min(now - self.last_sample, 0.1)
        self.last_sample = now
        gyro = tuple(value - bias for value, bias in zip(gyro, self.bias))
        self.orientation = update_orientation(self.orientation, acceleration, gyro, dt)

        message = Imu()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "imu_link"
        rotation = message.orientation
        rotation.x, rotation.y, rotation.z, rotation.w = self.orientation
        angular = message.angular_velocity
        angular.x, angular.y, angular.z = gyro
        linear = message.linear_acceleration
        linear.x, linear.y, linear.z = acceleration
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = None
    try:
        node = MPU6050Node()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError) as error:
        get_logger("robot_test_mpu6050").error(str(error))
        return 1
    finally:
        if node is not None:
            node.sensor.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
