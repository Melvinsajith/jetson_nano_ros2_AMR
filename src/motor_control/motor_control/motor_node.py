#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

import serial
import time
import math


class MotorController(Node):

    def __init__(self):

        super().__init__('motor_controller')

        # ROS 2 parameters
        self.declare_parameter(
            'port', '/dev/ttyUSB0'
        )

        self.declare_parameter(
            'baud_rate', 115200
        )

        self.declare_parameter(
            'max_pwm', 128
        )

        self.declare_parameter(
            'linear_speed', 0.15
        )

        self.declare_parameter(
            'angular_speed', 1.5
        )

        # Read parameters
        self.port = self.get_parameter(
            'port'
        ).value

        self.baud_rate = self.get_parameter(
            'baud_rate'
        ).value

        self.max_pwm = self.get_parameter(
            'max_pwm'
        ).value

        self.linear_speed = self.get_parameter(
            'linear_speed'
        ).value

        self.angular_speed = self.get_parameter(
            'angular_speed'
        ).value

        # Validate parameters
        if not 1 <= self.max_pwm <= 255:
            raise ValueError(
                'max_pwm must be between 1 and 255'
            )

        if not (
            math.isfinite(self.linear_speed)
            and self.linear_speed > 0
            and math.isfinite(self.angular_speed)
            and self.angular_speed > 0
        ):
            raise ValueError(
                'Speed parameters must be positive'
            )

        # Motor values
        self.left_pwm = 0
        self.right_pwm = 0

        self.last_command = time.monotonic()

        # Connect to Arduino
        self.arduino = serial.Serial(
            port=self.port,
            baudrate=self.baud_rate,
            timeout=0,
            write_timeout=0.1
        )

        # Wait for Arduino startup
        time.sleep(2)

        self.arduino.reset_input_buffer()

        # Initially stop both motors
        self.arduino.write(b'M,0,0\n')

        # ROS 2 subscriber
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            1
        )

        # Send serial commands at 20 Hz
        self.timer = self.create_timer(
            0.05,
            self.send_motor_command
        )

        self.get_logger().info(
            f'Arduino connected: {self.port}'
        )

        self.get_logger().info(
            f'Maximum PWM: {self.max_pwm}'
        )

        self.get_logger().info(
            'ROS 2 Motor Controller Ready'
        )


    # Receive velocity commands
    def cmd_vel_callback(self, msg):

        linear = msg.linear.x
        angular = msg.angular.z

        # Reject invalid values
        if not (
            math.isfinite(linear)
            and math.isfinite(angular)
        ):

            self.left_pwm = 0
            self.right_pwm = 0

            return

        # Normalize velocities
        forward = linear / self.linear_speed
        turn = angular / self.angular_speed

        # Differential drive mixing
        left = forward - turn
        right = forward + turn

        # Limit motor values
        peak = max(
            1.0,
            abs(left),
            abs(right)
        )

        left = left / peak
        right = right / peak

        # Convert to PWM
        self.left_pwm = int(
            left * self.max_pwm
        )

        self.right_pwm = int(
            right * self.max_pwm
        )

        # Update command time
        self.last_command = time.monotonic()


    # Send commands to Arduino
    def send_motor_command(self):

        # Safety timeout
        if time.monotonic() - self.last_command > 0.5:

            self.left_pwm = 0
            self.right_pwm = 0

        command = (
            f'M,{self.left_pwm},'
            f'{self.right_pwm}\n'
        )

        try:

            self.arduino.write(
                command.encode('ascii')
            )

        except (serial.SerialException, OSError) as error:

            self.left_pwm = 0
            self.right_pwm = 0

            self.get_logger().error(
                f'Serial communication error: {error}'
            )

            self.timer.cancel()

            if self.arduino.is_open:
                self.arduino.close()


    # Stop motors during shutdown
    def stop_motors(self):

        if self.arduino.is_open:

            try:

                self.arduino.write(b'M,0,0\n')

            except (serial.SerialException, OSError):

                pass

            finally:

                self.arduino.close()


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = MotorController()

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    except (serial.SerialException, OSError) as error:

        print(f'Serial connection failed: {error}')

    finally:

        if node is not None:

            node.stop_motors()

            node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
