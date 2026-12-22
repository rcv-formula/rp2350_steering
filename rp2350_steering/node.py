"""Forward the normalized VESC servo command over USB CDC."""

import math
import time

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import serial
from serial.tools import list_ports
from std_msgs.msg import Float64


def find_steering_port():
    ports = [
        port.device for port in list_ports.comports()
        if (port.vid, port.pid) == (0x2E8A, 0x0009)
    ]
    if not ports:
        raise serial.SerialException('No RP2350 steering USB CDC port found')
    if len(ports) > 1:
        raise serial.SerialException('Multiple Pico CDC ports found. Set serial_port explicitly.')
    return ports[0]


class SteeringNode(Node):
    def __init__(self):
        super().__init__('rp2350_steering')
        read_only = ParameterDescriptor(read_only=True)
        self._port = self.declare_parameter('serial_port', 'auto', read_only).value
        self._servo_min = self.declare_parameter('servo_min', 0.15, read_only).value
        self._servo_max = self.declare_parameter('servo_max', 0.85, read_only).value
        self._pulse_min = self.declare_parameter('pulse_min_us', 750, read_only).value
        self._pulse_max = self.declare_parameter('pulse_max_us', 2250, read_only).value
        self._timeout = self.declare_parameter('command_timeout_s', 0.25, read_only).value
        if not self._port.strip():
            raise ValueError('serial_port must identify the RP2350 USB CDC port')
        if not 0.0 <= self._servo_min <= self._servo_max <= 1.0:
            raise ValueError('servo limits must satisfy 0 <= servo_min <= servo_max <= 1')
        if not 500 <= self._pulse_min < self._pulse_max <= 2500:
            raise ValueError('pulse limits must satisfy 500 <= pulse_min_us < pulse_max_us <= 2500')
        if not math.isfinite(self._timeout) or self._timeout <= 0:
            raise ValueError('command_timeout_s must be finite and positive')

        self._link = None
        self._reply = bytearray()
        self._handshake_deadline = None
        self._retry_at = 0.0
        self._command = None
        self._subscription = self.create_subscription(
            Float64, 'commands/servo/position', self._on_command, 1,
        )
        self._timer = self.create_timer(0.02, self._update, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_command(self, message):
        if math.isfinite(message.data):
            self._command = (message.data, time.monotonic())
        else:
            self._command = None
            self.get_logger().warning('Invalid servo position', throttle_duration_sec=2.0)

    def _send(self, frame):
        if self._link.write(frame) != len(frame):
            raise serial.SerialTimeoutException('Incomplete steering frame')

    def _update(self):
        now = time.monotonic()
        try:
            if self._link is None:
                if now < self._retry_at:
                    return
                device = find_steering_port() if self._port == 'auto' else self._port
                self._handshake_deadline = now + 1.0
                self._link = serial.Serial(
                    device, 115200, timeout=0, write_timeout=0.02,
                )
                self._link.reset_input_buffer()
                self._send(b'HELLO\n')
                return

            if self._handshake_deadline is not None:
                self._reply.extend(self._link.read(64))
                if self._reply.startswith(b'DAMVI_STEERING 1\n'):
                    self._handshake_deadline = None
                    self._command = None
                    self.get_logger().info(f'Steering firmware connected on {self._link.port}')
                elif now >= self._handshake_deadline or len(self._reply) >= 64:
                    raise serial.SerialException('RP2350 steering firmware did not identify itself')
                return

            if self._command is None or now - self._command[1] > self._timeout:
                self._send(b'OFF\n')
                return

            position = min(max(self._command[0], self._servo_min), self._servo_max)
            pulse_us = round(self._pulse_min + position * (self._pulse_max - self._pulse_min))
            self._send(f'P{pulse_us:04d}\n'.encode('ascii'))
        except (serial.SerialException, OSError) as error:
            self.get_logger().warning(
                f'Steering USB {self._port}: {error}', throttle_duration_sec=5.0,
            )
            self.close_link()
            self._retry_at = time.monotonic() + 1.0

    def close_link(self):
        if self._link is not None:
            try:
                if self._handshake_deadline is None:
                    self._send(b'OFF\n')
            except (serial.SerialException, OSError):
                pass  # The firmware also times out on link loss.
            self._link.close()
            self._link = None
        self._reply.clear()
        self._handshake_deadline = None
        self._command = None


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SteeringNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close_link()
            node.destroy_node()
        rclpy.try_shutdown()
