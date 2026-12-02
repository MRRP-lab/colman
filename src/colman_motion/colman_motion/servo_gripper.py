"""Real-hardware plate gripper: the Pico servo sketch, as a ROS node.

Publishes joint `servotodrivegear` on /joint_states and serves the GripperCommand
action that MoveIt's `gripper_controller` (action_ns gripper_cmd) expects.

The sketch (robotic-gripper/software/arduino/arduino.ino) reads two raw bytes at a time,
`'a'` then an angle 0..255, and drives the servo with a 1000..2000 us pulse. It never
replies, so the position published here is the commanded position slewed at
MAX_SPEED_RAD_S, not a measurement. Nothing else may be written to the port: the sketch
only consumes one byte when it is not `'a'`, so a stray byte would misframe the next
command. With `send_commands:=false` (simulation only) nothing is written at all.
"""

import os
import select
import termios
import threading
import time

import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT = "servotodrivegear"
MIN_RAD = -2.735
MAX_RAD = 0.06
MAX_SPEED_RAD_S = 1.0
TOLERANCE_RAD = 0.02


def encode_angle(rad):
    """The two bytes the sketch expects: 'a', then 0 (open) .. 255 (closed)."""
    fraction = (min(max(rad, MIN_RAD), MAX_RAD) - MIN_RAD) / (MAX_RAD - MIN_RAD)
    return b"a" + bytes([round(fraction * 255)])


class SerialPort:
    """Non-blocking 500000 8N1 raw port (the sketch's baud), standard library only."""

    def __init__(self, path, baud=termios.B500000):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = attrs[5] = baud
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

    def read(self):
        data = b""
        while select.select([self.fd], [], [], 0)[0]:
            chunk = os.read(self.fd, 256)
            if not chunk:
                break
            data += chunk
        return data

    def write(self, data):
        os.write(self.fd, data)

    def close(self):
        os.close(self.fd)


class PicoLink:
    """Writes the sketch's two-byte commands to any port with write()."""

    def __init__(self, port, send_commands=True):
        self.port = port
        self.send_commands = send_commands

    def send_target(self, rad):
        if self.send_commands:
            self.port.write(encode_angle(rad))


class ServoGripper(Node):
    def __init__(self, port=None):
        super().__init__("servo_gripper")
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("send_commands", True)
        self.declare_parameter("publish_rate", 20.0)
        self.send_commands = self.get_parameter("send_commands").value
        if port is None and self.send_commands:
            port = SerialPort(self.get_parameter("port").value)
        elif port is None:
            port = _NullPort()  # the port is not even opened
        self.link = PicoLink(port, self.send_commands)
        self.lock = threading.Lock()
        self.target = MAX_RAD
        self.position = MAX_RAD
        self.last_tick = time.monotonic()
        if self.send_commands:
            self.get_logger().warn(
                "Writing commands to the gripper serial port (it sends no feedback)"
            )
        else:
            self.get_logger().warn(
                "send_commands:=false, gripper is only simulated (nothing is written)"
            )

        self.publisher = self.create_publisher(JointState, "/joint_states", 10)
        self.create_timer(1.0 / self.get_parameter("publish_rate").value, self.tick)
        self.action = ActionServer(
            self,
            GripperCommand,
            "gripper_controller/gripper_cmd",
            execute_callback=self.execute,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            cancel_callback=lambda goal: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )

    def tick(self):
        now = time.monotonic()
        with self.lock:
            step = MAX_SPEED_RAD_S * (now - self.last_tick)
            delta = self.target - self.position
            self.position += max(-step, min(step, delta))
            self.last_tick = now
            position = self.position
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [JOINT]
        msg.position = [position]
        msg.velocity = [0.0]
        self.publisher.publish(msg)

    def execute(self, goal_handle):
        target = min(max(goal_handle.request.command.position, MIN_RAD), MAX_RAD)
        with self.lock:
            self.target = target
        self.link.send_target(target)
        result = GripperCommand.Result()
        deadline = time.monotonic() + (MAX_RAD - MIN_RAD) / MAX_SPEED_RAD_S + 2.0
        while rclpy.ok() and time.monotonic() < deadline:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return self.fill(result, target, False)
            with self.lock:
                reached = abs(self.position - target) < TOLERANCE_RAD
            if reached:
                goal_handle.succeed()
                return self.fill(result, target, True)
            time.sleep(0.02)
        goal_handle.abort()
        return self.fill(result, target, False)

    def fill(self, result, target, reached):
        with self.lock:
            result.position = float(self.position)
        result.reached_goal = reached
        result.stalled = False
        return result


class _NullPort:
    def read(self):
        return b""

    def write(self, data):
        raise OSError("no serial port")


def main():
    rclpy.init()
    node = ServoGripper()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
