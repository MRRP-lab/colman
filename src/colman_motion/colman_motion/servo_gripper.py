"""Real-hardware plate gripper: the Pico servo sketch, as a ROS node.

Publishes joint `servotodrivegear` on /joint_states and serves the GripperCommand
action that MoveIt's `gripper_controller` (action_ns gripper_cmd) expects.

The sketch (robotic-gripper/software/arduino/arduino.ino) reads two raw bytes at a time,
`'a'` then an angle 0..255, and drives the servo with a 1000..2000 us pulse. Once it has
applied a command it echoes the same two bytes back, and this node checks for that echo.

THE ECHO SAYS NOTHING ABOUT THE PLATES. It only means the Pico received the command and
applied it (it set the servo's pulse width). A hobby servo takes a pulse width and
reports nothing, so the Pico cannot know where the plates are or whether they stalled on a
cube. The position published on /joint_states is therefore still the commanded position
slewed at MAX_SPEED_RAD_S, not a measurement. A sketch that was not reflashed with the
echo never answers, which shows up as a warning on every goal.

Nothing else may be written to the port: the sketch only consumes one byte when it is
not `'a'`, so a stray byte would misframe the next command. With `send_commands:=false`
(simulation only) nothing is written at all.
"""

import os
import select
import termios
import threading
import time

import rclpy
from colman_description.plates import (
    CLOSED_BYTE,
    CLOSED_PLATE_RAD,
    PLATE_JOINT,
    OPEN_BYTE,
    OPEN_PLATE_RAD,
)
from control_msgs.action import GripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT = PLATE_JOINT
MIN_RAD = OPEN_PLATE_RAD  # the open end of the joint
MAX_RAD = CLOSED_PLATE_RAD  # the closed end
MAX_SPEED_RAD_S = 1.0
TOLERANCE_RAD = 0.02
CLOSE_BYTE = CLOSED_BYTE  # closes onto a cube; measured on the real gripper


def encode_angle(rad):
    """The two bytes the sketch expects: 'a', then OPEN_BYTE .. CLOSE_BYTE.

    Checked on the real gripper: 0xff opens it and 0xa8 closes it onto a cube.
    """
    fraction = (min(max(rad, MIN_RAD), MAX_RAD) - MIN_RAD) / (MAX_RAD - MIN_RAD)
    return b"a" + bytes([round(OPEN_BYTE - fraction * (OPEN_BYTE - CLOSE_BYTE))])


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


ECHO_TIMEOUT_S = 0.5  # how long to wait for the Pico to echo a command


class PicoLink:
    """Writes the sketch's two-byte commands to any port with write() and read()."""

    def __init__(self, port, send_commands=True, sleep=time.sleep):
        self.port = port
        self.send_commands = send_commands
        self.sleep = sleep

    def send_target(self, rad):
        """Send the command. Returns the bytes sent, or None if nothing was written."""
        if not self.send_commands:
            return None
        command = encode_angle(rad)
        self.port.read()  # drop anything old, so a stale echo cannot match this command
        self.port.write(command)
        return command

    def wait_for_echo(self, command, timeout_s=ECHO_TIMEOUT_S):
        """(True, "") if the Pico echoed the command, else (False, why not).

        An echo means the Pico received and applied the command. It does NOT say where
        the plates are: the servo reports nothing, so that is not known.
        """
        received = b""
        deadline = time.monotonic() + timeout_s
        while True:
            received += self.port.read()
            if command in received:
                return True, ""
            if time.monotonic() >= deadline:
                break
            self.sleep(0.005)
        if received:
            return False, f"the Pico answered {received!r}, not {command!r}"
        return False, "the Pico did not answer"


class ServoGripper(Node):
    def __init__(self, port=None):
        super().__init__("servo_gripper")
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("send_commands", True)
        self.declare_parameter("publish_rate", 20.0)
        # Check the Pico's echo of each command (needs the reflashed sketch).
        self.declare_parameter("expect_echo", True)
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
        command = self.link.send_target(target)
        self.get_logger().info(
            f"gripper goal {target:+.3f} rad -> {encode_angle(target)!r}"
            f" ({'sent' if self.send_commands else 'NOT sent, simulated'})"
        )
        if command is not None and self.get_parameter("expect_echo").value:
            echoed, why = self.link.wait_for_echo(command)
            if echoed:
                self.get_logger().info(
                    f"Pico echoed {command!r}: it received and applied the command "
                    "(this does not say where the plates are)"
                )
            else:
                self.get_logger().warn(
                    f"No echo for {command!r}: {why}. The Pico may not have applied "
                    "it, or its sketch was not reflashed with the echo."
                )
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
