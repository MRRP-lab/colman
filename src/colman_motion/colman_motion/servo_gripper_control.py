"""Pick and place gripper for gripper_type plate: grasp and release through the
servo_gripper node's GripperCommand action. Same interface as VacuumControl."""

import time

from colman_description.plates import CLOSED_PLATE_RAD, OPEN_PLATE_RAD
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_srvs.srv import Trigger
from ur_msgs.srv import SetIO

CLOSED_RAD = CLOSED_PLATE_RAD
OPEN_RAD = OPEN_PLATE_RAD
ACTION = "gripper_controller/gripper_cmd"
TIMEOUT_S = 8.0

# The servo is driven from a DC converter wired to configurable output 0 (CO0) on the
# UR3e control box. In the UR driver's digital output numbering, 0-7 are the standard
# outputs (the vacuum is on 0), 8-15 the configurable ones and 16-17 the tool outputs,
# so CO0 is pin 8. The Pico itself is powered over USB and needs none of this.
SERVO_POWER_PIN = 8
SERVO_POWER_UP_S = 0.5  # the converter and servo need a moment before the first move
PLATES_OPEN_WAIT_S = (
    1.0  # at shutdown, time for the servo to finish opening before it is cut
)


class ServoPower:
    """Keeps the servo's supply (CO0) on; set_output(pin, state) -> bool switches it.

    The output is asserted before every move, not once at start-up: the control box
    can be power-cycled or the driver restarted, and setting an output that is already
    on does nothing. The first time it is switched on it waits for the supply to come
    up. It is switched off only by turn_off(), when the motion server shuts down.
    """

    def __init__(
        self,
        set_output,
        pin=SERVO_POWER_PIN,
        settle_s=SERVO_POWER_UP_S,
        sleep=time.sleep,
    ):
        self.set_output = set_output
        self.pin = pin
        self.settle_s = settle_s
        self.sleep = sleep
        self.confirmed = False  # switched on at least once by this node

    def ensure_on(self):
        if not self.set_output(self.pin, True):
            return False
        if not self.confirmed:
            self.confirmed = True
            self.sleep(self.settle_s)
        return True

    def turn_off(self):
        """Cut the supply. The next ensure_on() waits for it to come up again."""
        self.confirmed = False
        return self.set_output(self.pin, False)


class ServoGripperControl(Node):
    def __init__(self):
        super().__init__("servo_gripper_control")
        # A pick opens the gripper first, so it is safe to start not holding.
        self.holding = False
        self.client = ActionClient(
            self, GripperCommand, ACTION, callback_group=ReentrantCallbackGroup()
        )
        while not self.client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn(f"Waiting for {ACTION} (run `pixi run gripper`)")
        self.set_io = self.create_client(
            SetIO,
            "/io_and_status_controller/set_io",
            callback_group=ReentrantCallbackGroup(),
        )
        while not self.set_io.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("Waiting for /io_and_status_controller/set_io")
        self.shutting_down = False
        self.power = ServoPower(self.set_digital_out)
        # Switched on once the node is spinning (the reply to set_io needs it), so the
        # servo is already powered when the first move comes. Every move asserts it too.
        self.power_timer = self.create_timer(
            0.1, self.power_up, callback_group=ReentrantCallbackGroup()
        )
        self.create_service(Trigger, "/grasp", self.grasp_cb)
        self.create_service(Trigger, "/release", self.release_cb)

    def power_down(self):
        """Open the plates and cut the servo's supply (CO0). Run when the node shuts down.

        The plates are opened first, because a servo with no supply lets go of whatever it
        holds anyway and this way it is let go in a controlled way. Needs the node to be
        spinning, since the set_io reply is handled by the executor.
        """
        self.shutting_down = True  # nothing switches the supply back on after this
        self.release()
        time.sleep(PLATES_OPEN_WAIT_S)
        if self.power.turn_off():
            self.get_logger().info("Servo supply (CO0) switched off")
            return True
        self.get_logger().error("Could not switch off the servo supply (CO0)")
        return False

    def power_up(self):
        self.power_timer.cancel()
        if self.shutting_down:
            return
        if not self.power.ensure_on():
            self.get_logger().error("Could not switch on the servo supply (CO0)")

    def grasp_cb(self, request, response):
        response.success = self.grasp()
        response.message = "Gripper closed"
        return response

    def release_cb(self, request, response):
        response.success = self.release()
        response.message = "Gripper open"
        return response

    def grasp(self):
        self.holding = True
        return self.move(CLOSED_RAD)

    def release(self):
        released = self.move(OPEN_RAD)
        if released:
            self.holding = False
        return released

    def open_for_pick(self):
        """Open the plates before the arm approaches, so they straddle the cube."""
        return self.release()

    def set_digital_out(self, pin, state):
        req = SetIO.Request()
        req.fun = SetIO.Request.FUN_SET_DIGITAL_OUT
        req.pin = pin
        req.state = float(state)
        future = self.set_io.call_async(req)
        deadline = time.monotonic() + 2.0
        while not future.done():
            if time.monotonic() > deadline:
                self.get_logger().error("set_io timed out")
                return False
            time.sleep(0.001)
        result = future.result()
        if result is None or not result.success:
            self.get_logger().error(f"set_io failed for output {pin}")
            return False
        return True

    def move(self, position):
        if self.shutting_down and position != OPEN_RAD:
            return False  # only opening is allowed while shutting down
        if not self.shutting_down and not self.power.ensure_on():
            self.get_logger().error("Servo supply (CO0) is not on, not moving")
            return False
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        deadline = time.monotonic() + TIMEOUT_S
        sent = self.client.send_goal_async(goal)
        while not sent.done():
            if time.monotonic() > deadline:
                self.get_logger().error("gripper goal not accepted in time")
                return False
            time.sleep(0.001)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return False
        done = handle.get_result_async()
        while not done.done():
            if time.monotonic() > deadline:
                self.get_logger().error("gripper move timed out")
                return False
            time.sleep(0.001)
        return bool(done.result().result.reached_goal)
