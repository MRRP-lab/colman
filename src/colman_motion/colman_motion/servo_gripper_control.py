"""Pick and place gripper for gripper_type plate: grasp and release through the
servo_gripper node's GripperCommand action. Same interface as VacuumControl."""

import time

from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_srvs.srv import Trigger

CLOSED_RAD = 0.06
OPEN_RAD = -2.735
ACTION = "gripper_controller/gripper_cmd"
TIMEOUT_S = 8.0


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
        self.create_service(Trigger, "/grasp", self.grasp_cb)
        self.create_service(Trigger, "/release", self.release_cb)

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

    def move(self, position):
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
