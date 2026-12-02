"""Per-gripper tool point, pick and place heights and plate states.

Heights are relative to the exact cube top (the tag plane): the pick lowers the tool
point to tag_z - ee_offset_m, a place releases at top_z + drop_offset_m.

suction: unchanged from before this module existed.

plate (plate gripper), tool point gripper_tip_link = the middle of the flat pads with
the plates at a 50 mm gap (DERIVED from the meshes, see colman.urdf.xacro). A cube is
50 mm, so its middle is 25 mm below its top. The tool is stopped 5 mm above the cube's
middle (ASSUMED safety margin): the fingertips then reach 19 mm below the tool point,
that is 11 mm above the table at the moment the plates touch the cube, and the pads
still cover the cube's face from 13 mm below its middle to its top. 5 mm high is the
conservative direction; low would put the fingertips into the table.
"""

from dataclasses import dataclass

from colman_description.tools import tip_link
from colman_description.workcell import CUBE_SIZE_M

OPEN_PLATE_RAD = -2.735  # servotodrivegear fully open: 79.5 mm between the pads
HELD_PLATE_RAD = -1.084  # servotodrivegear with the pads 50 mm apart (on a cube)
PLATE_JOINT = "servotodrivegear"

CUSTOM_GRASP_ABOVE_MIDDLE_M = 0.005
CUSTOM_DROP_CLEARANCE_M = 0.003  # the cube is let go this far above what it sits on

VACUUM_TOUCH_LINKS = [
    "vacuum_tip_link",
    "vacuum_nozzle_link",
    "vacuum_mount_link",
    "wrist_3_link",
    "wrist_2_link",
    "camera_adapter_link",
]
CUSTOM_TOUCH_LINKS = [
    "gripper_tip_link",
    "gripper_base",
    "left_gear",
    "right_gear",
    "left_arm_bottom",
    "right_arm_bottom",
    "bottom_stick_left",
    "bottom_stick_right",
    "top_stick_left",
    "top_stick_right",
    "drive_gear",
    "wrist_3_link",
    "wrist_2_link",
    "camera_adapter_link",
]


@dataclass(frozen=True)
class ToolProfile:
    tip_link: str
    approach_offset_m: float  # pick approach, above the cube top
    ee_offset_m: float  # the tool point is this far below the cube top when picking
    drop_offset_m: float  # the tool point is this far above the top of what it sits on
    place_approach_offset_m: float  # above the drop point
    held_cube_z_m: float  # held cube's centre below the tool point, along tool z
    touch_links: tuple
    open_plates: dict  # joint values to plan with while the plates are open (or None)
    held_plates: dict  # ... while they are closed on a cube (or None)
    squares_cube: bool  # the plates turn a held cube square with the tool


SUCTION = ToolProfile(
    tip_link=tip_link("suction"),
    approach_offset_m=0.1,
    ee_offset_m=0.01,
    drop_offset_m=CUBE_SIZE_M,
    place_approach_offset_m=0.05,
    held_cube_z_m=CUBE_SIZE_M / 2,
    touch_links=tuple(VACUUM_TOUCH_LINKS),
    open_plates=None,
    held_plates=None,
    squares_cube=False,
)

PLATE = ToolProfile(
    tip_link=tip_link("plate"),
    approach_offset_m=0.1,
    ee_offset_m=CUBE_SIZE_M / 2 - CUSTOM_GRASP_ABOVE_MIDDLE_M,
    drop_offset_m=CUBE_SIZE_M / 2
    + CUSTOM_GRASP_ABOVE_MIDDLE_M
    + CUSTOM_DROP_CLEARANCE_M,
    place_approach_offset_m=0.05,
    held_cube_z_m=CUSTOM_GRASP_ABOVE_MIDDLE_M,
    touch_links=tuple(CUSTOM_TOUCH_LINKS),
    open_plates={PLATE_JOINT: OPEN_PLATE_RAD},
    held_plates={PLATE_JOINT: HELD_PLATE_RAD},
    squares_cube=True,
)

PROFILES = {"suction": SUCTION, "plate": PLATE}


def profile_for(gripper_type):
    """The profile of this gripper_type; the vacuum's if it is not known."""
    return PROFILES.get(gripper_type, SUCTION)
