import pytest
from colman_description.tools import TIP_LINKS, tip_link
from colman_description.workcell import CUBE_SIZE_M
from colman_motion.arm_control import HELD_CUBE_TOUCH_LINKS, TIP_LINK
from colman_motion.tool_profile import (
    CUSTOM,
    HELD_JAW_RAD,
    OPEN_JAW_RAD,
    VACUUM,
    profile_for,
)

from colman_motion import motion_server

# Fingertip reach below the tool point, closed on a cube (DERIVED from the meshes:
# the lowest point of the fingers is 0.2054 m out, the tool point 0.186 m).
FINGERTIP_BELOW_TOOL_M = 0.0194
# The inner pads, 0.1682..0.2044 m out, relative to the tool point (0.186 m).
PAD_ABOVE_TOOL_M = 0.0178
PAD_BELOW_TOOL_M = 0.0184


def test_tip_link_follows_gripper_type():
    assert tip_link("vacuum") == "vacuum_tip_link"
    assert tip_link("custom") == "gripper_tip_link"
    assert tip_link("robotiq") == "vacuum_tip_link"  # unchanged default
    assert set(TIP_LINKS) == {"vacuum", "custom"}


def test_vacuum_profile_is_what_it_always_was():
    assert VACUUM.tip_link == TIP_LINK == "vacuum_tip_link"
    assert list(VACUUM.touch_links) == HELD_CUBE_TOUCH_LINKS
    assert VACUUM.ee_offset_m == motion_server.EE_OFFSET_M
    assert VACUUM.approach_offset_m == motion_server.APPROACH_OFFSET_M
    assert VACUUM.drop_offset_m == motion_server.DROP_OFFSET_M
    assert VACUUM.place_approach_offset_m == motion_server.PLACE_APPROACH_OFFSET_M
    assert VACUUM.held_cube_z_m == CUBE_SIZE_M / 2
    assert VACUUM.open_jaws is None and VACUUM.held_jaws is None
    assert not VACUUM.squares_cube


def test_unknown_gripper_gets_the_vacuum_profile():
    assert profile_for("robotiq") is VACUUM
    assert profile_for("custom") is CUSTOM
    assert profile_for(None) is VACUUM


def test_custom_profile_uses_the_jaw_tip():
    assert CUSTOM.tip_link == "gripper_tip_link"
    assert "gripper_tip_link" in CUSTOM.touch_links
    assert "left_arm_bottom" in CUSTOM.touch_links
    assert "vacuum_tip_link" not in CUSTOM.touch_links


def test_custom_pick_stops_above_the_cube_middle_and_the_table():
    middle_below_top = CUBE_SIZE_M / 2
    tool_above_middle = middle_below_top - CUSTOM.ee_offset_m
    assert 0.0 < tool_above_middle <= 0.01  # never below the middle
    table_gap = middle_below_top - FINGERTIP_BELOW_TOOL_M + tool_above_middle
    assert table_gap >= 0.008  # fingertips clear of the table when the jaws touch
    # the pads still cover the cube's face around its middle
    assert PAD_BELOW_TOOL_M > tool_above_middle
    assert tool_above_middle + PAD_ABOVE_TOOL_M <= middle_below_top + 0.001


def test_custom_place_leaves_the_cube_just_above_what_it_sits_on():
    bottom_above_surface = CUSTOM.drop_offset_m - CUSTOM.held_cube_z_m - CUBE_SIZE_M / 2
    assert 0.0 < bottom_above_surface <= 0.005


def test_jaws_open_wider_than_the_cube_and_close_on_it():
    assert OPEN_JAW_RAD < HELD_JAW_RAD < 0.06
    assert CUSTOM.open_jaws == {"servotodrivegear": OPEN_JAW_RAD}
    assert CUSTOM.held_jaws == {"servotodrivegear": HELD_JAW_RAD}
    assert CUSTOM.squares_cube


def test_open_jaw_state_matches_the_servo_gripper_control():
    pytest.importorskip("control_msgs")
    from colman_motion import servo_gripper_control

    assert servo_gripper_control.OPEN_RAD == OPEN_JAW_RAD
