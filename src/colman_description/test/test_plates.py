"""The plate positions are defined once; the files that cannot import them must agree."""

import re
from pathlib import Path

import yaml

from colman_description import plates

SRC = Path(__file__).resolve().parents[2]
JOINT_LIMITS = SRC / "gripper_description/gripper_description/config/joint_limits.yaml"
SRDFS = [
    SRC / "colman_moveit_config/config/colman.srdf",
    SRC / "colman_moveit_config/srdf/gripper.srdf.xacro",
]


def limits_of(node):
    """The limits dict of the plate joint, wherever it sits in the YAML."""
    if isinstance(node, dict):
        if plates.PLATE_JOINT in node:
            return node[plates.PLATE_JOINT]
        for value in node.values():
            found = limits_of(value)
            if found:
                return found
    return None


def state_value(text, name):
    block = re.search(
        rf'<group_state name="{name}" group="gripper">(.*?)</group_state>', text, re.S
    )
    assert block, f"no {name} state"
    joint = re.search(
        rf'<joint name="{plates.PLATE_JOINT}" value="([^"]+)"', block.group(1)
    )
    assert joint, f"no plate joint in the {name} state"
    return float(joint.group(1))


def test_the_joint_limits_are_the_open_and_closed_ends():
    limits = limits_of(yaml.safe_load(JOINT_LIMITS.read_text()))
    assert limits["lower"] == plates.OPEN_PLATE_RAD
    assert limits["upper"] == plates.CLOSED_PLATE_RAD


def test_the_named_open_and_closed_states_match():
    for srdf in SRDFS:
        text = srdf.read_text()
        assert state_value(text, "Open") == plates.OPEN_PLATE_RAD, srdf.name
        assert state_value(text, "Closed") == plates.CLOSED_PLATE_RAD, srdf.name


def test_a_cube_is_held_between_the_open_and_closed_ends():
    assert plates.OPEN_PLATE_RAD < plates.HELD_PLATE_RAD < plates.CLOSED_PLATE_RAD


def test_the_open_byte_is_above_the_closed_byte_and_both_fit_in_one_byte():
    assert 0 <= plates.CLOSED_BYTE < plates.OPEN_BYTE <= 255
