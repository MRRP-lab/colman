"""Which link is the tool point, for each gripper_type."""

DEFAULT_GRIPPER_TYPE = "vacuum"
TIP_LINKS = {"vacuum": "vacuum_tip_link", "custom": "gripper_tip_link"}


def tip_link(gripper_type):
    """The tool point link of this gripper_type (the vacuum nozzle's if unknown)."""
    return TIP_LINKS.get(gripper_type, TIP_LINKS[DEFAULT_GRIPPER_TYPE])
