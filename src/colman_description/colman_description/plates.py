"""The plate gripper's open and closed positions, defined once.

Everything that needs them imports them from here: the servo node that turns an angle
into the Pico's byte, the pick and place that plans with the plates open and closed, and
the tests. The files that cannot import Python (the joint limit in gripper_description's
joint_limits.yaml and the "Open" and "Closed" states in the two SRDF files) are checked
against these by test_plates.py, so changing a value here without them fails a test.

To change how far the plates open, change OPEN_PLATE_RAD, OPEN_BYTE and those files,
then re-measure HELD_PLATE_RAD: the angle-to-byte mapping is linear between the two
ends, so moving an end moves every position in between.
"""

PLATE_JOINT = "servotodrivegear"

# Joint angles (rad). The joint's limits are the open and closed ends.
OPEN_PLATE_RAD = -2.735  # fully open: 79.5 mm between the pads
CLOSED_PLATE_RAD = 0.06  # fully closed
HELD_PLATE_RAD = -1.084  # the pads 50 mm apart, on a cube (CUBE_SIZE_M)

# The byte the Pico's sketch takes after 'a', at each end. Measured on the real gripper:
# 0xFF opens it and 0xA8 closes it onto a cube.
OPEN_BYTE = 0xFF
CLOSED_BYTE = 0xA8
