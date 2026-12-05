import pytest

from colman_motion import servo_gripper as sg


class FakePort:
    def __init__(self):
        self.written = b""

    def write(self, data):
        self.written += data

    def read(self):
        return b""


def test_encode_angle_matches_the_sketch_framing():
    # 'a' then one byte: on the real gripper 0xff is open and 0xa8 grips a cube.
    assert sg.encode_angle(sg.MIN_RAD) == b"a\xff"
    assert sg.encode_angle(sg.MAX_RAD) == b"a\xa8"
    middle = sg.encode_angle((sg.MIN_RAD + sg.MAX_RAD) / 2)
    assert middle[:1] == b"a" and len(middle) == 2
    assert 0xA8 < middle[1] < 0xFF


def test_encode_angle_clamps_to_the_joint_range():
    assert sg.encode_angle(-100.0) == b"a\xff"
    assert sg.encode_angle(100.0) == b"a\xa8"


def test_nothing_is_written_when_disabled():
    port = FakePort()
    sg.PicoLink(port, send_commands=False).send_target(-1.0)
    assert port.written == b""


def test_send_target_writes_exactly_two_bytes():
    port = FakePort()
    sg.PicoLink(port, send_commands=True).send_target(sg.MIN_RAD)
    assert port.written == b"a\xff"


def test_angle_byte_is_always_in_range():
    for rad in (-3.0, sg.MIN_RAD, -1.0, 0.0, sg.MAX_RAD, 3.0):
        data = sg.encode_angle(rad)
        assert len(data) == 2
        assert 0 <= data[1] <= 255


def test_joint_range_matches_the_description():
    assert sg.MIN_RAD == pytest.approx(-2.735)
    assert sg.MAX_RAD == pytest.approx(0.06)


def test_the_servo_uses_the_shared_plate_constants():
    from colman_description import plates

    assert sg.MIN_RAD == plates.OPEN_PLATE_RAD and sg.MAX_RAD == plates.CLOSED_PLATE_RAD
    assert sg.OPEN_BYTE == plates.OPEN_BYTE and sg.CLOSE_BYTE == plates.CLOSED_BYTE
    assert sg.encode_angle(plates.OPEN_PLATE_RAD) == b"a" + bytes([plates.OPEN_BYTE])
    assert sg.encode_angle(plates.CLOSED_PLATE_RAD) == b"a" + bytes(
        [plates.CLOSED_BYTE]
    )
