from colman_motion.servo_gripper import ECHO_TIMEOUT_S, PicoLink, encode_angle


class FakePort:
    """A port whose reads return what a Pico would send after each write."""

    def __init__(self, replies=None, old=b""):
        self.replies = replies  # None: echo every write; else a list of byte strings
        self.waiting = old  # bytes already in the input buffer
        self.written = []

    def write(self, data):
        self.written.append(data)
        if self.replies is None:
            self.waiting += data
        elif self.replies:
            self.waiting += self.replies.pop(0)

    def read(self):
        data, self.waiting = self.waiting, b""
        return data


def link(port):
    return PicoLink(port, send_commands=True, sleep=lambda s: None)


def test_a_command_is_written_and_returned():
    port = FakePort()
    sent = link(port).send_target(-1.084)
    assert sent == encode_angle(-1.084) == b"a\xcc"
    assert port.written == [b"a\xcc"]


def test_nothing_is_written_when_commands_are_off():
    port = FakePort()
    off = PicoLink(port, send_commands=False)
    assert off.send_target(-1.084) is None
    assert port.written == []


def test_an_echo_of_the_command_confirms_it():
    pico = link(FakePort())
    command = pico.send_target(-2.735)
    assert pico.wait_for_echo(command) == (True, "")


def test_a_stale_echo_from_an_earlier_command_does_not_confirm_a_new_one():
    port = FakePort(replies=[], old=b"a\xff")  # the Pico stays silent now
    pico = link(port)
    command = pico.send_target(-2.735)  # asks for the same bytes as the old echo
    ok, why = pico.wait_for_echo(command, timeout_s=0)
    assert ok is False and "did not answer" in why


def test_no_answer_is_reported():
    port = FakePort(replies=[])
    pico = link(port)
    command = pico.send_target(-1.084)
    ok, why = pico.wait_for_echo(command, timeout_s=0)
    assert ok is False and why == "the Pico did not answer"


def test_a_different_answer_is_reported_with_what_came_back():
    port = FakePort(replies=[b"a\x10"])
    pico = link(port)
    command = pico.send_target(-1.084)
    ok, why = pico.wait_for_echo(command, timeout_s=0)
    assert ok is False and "b'a\\x10'" in why and "b'a\\xcc'" in why


def test_an_echo_that_arrives_in_pieces_still_confirms():
    port = FakePort(replies=[])
    pico = link(port)
    command = pico.send_target(-1.084)
    pieces = [b"a", b"\xcc"]
    original = port.read
    port.read = lambda: pieces.pop(0) if pieces else original()
    assert pico.wait_for_echo(command) == (True, "")


def test_the_wait_is_short_enough_not_to_hold_up_a_pick():
    assert ECHO_TIMEOUT_S <= 1.0
