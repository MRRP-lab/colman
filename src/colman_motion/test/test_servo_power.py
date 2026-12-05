from colman_motion.servo_gripper_control import (
    SERVO_POWER_PIN,
    SERVO_POWER_UP_S,
    ServoPower,
)


def make(results=(True,)):
    calls, slept = [], []
    queue = list(results)

    def set_output(pin, state):
        calls.append((pin, state))
        return queue.pop(0) if len(queue) > 1 else queue[0]

    return ServoPower(set_output, sleep=slept.append), calls, slept


def test_the_supply_is_configurable_output_0_which_is_pin_8():
    assert SERVO_POWER_PIN == 8  # 0-7 standard, 8-15 configurable, 16-17 tool


def test_the_supply_is_switched_on_and_given_time_to_come_up():
    power, calls, slept = make()
    assert power.ensure_on() is True
    assert calls == [(SERVO_POWER_PIN, True)]
    assert slept == [SERVO_POWER_UP_S]


def test_it_is_asserted_again_before_every_move_without_waiting_again():
    power, calls, slept = make()
    for _ in range(3):
        assert power.ensure_on() is True
    assert calls == [(SERVO_POWER_PIN, True)] * 3
    assert slept == [SERVO_POWER_UP_S]


def test_a_failed_switch_is_reported_and_not_waited_for():
    power, calls, slept = make([False])
    assert power.ensure_on() is False
    assert slept == []
    assert power.confirmed is False


def test_it_waits_after_the_first_success_following_a_failure():
    power, calls, slept = make([False, True])
    assert power.ensure_on() is False
    assert power.ensure_on() is True
    assert slept == [SERVO_POWER_UP_S]


def test_it_only_switches_off_when_asked():
    power, calls, _ = make()
    power.ensure_on()
    power.ensure_on()
    assert all(state is True for _, state in calls)
    assert power.turn_off() is True
    assert calls[-1] == (SERVO_POWER_PIN, False)


def test_a_failed_switch_off_is_reported():
    power, calls, _ = make([True, False])
    power.ensure_on()
    assert power.turn_off() is False


def test_after_it_is_cut_the_supply_gets_time_to_come_up_again():
    power, calls, slept = make()
    power.ensure_on()
    power.turn_off()
    power.ensure_on()
    assert slept == [SERVO_POWER_UP_S, SERVO_POWER_UP_S]
