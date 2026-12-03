from types import SimpleNamespace

from geometry_msgs.msg import Twist

from yahboomcar_nav.field_tracker import Tracker, TurnHold


def test_turn_holds_correction_until_a_post_turn_scan():
    hold = TurnHold()
    hold.scan_time = 10.0
    hold.observe_odom(0.45, 10.0, 10.0, localized=True)
    assert hold.can_carry(10.1)
    assert not hold.ready_to_match(10.1, 10.1)
    hold.observe_odom(-0.45, 10.3, 10.3, localized=False)
    hold.observe_odom(0.0, 10.48, 10.48, localized=False)
    assert not hold.ready_to_match(10.47, 10.48)
    assert hold.ready_to_match(10.49, 10.49)
    assert hold.pending
    hold.reset()
    assert not hold.pending


def test_hold_requires_fresh_inputs_and_a_recent_starting_match():
    hold = TurnHold()
    hold.observe_odom(0.45, 10.0, 10.0, localized=False)
    hold.scan_time = 10.0
    assert not hold.can_carry(10.1)
    hold.reset()
    hold.observe_odom(0.45, 10.1, 10.1, localized=True)
    assert not hold.can_carry(10.45)
    hold.scan_time = 10.49
    assert not hold.can_carry(10.52)
    hold.observe_odom(0.45, 22.2, 22.2, localized=False)
    hold.scan_time = 22.2
    assert not hold.can_carry(22.2)


def test_forward_command_waits_for_relocalization_while_turning_can_continue():
    published = []
    tracker = SimpleNamespace(turn=TurnHold(), output=SimpleNamespace(publish=published.append),
                              can_carry=lambda: True, localized=lambda: True)
    tracker.turn.pending = True
    forward = Twist()
    forward.linear.x = 0.15
    rotate = Twist()
    rotate.angular.z = 0.45
    Tracker.command(tracker, forward)
    Tracker.command(tracker, rotate)
    assert published[0].linear.x == 0
    assert published[1].angular.z == 0.45
    tracker.can_carry = lambda: False
    Tracker.command(tracker, rotate)
    assert published[-1].angular.z == 0
    tracker.turn.reset()
    Tracker.command(tracker, forward)
    assert published[-1].linear.x == 0.15
