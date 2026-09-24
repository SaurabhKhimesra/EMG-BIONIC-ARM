import math

import pytest

from emg_hand_bridge.gestures import (
    CHANNELS,
    GESTURES,
    JOINT_NAMES,
    POSES,
    GestureLatch,
    angle_to_counts,
    pose_degrees,
    pose_radians,
)


def test_every_pose_covers_every_channel():
    for gesture in GESTURES:
        assert len(POSES[gesture]) == len(CHANNELS)


def test_joint_names_line_up_with_channels():
    assert JOINT_NAMES == ("index_flex", "middle_flex", "thumb_flex",
                           "pinky_flex", "ring_flex")


@pytest.mark.parametrize(
    "adc,expected",
    [
        (1500, "grip"),
        (1001, "grip"),
        (500, "thumb"),
        (300, "thumb"),
        (700, "thumb"),
        (100, "open"),
        (199, "open"),
    ],
)
def test_thresholds_from_the_firmware(adc, expected):
    assert GestureLatch().update(adc) == expected


def test_grip_is_sticky_until_the_signal_really_drops():
    latch = GestureLatch()
    assert latch.update(1500) == "grip"
    # Relaxing back through the thumb band must not open the thumb.
    assert latch.update(500) == "grip"
    assert latch.update(350) == "grip"
    assert latch.update(150) == "open"
    # Once open, the thumb band works again.
    assert latch.update(500) == "thumb"


@pytest.mark.parametrize("adc", [250, 800, 999])
def test_dead_bands_leave_the_pose_alone(adc):
    latch = GestureLatch()
    latch.update(500)
    assert latch.gesture == "thumb"
    assert latch.update(adc) == "thumb"


def test_rejects_an_unknown_starting_gesture():
    with pytest.raises(ValueError):
        GestureLatch("spider_man")


def test_thumb_pose_extends_the_thumb_and_closes_the_rest():
    degrees = dict(zip(CHANNELS, pose_degrees("thumb")))
    assert degrees["thumb"] == 160
    assert degrees["index"] == 60
    assert degrees["middle"] == 60


def test_radians_match_degrees():
    for gesture in GESTURES:
        for deg, rad in zip(pose_degrees(gesture), pose_radians(gesture)):
            assert rad == pytest.approx(math.radians(deg))


@pytest.mark.parametrize(
    "angle,counts",
    [(0, 102.4), (180, 511.9)],
)
def test_servo_pulse_endpoints(angle, counts):
    assert angle_to_counts(angle) == pytest.approx(counts)


def test_servo_pulse_is_monotonic():
    values = [angle_to_counts(a) for a in range(0, 181, 30)]
    assert values == sorted(values)
