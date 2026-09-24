"""Thresholds and servo poses, mirrored from the firmware.

Everything here is copied out of firmware/Core/Src/main.c. The hand has no
encoders, so the only way the ROS side can say where the fingers are is to
run the same decision the firmware runs on the same ADC value. If you retune
a threshold in main.c, retune it here too or the two will disagree.

No rclpy import, so this is unit testable on its own.
"""

import math

# Envelope thresholds from the active branch of the main loop.
GRIP_ABOVE = 1000
THUMB_BAND = (300, 700)
OPEN_BELOW = 200

# PCA9685 channel order. main.c labels 0 index, 1 middle, 2 thumb and 3 pinky
# in its comments; channel 4 is never labelled, so it is the ring finger by
# elimination.
CHANNELS = ("index", "middle", "thumb", "pinky", "ring")

JOINT_NAMES = tuple(f"{name}_flex" for name in CHANNELS)

# Servo angles in degrees, in CHANNELS order. High is extended, low is flexed.
POSES = {
    "open": (155, 160, 160, 160, 160),
    "thumb": (60, 60, 160, 60, 80),
    "grip": (60, 60, 70, 60, 80),
}

GESTURES = tuple(POSES)


class GestureLatch:
    """Reproduces the latching in the firmware's main loop.

    Two things here are easy to miss and both come straight from main.c.

    A grip is sticky: once the signal crosses GRIP_ABOVE the hand stays shut
    until it falls under OPEN_BELOW. Without that, a hand relaxing from a
    grip passes back down through the thumb band and the fingers would flick
    into a thumbs up on the way out.

    The gaps between the bands (200..300 and 700..1000) match no branch, so
    the pose simply does not change while the signal sits in one.
    """

    def __init__(self, gesture="open"):
        if gesture not in POSES:
            raise ValueError(f"unknown gesture: {gesture}")
        self.gesture = gesture
        self._gripping = gesture == "grip"

    def update(self, adc):
        """Fold in one ADC count and return the gesture now held."""
        if adc > GRIP_ABOVE:
            self.gesture = "grip"
            self._gripping = True
        elif THUMB_BAND[0] <= adc <= THUMB_BAND[1] and not self._gripping:
            self.gesture = "thumb"
        elif adc < OPEN_BELOW:
            self.gesture = "open"
            self._gripping = False
        return self.gesture


def pose_degrees(gesture):
    """Servo angles for a gesture, in CHANNELS order."""
    return POSES[gesture]


def pose_radians(gesture):
    """Same pose as joint positions for a JointState message."""
    return tuple(math.radians(deg) for deg in POSES[gesture])


def angle_to_counts(angle_deg):
    """Convert a servo angle to a PCA9685 off-time count.

    Same arithmetic as PCA9685_SetServoAngle in main.c: at 50 Hz a 4096 step
    period covers 20 ms, so 0.5 ms is 102.4 counts and 2.5 ms is 511.9.
    """
    return (angle_deg * (511.9 - 102.4) / 180.0) + 102.4
