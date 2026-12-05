"""Shared AmazingHand joint ID / middle-pose mapping.

Left palm is mirrored vs right: anatomical index/ring swap physical IDs.
"""

from __future__ import annotations

from typing import List, Tuple

# Anatomical order for /amazing_hand/cmd[0..15]
# Right: Index Middle Ring Thumb
# Left:  Index(15,16) Middle(13,14) Ring(11,12) Thumb(17,18)
JOINT_IDS: List[int] = [
    1, 2, 3, 4, 5, 6, 7, 8,
    15, 16, 13, 14, 11, 12, 17, 18,
]

MIDDLE_POS_RIGHT: List[float] = [-1.0, 5.0, -1.0, 6.0, 0.0, 9.0, -3.0, 4.0]
MIDDLE_POS_LEFT: List[float] = [-5.0, 5.0, -6.0, 0.0, -10.0, 15.0, -6.0, 5.0]

# Per-finger servo pairs: (id_a, id_b) for hand 1=right / 2=left
FINGER_IDS = {
    "index": {1: (1, 2), 2: (15, 16)},
    "middle": {1: (3, 4), 2: (13, 14)},
    "ring": {1: (5, 6), 2: (11, 12)},
    "thumb": {1: (7, 8), 2: (17, 18)},
}


def mirror_left(angle1: float, angle2: float) -> Tuple[float, float]:
    """Left hand mechanical mirror: swap + negate servo offsets."""
    return (-angle2, -angle1)
