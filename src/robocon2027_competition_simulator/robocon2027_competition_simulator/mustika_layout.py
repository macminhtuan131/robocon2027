"""Fixture poses for the single-team Mustika mission practice."""

from math import pi

from .tower_layout import write_object_poses

TR_START = (-1.18, 4.25, 0.0, 0.0)
BR_START = (-2.43, -1.40, 0.60, pi)
MUSTIKA_RADIUS = 0.105
BLOCKS = (
    ("cube_red_13", -2.72, 2.72, 0.775, 0.0),
    ("cube_red_14", -2.72, 2.72, 1.125, 0.0),
    ("cube_sky_03", -2.72, 2.72, 1.4, pi / 2),
    ("cube_red_15", 0.0, 2.72, 0.775, 0.0),
    ("cube_red_16", 0.0, 2.72, 1.125, 0.0),
    ("cube_sky_04", 0.0, 2.72, 1.4, pi / 2),
)
TOWERS = (
    ("red_l1_north", False, BLOCKS[:3]),
    ("shared_l1_north", True, BLOCKS[3:]),
)


def write_practice_world(source, destination):
    write_object_poses(source, destination, BLOCKS)
