"""Initial poses for the Builder Robot practice scenario."""

import math
import xml.etree.ElementTree as ET

BUILDER_START = (-2.28, -1.05, 0.60, math.pi)
CLIMB_START = (-2.28, 0.0, 0.60, 0.0)
SHARED_L1 = (0.0, -2.72)
SHARED_L2 = (-1.25, 1.25)
TRANSFER_BLOCKS = (
    ("cube_red_11", -3.54, -1.05, 0.775, 0.0),
    ("cube_red_12", -3.54, -1.55, 0.775, 0.0),
    ("cube_sky_01", -3.84, -1.30, 0.700, math.pi / 2),
)
OPPONENT_TOWER = (
    ("cube_blue_11", *SHARED_L2, 1.075, 0.0),
    ("cube_blue_12", *SHARED_L2, 1.425, 0.0),
    ("cube_sky_12", *SHARED_L2, 1.700, -math.pi / 2),
)


def write_practice_world(source, destination):
    """Stage existing match objects in the Transfer Area and on Level 2."""
    write_object_poses(source, destination, (*TRANSFER_BLOCKS, *OPPONENT_TOWER))


def write_object_poses(source, destination, placements):
    tree = ET.parse(source)
    includes = {item.findtext("name"): item for item in tree.findall("world/include")}
    for name, x, y, z, pitch in placements:
        includes[name].find("pose").text = f"{x} {y} {z} 0 {pitch:.12g} 0"
    tree.write(destination, encoding="utf-8", xml_declaration=True)
