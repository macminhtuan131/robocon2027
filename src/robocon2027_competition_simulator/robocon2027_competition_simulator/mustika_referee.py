"""Verify the Mustika practice against Gazebo poses and physical contacts."""

import json
import math

from gz.msgs.contacts_pb2 import Contacts
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GazeboNode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from .mustika_layout import MUSTIKA_RADIUS, TOWERS
from .transfer_referee import projected_half_extents, relative_position

POSE_TOPIC = "/world/robocon2027/pose/info"
CONTACT_TOPIC = "/competition/mustika_contacts"
INTEREST = {"mustika", "robot1", "robot2"} | {
    block[0] for _, _, blocks in TOWERS for block in blocks
}
MISSION_POINTS = 250


def coordinates(point):
    return point.x, point.y, point.z


def complete_tower(poses, blocks):
    for index, (name, x, y, z, _) in enumerate(blocks):
        pose = poses[name]
        px, py, pz = coordinates(pose.position)
        q = pose.orientation
        is_cap = index == 2
        hx, hy, hz = projected_half_extents(q, 0.1 if is_cap else 0.175)
        if abs(px - x) + hx > 0.25 or abs(py - y) + hy > 0.25 or abs(pz - z) > 0.022:
            return False
        if is_cap and 2 * (q.w * q.y - q.x * q.z) < 0.97:
            return False
        if not is_cap and hz > 0.185:
            return False
    return True


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nsec / 1e9


class MustikaReferee(Node):
    def __init__(self):
        super().__init__("mustika_referee")
        self.snapshot = (0.0, {})
        self.contacts = (0.0, frozenset())
        self.transport = GazeboNode()
        self.transport.subscribe(Pose_V, POSE_TOPIC, self.poses_received)
        self.transport.subscribe(Contacts, CONTACT_TOPIC, self.contacts_received)
        self.publisher = self.create_publisher(String, "/competition/scoreboard", 10)
        self.towers_since = None
        self.mandate = False
        self.retrieved = False
        self.shared_grip = False
        self.handover = False
        self.carried_to_l2 = False
        self.rest = None
        self.enshrined = False
        self.invalid = None
        self.create_timer(0.025, self.evaluate)

    def poses_received(self, message):
        self.snapshot = (stamp(message), {p.name: p for p in message.pose if p.name in INTEREST})

    def contacts_received(self, message):
        names = frozenset(
            entity.name for contact in message.contact for entity in (contact.collision1, contact.collision2)
        )
        self.contacts = stamp(message), names

    def reject(self, reason):
        if self.invalid is None:
            self.invalid = reason
            self.get_logger().warning(f"REFEREE | {reason}")

    def evaluate(self):
        now, poses = self.snapshot
        if poses.keys() != INTEREST:
            return

        if not self.mandate:
            complete = [shared for _, shared, blocks in TOWERS if complete_tower(poses, blocks)]
            if len(complete) < 2 or not any(complete):
                self.towers_since = None
            elif self.towers_since is None:
                self.towers_since = now
            elif now - self.towers_since >= 0.35:
                self.mandate = True
                self.get_logger().info("REFEREE | Sanctuary Mandate fulfilled by two complete towers, one shared")

        if not self.invalid and not self.enshrined:
            self.check_mission(now, poses)

        self.publisher.publish(String(data=json.dumps({
            "scenario": "Mustika practice",
            "red": {
                "sanctuary_mandate": self.mandate,
                "retrieved": self.retrieved,
                "direct_handover": self.handover,
                "carried_to_l2": self.carried_to_l2,
                "enshrined": self.enshrined,
                "mission_points": MISSION_POINTS if self.enshrined else 0,
            },
            "invalid": self.invalid,
        })))

    def check_mission(self, now, poses):
        ball = poses["mustika"]
        tr, br = poses["robot1"], poses["robot2"]
        point = coordinates(ball.position)
        x, y, z = point
        contact_time, contact_names = self.contacts
        if abs(now - contact_time) > 0.11:
            contact_names = frozenset()
        held_by_tr = any("robot1" in name and "finger" in name for name in contact_names)
        held_by_br = any("robot2" in name and "finger" in name for name in contact_names)
        at_source = math.hypot(x, y - 4.25) < 0.19
        in_transfer = (-4 + MUSTIKA_RADIUS <= x <= -3 - MUSTIKA_RADIUS
                       and -1.8 + MUSTIKA_RADIUS <= y <= -0.8 - MUSTIKA_RADIUS)
        in_receptacle = math.hypot(x, y) < 0.035 and abs(z - 1.7547) < 0.025
        if not self.retrieved:
            if at_source and held_by_tr and z > 0.575 and not self.mandate:
                self.reject("TR lifted the Mustika before fulfillment of the Sanctuary Mandate")
            elif at_source and held_by_tr and z > 0.63:
                self.retrieved = True
                self.get_logger().info("REFEREE | TR lifted the Mustika from the ground pillar")
            return

        if any("robocon2027_field" in name and "mustika_pillar" not in name
               and "central_pillar" not in name for name in contact_names) or z <= MUSTIKA_RADIUS + 0.01:
            self.reject("the Mustika touched the arena outside a pillar receptacle")
            return

        if not self.handover:
            if held_by_tr and held_by_br and in_transfer:
                self.shared_grip = True
            if self.shared_grip and held_by_br and not held_by_tr and in_transfer:
                tr_forward, _ = relative_position(tr, ball)
                if tr_forward > 0.65:
                    self.handover = True
                    self.get_logger().info("REFEREE | direct handover verified by overlapping TR and BR finger contact")
            return

        if held_by_br and br.position.z > 0.86:
            self.carried_to_l2 = True
        if self.carried_to_l2 and in_receptacle and not held_by_tr and not held_by_br:
            if self.rest is None or math.dist(point, self.rest[1]) > 0.005:
                self.rest = (now, point)
            if now - self.rest[0] >= 0.7:
                self.enshrined = True
                self.get_logger().info(f"REFEREE | +{MISSION_POINTS} mission points for stable Mustika enshrinement")
        else:
            self.rest = None


def main():
    rclpy.init()
    node = MustikaReferee()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.transport.unsubscribe(POSE_TOPIC)
        node.transport.unsubscribe(CONTACT_TOPIC)
        node.destroy_node()
        rclpy.try_shutdown()
