"""Timed competition scoring from Gazebo object poses and gripper contacts."""

from dataclasses import dataclass, field
import json
import math

from gz.msgs.boolean_pb2 import Boolean
from gz.msgs.contacts_pb2 import Contacts
from gz.msgs.pose_v_pb2 import Pose_V
from gz.msgs.world_control_pb2 import WorldControl
from gz.transport import Node as GazeboNode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .match_strategy import MATCH_START_TOPIC, START_QOS, TEAMS
from .mustika_layout import MUSTIKA_RADIUS
from .mustika_referee import coordinates, stamp
from .transfer_referee import projected_half_extents

WORLD = "/world/robocon2027"
SKY = {f"cube_sky_{i:02}" for i in range(1, 13)}
EARTH = {f"cube_{team}_{i:02}" for team in TEAMS for i in range(1, 21)}
BLOCKS = SKY | EARTH
OBJECTS = BLOCKS | {"mustika"}
ROBOTS = {name for pair in TEAMS.values() for name in pair}
SPOTS = (
    *[(x, y, 0.6, x == 0) for x in (-2.72, 0.0, 2.72) for y in (-2.72, 2.72)],
    *[(x, y, 0.9, True) for x in (-1.25, 1.25) for y in (-1.25, 1.25)],
)


def in_transfer(team, point, half):
    x, y, _ = point
    hx, hy, _ = half
    center = -3.5 if team == "red" else 3.5
    return abs(x - center) + hx <= 0.50 and abs(y + 1.3) + hy <= 0.50


@dataclass
class TeamScore:
    delivered: set = field(default_factory=set)
    layers: list = field(default_factory=lambda: [0, 0])
    sky: int = 0
    tower_points: int = 0
    mission: int = 0

    def result(self, mandate):
        transfer = 5 * len(self.delivered)
        return {
            "score": transfer + self.tower_points + self.mission,
            "transfer_points": transfer,
            "tower_points": self.tower_points,
            "mission_points": self.mission,
            "delivered": sorted(self.delivered),
            "l1_blocks": self.layers[0],
            "l2_blocks": self.layers[1],
            "sky_caps": self.sky,
            "sanctuary_mandate": mandate,
        }


class MatchReferee(Node):
    def __init__(self):
        super().__init__("match_referee")
        self.duration = 180.0
        self.started = None
        self.final = None
        self.snapshot = (0.0, {})
        self.contacts = {}
        self.sources = {}
        self.delivered = {team: set() for team in TEAMS}
        self.reached_transfer = set()
        self.ownership = {}
        self.carried_by_builder = {}
        self.mandates = set()
        self.stable = {}
        self.mustika_team = None
        self.mustika_shared = False
        self.mustika_handover = False
        self.mustika_invalid = False
        self.first_enshrined = None
        self.last_seen = None

        self.transport = GazeboNode()
        self.transport.subscribe(Pose_V, f"{WORLD}/pose/info", self.read_poses)
        for robot in ROBOTS:
            for finger in ("left_finger", "right_finger"):
                topic = f"/competition/contacts/{robot}/{finger}"
                self.transport.subscribe(Contacts, topic, self.contact_receiver(robot, finger))
        self.active = self.create_publisher(Bool, MATCH_START_TOPIC, START_QOS)
        self.score = self.create_publisher(String, "/competition/scoreboard", START_QOS)
        self.create_service(Trigger, "/competition/start", self.start)
        self.create_timer(0.035, self.tick)
        self.get_logger().info("Ready. Call /competition/start after the robots spawn.")

    def read_poses(self, message):
        self.snapshot = stamp(message), {p.name: p for p in message.pose if p.name in OBJECTS | ROBOTS}

    def contact_receiver(self, robot, finger):
        def receive(message):
            touched = set()
            for contact in message.contact:
                for entity in (contact.collision1, contact.collision2):
                    model = entity.name.split("::", 1)[0]
                    if model in OBJECTS:
                        touched.add(model)
            self.contacts[robot, finger] = stamp(message), touched
        return receive

    def start(self, _, response):
        now, poses = self.snapshot
        if self.started is not None:
            response.message = "Relaunch Gazebo to start from a fresh arena."
        elif not (OBJECTS | ROBOTS) <= poses.keys():
            response.message = "Waiting for the Gazebo field and four robots."
        else:
            self.started = now
            self.sources = {name: poses[name].position.z for name in OBJECTS}
            self.active.publish(Bool(data=True))
            response.success = True
            response.message = "180-second match started."
            self.get_logger().info(f"MATCH | Started at simulation time {now:.3f}")
        return response

    def is_stable(self, name, point, now):
        previous = self.stable.get(name)
        if previous is None or math.dist(point, previous[0]) > 0.008:
            previous = point, now
            self.stable[name] = previous
        return now - previous[1] >= 0.30

    def track_deliveries(self, poses, held, now, mature):
        for team, (tr, br) in TEAMS.items():
            for name in held[tr] & BLOCKS:
                point = coordinates(poses[name].position)
                half = projected_half_extents(poses[name].orientation, 0.1 if name in SKY else 0.175)
                if point[2] > self.sources[name] + 0.045 and in_transfer(team, point, half):
                    self.reached_transfer.add((team, name))
            for name in held[br] & BLOCKS:
                if poses[name].position.z > 0.83:
                    self.carried_by_builder[name] = team
        for team, name in self.reached_transfer:
            tr, br = TEAMS[team]
            if name in self.delivered[team] or name in held[tr]:
                continue
            pose = poses[name]
            point = coordinates(pose.position)
            half = projected_half_extents(pose.orientation, 0.1 if name in SKY else 0.175)
            settled = name in mature and abs(point[2] - half[2] - 0.6) < 0.025
            if in_transfer(team, point, half) and (settled or name in held[br]):
                self.delivered[team].add(name)
                self.get_logger().info(f"MATCH | {team} +5 for delivering {name}")

    def count_towers(self, poses, touched, mature, scores):
        completed = {team: [] for team in TEAMS}
        for x, y, floor, shared in SPOTS:
            levels = [[], [], []]
            for name in mature & BLOCKS - touched:
                pose = poses[name]
                px, py, pz = coordinates(pose.position)
                if abs(px - x) > 0.15 or abs(py - y) > 0.15:
                    continue
                cap = name in SKY
                hx, hy, hz = projected_half_extents(pose.orientation, 0.1 if cap else 0.175)
                if abs(px - x) + hx > .25 or abs(py - y) + hy > .25:
                    continue
                if cap and abs(pz - floor - 0.8) < 0.024:
                    q = pose.orientation
                    red_up = 2 * (q.w * q.y - q.x * q.z)
                    if abs(red_up) >= 0.97 and name in self.carried_by_builder:
                        levels[2].append((name, "red" if red_up > 0 else "blue"))
                elif not cap and hz < 0.185:
                    for layer in (0, 1):
                        if abs(pz - floor - 0.175 - 0.35 * layer) < 0.025:
                            owner = self.ownership.get(name, self.carried_by_builder.get(name))
                            if owner is not None:
                                levels[layer].append((name, owner))
            floor_index = int(floor > 0.6)
            for layer, candidates in enumerate(levels):
                if len(candidates) != 1:
                    break
                name, owner = candidates[0]
                if layer < 2:
                    self.ownership[name] = owner
                scores[owner].tower_points += (10 << layer) * (floor_index + 1)
                scores[owner].layers[floor_index] += 1
                if layer == 2:
                    scores[owner].sky += 1
                    completed[owner].append(shared)
        for team, towers in completed.items():
            if team not in self.mandates and len(towers) >= 2 and any(towers):
                self.mandates.add(team)
                self.get_logger().info(f"MATCH | {team} fulfilled the Sanctuary Mandate")

    def count_mustika(self, poses, held, mature, scores):
        point = coordinates(poses["mustika"].position)
        x, y, z = point
        at_source = math.hypot(x, y - 4.25) < 0.20
        if self.mustika_team is None and at_source and z > 0.60:
            for team, (tr, _) in TEAMS.items():
                if "mustika" in held[tr]:
                    self.mustika_team = team
                    self.mustika_invalid = team not in self.mandates
                    break
        if self.mustika_team is None or self.mustika_invalid:
            return
        team = self.mustika_team
        tr, br = TEAMS[team]
        tr_holds, br_holds = "mustika" in held[tr], "mustika" in held[br]
        radius = (MUSTIKA_RADIUS,) * 3
        if in_transfer(team, point, radius):
            self.mustika_shared |= tr_holds and br_holds
            self.mustika_handover |= self.mustika_shared and not tr_holds and br_holds
        in_cup = math.hypot(x, y) < 0.035 and abs(z - 1.754) < 0.025
        if "mustika" in mature and not (tr_holds or br_holds):
            if in_cup and self.mustika_handover and self.first_enshrined in (None, team):
                self.first_enshrined = team
                scores[team].mission = 250
            elif not at_source and self.first_enshrined is None:
                self.mustika_invalid = True

    def evaluate(self, now, poses):
        held = {robot: set() for robot in ROBOTS}
        for (robot, _), (last, names) in self.contacts.copy().items():
            if abs(now - last) < 0.12:
                held[robot].update(names)
        touched = set().union(*held.values())
        mature = {name for name in OBJECTS
                  if self.is_stable(name, coordinates(poses[name].position), now)}
        self.track_deliveries(poses, held, now, mature)
        scores = {team: TeamScore(delivered=self.delivered[team].copy()) for team in TEAMS}
        self.count_towers(poses, touched, mature, scores)
        self.count_mustika(poses, held, mature, scores)
        return {team: points.result(team in self.mandates) for team, points in scores.items()}

    def tick(self):
        if self.started is None or self.final is not None:
            return
        now, poses = self.snapshot
        elapsed = now - self.started
        if elapsed <= self.duration and (OBJECTS | ROBOTS) <= poses.keys():
            self.last_seen = elapsed, self.evaluate(now, poses)
        if self.last_seen is None:
            return
        elapsed_at_sample, teams = self.last_seen
        running = elapsed < self.duration
        result = {
            "running": running,
            "elapsed_sec": round(min(self.duration, elapsed), 3),
            "remaining_sec": round(max(0.0, self.duration - elapsed), 3),
            "field_sample_sec": round(elapsed_at_sample, 3),
            **teams,
        }
        if not running:
            ranking = {
                team: tuple(scores[key] for key in ("score", "mission_points", "sky_caps", "l2_blocks", "l1_blocks"))
                for team, scores in teams.items()
            }
            result["winner"] = "judges' decision required" if len(set(ranking.values())) == 1 else max(ranking, key=ranking.get)
            self.final = result
            self.active.publish(Bool(data=False))
        encoded = json.dumps(result)
        self.score.publish(String(data=encoded))
        if not running:
            ok, reply = self.transport.request(f"{WORLD}/control", WorldControl(pause=True),
                                               WorldControl, Boolean, 3000)
            self.get_logger().info(f"MATCH | FINAL {encoded}")
            if not ok or not reply.data:
                self.get_logger().error("The Gazebo pause request failed.")


def main():
    rclpy.init()
    referee = MatchReferee()
    try:
        rclpy.spin(referee)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        referee.destroy_node()
        rclpy.try_shutdown()
