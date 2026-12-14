"""Observe the practice transfer from Gazebo state, independently of the robots."""

import json
import math

from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GazeboNode
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from .transfer_demo import yaw_of

BLOCK = "cube_red_11"
TRANSFER_Z = 0.60
BLOCK_HALF = 0.175
TRANSFER_POINTS = 5


def projected_half_extents(q, half=BLOCK_HALF):
    """Project an oriented cube onto the world axes."""
    x, y, z, w = q.x, q.y, q.z, q.w
    rows = (
        (1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)),
        (2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)),
        (2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)),
    )
    return tuple(half * sum(abs(value) for value in row) for row in rows)


def relative_position(robot, block):
    theta = yaw_of(robot.orientation)
    dx, dy = block.position.x - robot.position.x, block.position.y - robot.position.y
    return (dx * math.cos(theta) + dy * math.sin(theta),
            -dx * math.sin(theta) + dy * math.cos(theta))


class TransferReferee(Node):
    def __init__(self):
        super().__init__("transfer_referee")
        self.poses = {}
        self.transport = GazeboNode()
        self.transport.subscribe(Pose_V, "/world/robocon2027/pose/info", self.poses_received)
        self.score_pub = self.create_publisher(String, "/competition/scoreboard", 10)
        self.carry_detected = False
        self.at_transfer = False
        self.invalid = False
        self.clear_since = None
        self.last_settled_position = None
        self.awarded = set()
        self.builder_collected = False
        self.create_timer(0.1, self.evaluate)

    def poses_received(self, message):
        self.poses = {pose.name: pose for pose in message.pose
                      if pose.name in (BLOCK, "robot1", "robot2")}

    def evaluate(self):
        poses = self.poses
        if poses.keys() != {BLOCK, "robot1", "robot2"}:
            return
        tr, br, block = poses["robot1"], poses["robot2"], poses[BLOCK]
        bx, by, bz = block.position.x, block.position.y, block.position.z
        dx, dy, dz = projected_half_extents(block.orientation)
        near_x, near_y = relative_position(tr, block)
        fully_inside = -4 <= bx - dx and bx + dx <= -3 and -1.8 <= by - dy and by + dy <= -0.8
        in_grasp = 0.40 <= near_x <= 0.66 and abs(near_y) < 0.10
        above_storage = -5.5 <= bx <= -3.5 and 4.5 <= by <= 5.5 and bz - dz > 0.40

        if not self.carry_detected and in_grasp and above_storage:
            self.carry_detected = True
            self.get_logger().info(f"REFEREE | {BLOCK} lifted from Storage")
        if self.carry_detected and not self.at_transfer and fully_inside and in_grasp and tr.position.z > 0.53:
            self.at_transfer = True
        if self.carry_detected and not self.at_transfer:
            ramp_surface = 0.60 * (2.7 - by) / 3.5 if -4 <= bx <= -3 and -0.8 <= by <= 2.7 else 0
            on_storage_stack = -5.5 <= bx <= -3.5 and 4.5 <= by <= 5.5 and bz - dz >= 0.34
            if not in_grasp or (not on_storage_stack and bz - dz <= ramp_surface + 0.015):
                if not self.invalid:
                    self.get_logger().warning("REFEREE | block left the gripper before reaching the Transfer Area")
                self.invalid = True

        # The gripper tip is 0.585 m forward of the base. Verify the
        # transporter has withdrawn before crediting a stable placement.
        transporter_clear = near_x > 0.585 + dx + 0.025
        level_on_floor = abs(bz - dz - TRANSFER_Z) < 0.018 and dz < BLOCK_HALF + 0.012
        now = self.get_clock().now().nanoseconds / 1e9
        if self.at_transfer and not self.invalid and fully_inside and level_on_floor and transporter_clear:
            point = (bx, by, bz)
            if self.last_settled_position is None or math.dist(point, self.last_settled_position) > 0.008:
                self.clear_since = now
                self.last_settled_position = point
            if now - self.clear_since >= 0.45 and BLOCK not in self.awarded:
                self.awarded.add(BLOCK)
                self.get_logger().info(f"REFEREE | +{TRANSFER_POINTS} red transfer points for {BLOCK}")
        else:
            self.last_settled_position = None
            self.clear_since = None

        br_forward, br_lateral = relative_position(br, block)
        if (BLOCK in self.awarded and not self.builder_collected and bz - dz > TRANSFER_Z + 0.10
                and abs(br_lateral) < 0.10 and 0.38 < br_forward < 0.67):
            self.builder_collected = True
            self.get_logger().info("REFEREE | confirmed BR lifted the scored Earth Block")

        self.score_pub.publish(String(data=json.dumps({
            "scenario": "single Earth Block transfer",
            "red": {"transfer_points": TRANSFER_POINTS * len(self.awarded),
                    "delivered_blocks": sorted(self.awarded)},
            "builder_collected": self.builder_collected,
            "verification": "Gazebo object and robot poses",
        })))


def main():
    rclpy.init()
    node = TransferReferee()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.transport.unsubscribe("/world/robocon2027/pose/info")
        node.destroy_node()
        rclpy.try_shutdown()
