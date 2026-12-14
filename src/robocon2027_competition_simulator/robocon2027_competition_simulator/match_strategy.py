"""Independent strategies for the two teams in the timed field trial."""

import math
from collections import Counter
from statistics import median

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from ros_gz_interfaces.msg import LogicalCameraImage
from std_msgs.msg import Bool, Float64MultiArray

from .tower_demo import EARTH_GRIP, GRIP_CENTER, TowerBuilder
from .transfer_demo import GRIP, OPEN, TransferRobot

TEAMS = {"red": ("robot1", "robot2"), "blue": ("robot3", "robot4")}
MATCH_START_TOPIC = "/competition/match_active"
START_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def start_pose(team, role):
    x = 5.15 if role == "transporter" else 4.35
    return (x if team == "blue" else -x, -5.15, 0.0, math.pi / 2)


def wall_cluster(samples):
    """Select the perpendicular returns from a wall rather than its corner."""
    bins = Counter(round(x / 0.02) for x, _ in samples)
    if not bins:
        return []
    center = max(bins, key=lambda key: bins[key - 1] + bins[key] + bins[key + 1]) * 0.02
    return [(x, y) for x, y in samples if abs(x - center) < 0.030]


class MatchRoute:
    def prepare(self, team):
        self.side = -1 if team == "red" else 1
        self.block = f"cube_{team}_11"
        self.match_active = False
        self.match_finished = False
        self.create_subscription(Bool, MATCH_START_TOPIC, self.on_match_state, START_QOS)

    def on_match_state(self, message):
        self.match_finished |= self.match_active and not message.data
        self.match_active = message.data
        if not message.data:
            self.drive()
            self.publish_drive()

    def step(self):
        super().step()
        if self.match_finished:
            raise ExternalShutdownException()

    def begin(self):
        self.wait_for(lambda: self.match_active and self.imu_offset is not None
                      and self.last_odom is not None and self.joints and self.scan is not None,
                      "the start signal and onboard sensors", wall_timeout=120)

    def go(self, x, y, speed=0.24, *, reverse=False):
        self.move(self.side * x, y, speed=speed, reverse=reverse)

    def inward(self):
        return 0.0 if self.side == -1 else math.pi

    def outward(self):
        return math.pi if self.side == -1 else 0.0

    def locate_ramp_lane(self):
        """Find the side of Level 1 from below to correct skid-steer drift."""
        inside = []
        for index, distance in enumerate(self.scan.ranges):
            angle = self.heading + self.scan.angle_min + index * self.scan.angle_increment
            if math.isfinite(distance):
                inward = -self.side * distance * math.cos(angle)
                forward = -distance * math.sin(angle)
                if 0.19 < inward < 1.25 and 0.75 < forward < 1.95:
                    inside.append((inward, forward))
        side_wall = wall_cluster(inside)
        if len(side_wall) < 8:
            return False
        distance = median(x for x, _ in side_wall)
        self.x = self.side * (3.0 + distance)
        return True

    def enter_ramp(self):
        self.face(-math.pi / 2)
        self.wait_for(self.locate_ramp_lane, "the Level 1 wall beside the ramp", wall_timeout=6)
        self.go(3.50, 3.20, 0.12)
        self.face(-math.pi / 2)
        self.wait_for(self.locate_ramp_lane, "the ramp alignment", wall_timeout=6)


class MatchTransporter(MatchRoute, TransferRobot):
    def __init__(self, team):
        super().__init__(f"{team}_match_transporter", start=start_pose(team, "transporter"),
                         namespace=TEAMS[team][0])
        self.objects = {}
        self.create_subscription(LogicalCameraImage, f"/{self.ns}/builder_camera",
                                 self.read_camera, qos_profile_sensor_data)
        self.prepare(team)

    def read_camera(self, frame):
        self.objects = {item.name: item.pose.position for item in frame.model}

    def run(self):
        self.begin()
        self.fingers(OPEN)
        self.lift(0.375)
        self.go(5.15, 3.46, 0.32)
        self.face(self.inward())
        self.go(3.88, 3.46, 0.22)
        self.face(math.pi / 2)
        self.wait_for(lambda: self.block in self.objects, "storage block in TR camera")
        p = self.objects[self.block]
        self.x, self.y = self.side * 3.76 + p.y, 4.81 - p.x
        # Align outside reach of the stack, then approach it head-on.
        if abs(p.y) > 0.035:
            self.go(3.76, 3.87, 0.12)
            self.face(math.pi / 2)
            p = self.objects[self.block]
            self.x, self.y = self.side * 3.76 + p.y, 4.81 - p.x
        self.move(self.x, 4.28, speed=0.11)
        self.face(math.pi / 2)
        self.actuator(self.finger_pub, ("left_finger_joint", "right_finger_joint"),
                      GRIP + 0.017, tolerance=0.041)
        self.lift(0.63)
        self.wait_for(lambda: self.block in self.objects and self.objects[self.block].z > 0.43,
                      "the Earth Block lifted clear of Storage", wall_timeout=5)
        self.get_logger().info(f"TR | lifted {self.block} from Storage")
        self.go(3.76, 3.77, 0.16, reverse=True)
        self.face(self.inward())
        self.go(3.50, 3.77, 0.15)
        self.enter_ramp()
        self.go(3.50, -1.06, 0.23)
        self.face(-math.pi / 2)
        self.lift(0.035)
        self.fingers(OPEN)
        self.go(3.50, -0.35, 0.13, reverse=True)
        self.get_logger().info(f"TR | released {self.block} in the Transfer Area")
        rclpy.spin(self)


class MatchBuilder(MatchRoute, TowerBuilder):
    def __init__(self, team):
        super().__init__(f"{team}_match_builder", start=start_pose(team, "builder"),
                         namespace=TEAMS[team][1])
        self.prepare(team)

    def stage(self):
        self.fingers(OPEN)
        self.lift(0.29)
        self.set_axles([-0.024, 0.0, 0.0, -0.024])
        self.go(4.35, 3.43, 0.32)
        self.face(self.inward())
        self.go(3.66, 3.43, 0.17)
        self.enter_ramp()
        self.go(3.50, -1.30, 0.23)
        self.face(self.inward())
        self.go(2.44, -1.30, 0.17)
        self.set_axles([0.0, 0.0, 0.0, 0.0])
        self.face(self.outward())
        self.get_logger().info("BR | on Level 1 and approaching the Transfer Area")

    def receive(self):
        candidate = None
        since = None

        def ready():
            nonlocal candidate, since
            item = self.objects.get(self.block)
            if item is None or not (0.64 < item.position.x < 1.55 and abs(item.position.y) < 0.40
                                    and abs(item.position.z + 0.115) < 0.045):
                candidate = None
                return False
            point = (item.position.x, item.position.y, item.position.z)
            if candidate is None or math.dist(point, candidate) > 0.02:
                candidate, since = point, self.seconds()
            return self.seconds() - since >= 2.5

        self.wait_for(ready, "a settled Earth Block in the Transfer Area", wall_timeout=145)
        self.grasp(self.block, 0.025, EARTH_GRIP, self.outward())
        observed = self.objects[self.block].position.z
        self.lift(0.29)
        self.wait_for(lambda: self.block in self.objects
                      and self.objects[self.block].position.z > observed + 0.12,
                      "a supported Earth Block in the gripper", wall_timeout=4)
        dx, dy = self.camera_offset(-0.65, 0.0)
        self.move(self.x + dx, self.y + dy, speed=0.15, reverse=True)

    def locate_southwest_corner(self):
        """Use the nearer side of L2 and its southern end to align on L1."""
        points = []
        for index, distance in enumerate(self.scan.ranges):
            angle = self.heading + self.scan.angle_min + index * self.scan.angle_increment
            if math.isfinite(distance):
                inward = -self.side * distance * math.cos(angle)
                dy = distance * math.sin(angle)
                if 0.82 < inward < 1.58 and 0.24 < dy < 2.25:
                    points.append((inward, dy))
        side = wall_cluster(points)
        if len(side) < 12:
            return False
        distance = median(x for x, _ in side)
        self.x = self.side * (1.5 + distance)
        self.y = -1.5 - min(y for _, y in side)
        return True

    def run(self):
        self.begin()
        self.stage()
        self.receive()
        self.face(-math.pi / 2)
        self.go(2.72, -2.15, 0.16)
        self.face(-math.pi / 2)
        self.wait_for(self.locate_southwest_corner, "the near corner of Level 2", wall_timeout=4)
        self.move(self.x, -2.72 + GRIP_CENTER, speed=0.09)
        self.align_foundation()
        self.release_foundation()
        dx, dy = self.camera_offset(-0.58, 0.0)
        self.move(self.x + dx, self.y + dy, speed=0.15, reverse=True)
        self.get_logger().info(f"BR | placed {self.block} on the southern L1 Building Spot")
        rclpy.spin(self)

    def align_foundation(self):
        x, y = self.side * 2.72, -2.72
        for _ in range(3):
            self.wait_for(self.locate_southwest_corner, "Level 2 corner during final alignment", wall_timeout=4)
            block = self.objects.get(self.block)
            if block is None:
                raise RuntimeError("Lost the Earth Block before placement")
            dx, dy = self.camera_offset(block.position.x, block.position.y)
            if math.hypot(x - self.x - dx, y - self.y - dy) < 0.037:
                return
            bearing = math.atan2(y - self.y, x - self.x)
            self.face(bearing - math.atan2(block.position.y, block.position.x))
            distance = math.hypot(x - self.x, y - self.y) - math.hypot(dx, dy)
            if abs(distance) > 0.025:
                dx, dy = self.camera_offset(distance, 0.0)
                self.move(self.x + dx, self.y + dy, speed=0.06, reverse=distance < 0)

        self.wait_for(self.locate_southwest_corner, "Level 2 corner before release", wall_timeout=4)
        block = self.objects[self.block].position
        dx, dy = self.camera_offset(block.x, block.y)
        forward = (x - self.x - dx) * math.cos(self.heading) + (y - self.y - dy) * math.sin(self.heading)
        if abs(forward) > 0.018:
            dx, dy = self.camera_offset(forward, 0.0)
            self.move(self.x + dx, self.y + dy, speed=0.06, reverse=forward < 0)

    def release_foundation(self):
        # The block can settle lower in the jaws during travel. Use its
        # observed floor clearance and release once it is low over the spot.
        block = self.objects[self.block].position
        lift = self.joints[f"{self.ns}/lift_joint"]
        center_above_floor = block.z + 0.29
        target = lift - max(0.0, center_above_floor - 0.199)
        self.lift_pub.publish(Float64MultiArray(data=[target]))
        self.wait_for(lambda: self.block in self.objects
                      and self.objects[self.block].position.z + 0.29 < 0.270,
                      "the carried block within 95 mm of the Building Spot floor", wall_timeout=8)
        self.fingers(OPEN)


def main():
    _, team, role = remove_ros_args()
    rclpy.init()
    robot = MatchTransporter(team) if role == "transporter" else MatchBuilder(team)
    try:
        robot.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as error:
        robot.get_logger().error(f"{error} at ({robot.x:.3f}, {robot.y:.3f})")
    finally:
        if rclpy.ok():
            robot.drive()
            robot.publish_drive()
        robot.destroy_node()
        rclpy.try_shutdown()
