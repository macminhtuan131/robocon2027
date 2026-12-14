"""Build a shared L1 tower, climb the L2 step, and flip a Sky Block in place."""

import math
from statistics import median

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Altimeter, LogicalCameraImage
from std_msgs.msg import Float64MultiArray

from .tower_layout import BUILDER_START, CLIMB_START, OPPONENT_TOWER, SHARED_L1, TRANSFER_BLOCKS
from .transfer_demo import OPEN, TransferRobot

GRIP_CENTER = 0.54
EARTH_GRIP = -0.025
SKY_GRIP = 0.043
AXLES = (("front", 0.24), ("fore_middle", 0.08), ("aft_middle", -0.08), ("rear", -0.24))


class TowerBuilder(TransferRobot):
    def __init__(self, name="tower_builder", *, start=BUILDER_START, namespace=None):
        super().__init__(name, start=start, default_role="builder", namespace=namespace)
        self.declare_parameter("exercise", "full")
        self.exercise = self.get_parameter("exercise").value
        if self.exercise == "l2":
            self.x, self.y, _, self.start_yaw = CLIMB_START
            self.heading = self.start_yaw
        self.objects = {}
        self.camera_received = False
        self.altitude = None
        self.create_subscription(
            LogicalCameraImage, f"/{self.ns}/builder_camera", self.read_camera, qos_profile_sensor_data
        )
        self.create_subscription(
            Altimeter, f"/{self.ns}/builder_altimeter", self.read_altimeter, qos_profile_sensor_data
        )
        self.wrist_pub = self.create_publisher(
            Float64MultiArray, f"/{self.ns}/wrist_position_controller/commands", 10
        )
        self.climber_pub = self.create_publisher(
            Float64MultiArray, f"/{self.ns}/climber_position_controller/commands", 10
        )

    def read_camera(self, frame):
        # Only camera-relative detections are used. The simulator camera's
        # world pose is deliberately excluded from the controller input.
        self.objects = {item.name.split("::")[-1]: item.pose for item in frame.model}
        self.camera_received = True

    def read_altimeter(self, msg):
        self.altitude = msg.vertical_position

    def wrist(self, angle):
        self.actuator(self.wrist_pub, ("wrist_joint",), angle, tolerance=0.018)

    def set_axles(self, positions):
        joints = [f"{side}_{axle}_extend_joint" for axle, _ in AXLES for side in ("left", "right")]
        targets = [position for position in positions for _ in range(2)]
        self.command_positions(self.climber_pub, joints, targets, 0.013)

    def locate(self, item):
        def visible():
            pose = self.objects.get(item)
            return pose is not None and 0.48 < pose.position.x < 1.95 and abs(pose.position.y) < 0.55
        self.wait_for(visible, f"{item} in Builder camera")
        return self.objects[item]

    def camera_offset(self, local_x, local_y):
        c, s = math.cos(self.heading), math.sin(self.heading)
        return local_x*c - local_y*s, local_x*s + local_y*c

    def approach_block(self, item, approach_yaw, reference, *, grip_center=GRIP_CENTER):
        pose = self.locate(item)
        if reference is not None:
            # The fixture is on a surveyed point. Camera range and bearing
            # correct accumulated odometry error before the next drive.
            dx, dy = self.camera_offset(pose.position.x, pose.position.y)
            self.x, self.y = reference[0] - dx, reference[1] - dy
        if abs(pose.position.y) > 0.045:
            # Align while the open fingers are still clear of the block.
            dx, dy = self.camera_offset(pose.position.x - 0.91, pose.position.y)
            self.move(self.x + dx, self.y + dy, speed=0.15)
            self.face(approach_yaw)
            pose = self.locate(item)
        dx, dy = self.camera_offset(pose.position.x - grip_center, pose.position.y)
        self.move(self.x + dx, self.y + dy, speed=0.12)
        self.face(approach_yaw)
        return pose.position.z

    def grasp(self, item, pick_height, grip, approach_yaw, *, reference=None):
        self.fingers(OPEN)
        self.lift(pick_height)
        for attempt in range(3):
            observed_z = self.approach_block(item, approach_yaw, reference if attempt == 0 else None)
            self.actuator(self.finger_pub, ("left_finger_joint", "right_finger_joint"),
                          grip + 0.005 * attempt, tolerance=0.023)
            if reference is None:
                return

            # Verify the lift with the onboard camera before driving away.
            self.lift(pick_height + 0.12)
            pose = self.objects.get(item)
            if pose is not None and pose.position.z > observed_z + 0.075:
                return

            # Put a slipping block back onto the same transfer floor before
            # opening. The next approach uses a fresh camera detection.
            self.get_logger().warning(f"BR | regrasping {item} after the lift check")
            rise = max(0.0, pose.position.z - observed_z) if pose is not None else 0.0
            self.lift(max(pick_height, pick_height + 0.12 - rise))
            self.fingers(OPEN)
            dx, dy = self.camera_offset(-0.24, 0.0)
            self.move(self.x + dx, self.y + dy, speed=0.12, reverse=True)
        raise RuntimeError(f"Could not lift {item} after three grasps")

    def leave_transfer(self, y):
        self.move(-2.28, y, speed=0.16, reverse=True)
        # Back down the lane with the block facing inward from the perimeter.
        self.face(math.pi / 2)
        self.move(-2.28, SHARED_L1[1], speed=0.26, reverse=True)
        self.face(0.0)

    def localize_south_lane(self):
        """Use the known south face and west corner of L2 as LiDAR landmarks."""
        points = []
        for index, distance in enumerate(self.scan.ranges):
            if not math.isfinite(distance):
                continue
            angle = self.heading + self.scan.angle_min + index * self.scan.angle_increment
            x, y = distance * math.cos(angle), distance * math.sin(angle)
            if -1.25 < x < 1.25 and 0.75 < y < 1.55:
                points.append((x, y))
        north_hits = [y for x, y in points if abs(x) <= 0.18]
        if len(north_hits) < 6:
            return False
        wall_range = median(north_hits)
        edges = [x for x, y in points if abs(y - wall_range) < 0.013]
        west_corner = min(edges, default=0.0)
        if not -1.20 < west_corner < -0.15:
            return False
        self.x, self.y = -1.5 - west_corner, -1.5 - wall_range
        return True

    def place_on_shared_spot(self, level):
        height = (0.032, 0.382, 0.66)[level]
        self.move(-1.08, SHARED_L1[1], speed=0.21)
        self.face(0.0)
        self.wait_for(self.localize_south_lane, "the south face of Level 2", wall_timeout=5)
        if level == 0:
            goal_x, goal_y = SHARED_L1[0] - GRIP_CENTER, SHARED_L1[1]
        else:
            support = self.locate(TRANSFER_BLOCKS[level - 1][0]).position
            dx, dy = self.camera_offset(support.x - GRIP_CENTER, support.y)
            goal_x, goal_y = self.x + dx, self.y + dy
        self.move(goal_x, goal_y, speed=0.20)
        self.face(0.0)
        self.lift(height)
        self.fingers(OPEN)
        self.move(-2.28, SHARED_L1[1], speed=0.25, reverse=True)
        self.get_logger().info(f"BR | placed L1 layer {level + 1} on the shared Building Spot")

    def build_l1(self):
        for level, (item, x, y, _, _) in enumerate(TRANSFER_BLOCKS):
            if level > 0:
                self.face(math.pi / 2)
                self.move(-2.28, y, speed=0.25)
                self.face(math.pi)
            self.get_logger().info(f"BR | collecting {item} from the Transfer Area")
            sky = level == 2
            self.grasp(item, -0.05 if sky else 0.025, SKY_GRIP if sky else EARTH_GRIP,
                       math.pi, reference=(x, y))
            self.lift((0.29, 0.50, 0.78)[level])
            self.leave_transfer(y)
            self.place_on_shared_spot(level)

    def step_distance(self):
        scan = self.scan
        forward = [distance for index, distance in enumerate(scan.ranges)
                   if abs(scan.angle_min + index * scan.angle_increment) < 0.065
                   and math.isfinite(distance) and 0.45 < distance < 1.2]
        return median(forward) if forward else None

    def climb(self):
        self.get_logger().info("BR | approaching the 300 mm Level 2 step")
        self.face(math.pi / 2)
        self.move(-2.28, 0.0, speed=0.24)
        self.face(0.0)
        # Clear the 300 mm face with the gripper before driving up to it.
        self.lift(0.30)
        self.wait_for(lambda: self.step_distance() is not None, "Level 2 face in the LiDAR")
        start_altitude = self.altitude
        edge = -1.5
        self.x = edge - self.step_distance()
        self.move(edge - 0.38, 0.0, speed=0.12)
        self.face(0.0)

        # At least two supporting axles straddle the centre of mass. Each
        # next axle is raised before entering the vertical face of the step.
        self.set_axles([-0.024, 0.0, 0.0, -0.024])
        # Keep 50 mm of wheel clearance above the step while each axle is
        # airborne. This leaves room for chassis pitch as the load shifts.
        extensions = [0.35] * len(AXLES)
        self.set_axles(extensions)
        for index, (axle, offset) in enumerate(AXLES):
            self.get_logger().info(f"BR | lifting the {axle} axle over the step")
            extensions[index] = -0.020
            self.set_axles(extensions)
            self.move(edge + 0.078 - offset, 0.0, speed=0.075)
            extensions[index] = 0.05
            self.set_axles(extensions)
        self.set_axles([0.0] * len(AXLES))
        self.wait_for(lambda: abs(self.altitude - start_altitude - 0.30) < 0.035,
                      "a 300 mm rise after retracting the axles", wall_timeout=5)
        self.get_logger().info("BR | all axles are on Level 2")

    def flip_cap(self):
        # Move inboard before turning so all wheels remain on the platform.
        self.move(-0.98, 0.0, speed=0.10)
        self.face(math.pi / 2)
        item = OPPONENT_TOWER[-1][0]
        self.get_logger().info(f"BR | detecting the blue-up cap {item} on Level 2")
        self.grasp(item, 0.65, SKY_GRIP, math.pi / 2)
        self.lift(0.92)
        self.wrist(math.pi)
        self.lift(0.666)
        self.fingers(OPEN)
        self.move(self.x, 0.38, speed=0.12, reverse=True)
        self.get_logger().info("BR | returned the flipped cap to the same Level 2 tower")

    def run(self):
        self.wait_for(
            lambda: self.imu_offset is not None and self.last_odom is not None
            and self.joints and self.scan is not None and self.camera_received and self.altitude is not None,
            "Builder sensors and controllers",
        )
        self.settle(0.5)
        if self.exercise != "l2":
            self.build_l1()
        if self.exercise != "l1":
            self.climb()
            self.flip_cap()
        rclpy.spin(self)


def main():
    rclpy.init()
    node = TowerBuilder()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as error:
        node.get_logger().error(f"BR | {error}; estimated pose ({node.x:.3f}, {node.y:.3f})")
        raise
    finally:
        if rclpy.ok():
            node.drive()
            node.publish_drive()
        node.destroy_node()
        rclpy.try_shutdown()
