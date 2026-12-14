"""Onboard control for the red team's direct Mustika handover and enshrinement."""

import math
from statistics import median

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import LogicalCameraImage
from std_msgs.msg import Float64MultiArray

from .mustika_layout import BR_START, TOWERS, TR_START
from .tower_demo import TowerBuilder
from .transfer_demo import OPEN, TransferRobot

FINGERS = ("left_finger_joint", "right_finger_joint")
CAMERA_HEIGHT = 0.29
FINGER_HEIGHT = 0.15
BR_GRIP_OFFSET = 0.105


class MustikaTransporter(TransferRobot):
    def __init__(self):
        super().__init__("mustika_transporter", start=TR_START)
        self.objects = {}
        self.vertical = (0.0, 0.0, 1.0)
        self.create_subscription(LogicalCameraImage, "/robot1/builder_camera",
                                 self.read_camera, qos_profile_sensor_data)

    def read_camera(self, frame):
        self.objects = {item.name: item.pose for item in frame.model}

    def read_imu(self, msg):
        super().read_imu(msg)
        x, y, z, w = msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w
        self.vertical = (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x*x + y*y))

    @property
    def ball(self):
        pose = self.objects.get("mustika")
        return pose.position if pose is not None else None

    def ball_height(self):
        ball = self.ball
        return sum(axis * coordinate for axis, coordinate in
                   zip(self.vertical, (ball.x, ball.y, ball.z)))

    def builder_in_reach(self):
        builder = self.objects.get("robot2")
        if builder is None or self.ball is None:
            return False
        p = builder.position
        return math.hypot(p.x - self.ball.x, p.y - self.ball.y) < 0.735

    def sees_complete_towers(self):
        cos_yaw, sin_yaw = math.cos(self.heading), math.sin(self.heading)
        for _, _, blocks in TOWERS:
            base = self.objects.get(blocks[0][0])
            if base is None:
                return False
            for name, x, y, z, cap_pitch in blocks:
                pose = self.objects.get(name)
                if pose is None:
                    return False
                p, q = pose.position, pose.orientation
                observed_x = self.x + cos_yaw * p.x - sin_yaw * p.y
                observed_y = self.y + sin_yaw * p.x + cos_yaw * p.y
                if math.hypot(observed_x - x, observed_y - y) > 0.22:
                    return False
                if (math.hypot(p.x - base.position.x, p.y - base.position.y) > 0.04
                        or abs(CAMERA_HEIGHT + p.z - z) > 0.025):
                    return False
                if cap_pitch and 2 * (q.w * q.y - q.x * q.z) < 0.97:
                    return False
        return True

    def run(self):
        self.wait_for(lambda: self.imu_offset is not None and self.last_odom is not None
                      and self.joints and self.ball is not None, "TR onboard sensors and ground Mustika")
        self.face(-math.pi / 2)
        self.wait_for(self.sees_complete_towers, "two complete towers in the TR camera")
        self.settle(0.4)
        self.face(0)
        self.get_logger().info("TR | retrieving the Mustika from the ground pillar")
        self.fingers(OPEN)
        self.lift(0.432)
        # Use the surveyed ground pillar to correct translation during the
        # initial skid-steer turns before entering gripping range.
        self.wait_for(lambda: self.ball is not None, "Mustika on the ground pillar")
        self.x = -self.ball.x
        self.y = 4.25 - self.ball.y
        self.move(-0.54, 4.25, speed=0.10)
        self.face(0)
        self.actuator(self.finger_pub, FINGERS, 0.049, tolerance=0.024)
        self.lift(0.63)
        self.wait_for(lambda: self.ball is not None and self.ball.z > 0.37,
                      "the Mustika to lift off the ground pillar", wall_timeout=5)

        self.move(-3.12, 4.25, speed=0.24, reverse=True)
        self.face(-math.pi / 2)
        self.move(-3.12, 3.61, speed=0.16)
        self.face(math.pi)
        self.move(-3.50, 3.61, speed=0.15)
        self.face(-math.pi / 2)
        self.move(-3.50, -1.06, speed=0.23)
        self.face(-math.pi / 2)

        self.lift(0.285)
        self.wait_for(lambda: self.ball is not None, "Mustika in the transporter camera")
        resting_height = self.ball_height()
        self.get_logger().info("TR | holding the Mustika for direct handover")

        self.wait_for(self.builder_in_reach, "BR approaching the Mustika", wall_timeout=45)
        # Leave a small preload so BR can raise the sphere without fighting
        # the carrying grip. The lift can stall while both grippers bear load.
        relaxed = [self.joints[f"robot1/{finger}"] + 0.003 for finger in FINGERS]
        self.command_positions(self.finger_pub, FINGERS, relaxed, tolerance=0.005)
        lifted_since = None

        def supported():
            nonlocal lifted_since
            if not self.builder_in_reach() or self.ball_height() <= resting_height + 0.002:
                lifted_since = None
                return False
            now = self.seconds()
            if lifted_since is None:
                lifted_since = now
            return now - lifted_since >= 0.3

        self.wait_for(supported,
                      "physical support from BR", wall_timeout=45)
        self.fingers(OPEN)
        self.get_logger().info("TR | released the Mustika into BR's support")
        self.move(-3.50, -0.32, speed=0.13, reverse=True)
        rclpy.spin(self)


class MustikaBuilder(TowerBuilder):
    def __init__(self):
        super().__init__("mustika_builder", start=BR_START)

    def receive(self):
        self.get_logger().info("BR | watching the Transfer Area with the onboard camera")
        self.fingers(OPEN)
        stable_pose = None
        seen = 0.0

        def ball_ready():
            nonlocal stable_pose, seen
            pose = self.objects.get("mustika")
            point = pose.position if pose is not None else None
            if point is None or not (0.77 < point.x < 1.38 and abs(point.y) < 0.35
                                     and 0.03 < point.z < 0.26):
                stable_pose = None
                return False
            target = (point.x, point.y, point.z)
            if stable_pose is None or math.dist(stable_pose, target) > 0.018:
                stable_pose, seen = target, self.seconds()
            return self.seconds() - seen >= 1.5

        self.wait_for(ball_ready, "a stable Mustika held at handover height", wall_timeout=240)
        self.get_logger().info("BR | receiving the Mustika from below")
        hold_height = stable_pose[2] + CAMERA_HEIGHT - FINGER_HEIGHT - BR_GRIP_OFFSET
        self.lift(hold_height)
        self.approach_block("mustika", math.pi, reference=None, grip_center=0.62)
        point = self.objects["mustika"].position
        hold_height = point.z + CAMERA_HEIGHT - FINGER_HEIGHT - BR_GRIP_OFFSET
        self.lift(hold_height)
        self.actuator(self.finger_pub, FINGERS, 0.079, tolerance=0.024)
        receiving_height = hold_height + 0.047
        # Apply lift while TR still holds the sphere. The lift reaches its
        # commanded height once TR has released, so confirm travel afterward.
        self.lift_pub.publish(Float64MultiArray(data=[receiving_height]))

        def transporter_clear():
            ball = self.objects.get("mustika")
            transporter = self.objects.get("robot1")
            if ball is None or transporter is None:
                return False
            return math.hypot(ball.position.x - transporter.position.x,
                              ball.position.y - transporter.position.y) > 0.74

        self.wait_for(transporter_clear, "TR to withdraw after releasing the supported Mustika",
                      wall_timeout=55)
        self.lift(receiving_height)
        dx, dy = self.camera_offset(-0.68, 0.0)
        self.move(self.x + dx, self.y + dy, speed=0.13, reverse=True)
        self.wait_for(lambda: "mustika" in self.objects
                      and 0.38 < self.objects["mustika"].position.x < 0.72,
                      "the Mustika retained during withdrawal", wall_timeout=4)
        self.get_logger().info("BR | carrying the Mustika independently on Level 1")

    def pillar_center(self):
        """Estimate the center of the 270 mm pillar from its LiDAR face."""
        points = []
        for index, distance in enumerate(self.scan.ranges):
            angle = self.scan.angle_min + index * self.scan.angle_increment
            if math.isfinite(distance) and abs(angle) < 0.43:
                x, y = distance * math.cos(angle), distance * math.sin(angle)
                if 0.65 < x < 1.33 and abs(y) < 0.42:
                    points.append((x, y))
        if len(points) < 8:
            return None
        lateral = (max(y for _, y in points) + min(y for _, y in points)) / 2
        near = [x for x, y in points if abs(y - lateral) < 0.035]
        return (median(near) + 0.133, lateral) if near else None

    def enshrine(self):
        self.lift(0.74)
        self.face(0.0)
        self.wait_for(lambda: self.pillar_center() is not None and "mustika" in self.objects,
                      "Central Pillar and carried Mustika in BR sensors")
        depth, lateral = self.pillar_center()
        ball = self.objects["mustika"].position
        dx, dy = self.camera_offset(depth - ball.x, lateral - ball.y)
        self.move(self.x + dx, self.y + dy, speed=0.10)
        self.face(0.0)
        self.lift(0.69)
        self.fingers(OPEN)
        dx, dy = self.camera_offset(-0.56, 0.0)
        self.move(self.x + dx, self.y + dy, speed=0.10, reverse=True)
        self.get_logger().info("BR | released the Mustika into the Central Pillar")

    def run(self):
        self.wait_for(lambda: self.imu_offset is not None and self.last_odom is not None
                      and self.joints and self.scan is not None and self.camera_received
                      and self.altitude is not None, "BR onboard sensors")
        self.receive()
        self.climb()
        self.enshrine()
        rclpy.spin(self)


def run_robot(robot_type):
    rclpy.init()
    node = robot_type()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as error:
        node.get_logger().error(f"{error}; estimated pose ({node.x:.3f}, {node.y:.3f})")
        raise
    finally:
        if rclpy.ok():
            node.drive()
            node.publish_drive()
        node.destroy_node()
        rclpy.try_shutdown()


def transporter_main():
    run_robot(MustikaTransporter)


def builder_main():
    run_robot(MustikaBuilder)
