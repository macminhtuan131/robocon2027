"""Drive one red-team practice transfer using each robot's onboard feedback."""

import math
from statistics import median
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Float64MultiArray

TR_START = (-3.76, 4.0, 0.0, math.pi / 2)
BR_START = (-2.43, -1.30, 0.60, math.pi)
OPEN = -0.08
GRIP = -0.031


def angle_error(target, current):
    return math.remainder(target - current, math.tau)


def yaw_of(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def clamp(value, limit):
    return max(-limit, min(limit, value))


class TransferRobot(Node):
    """A role-specific controller with no subscriptions to the other robot."""

    def __init__(self, name="transfer_robot", *, start=None, default_role="transporter", namespace=None):
        super().__init__(name)
        self.declare_parameter("role", default_role)
        self.role = self.get_parameter("role").value
        self.ns = namespace or ("robot1" if self.role == "transporter" else "robot2")
        self.x, self.y, _, self.start_yaw = start or (TR_START if self.ns == "robot1" else BR_START)
        self.heading = self.start_yaw
        self.imu_offset = None
        self.last_odom = None
        self.joints = {}
        self.scan = None
        topic = f"/{self.ns}"
        self.create_subscription(Imu, f"{topic}/imu", self.read_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, f"{topic}/diff_drive_controller/odom",
                                 self.read_odom, qos_profile_sensor_data)
        self.create_subscription(JointState, f"{topic}/joint_states", self.read_joints,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, f"{topic}/scan", self.read_scan, qos_profile_sensor_data)
        self.drive_pub = self.create_publisher(
            TwistStamped, f"{topic}/diff_drive_controller/cmd_vel", 10
        )
        self.velocity_command = (0.0, 0.0)
        self.create_timer(0.1, self.publish_drive)
        self.lift_pub = self.create_publisher(
            Float64MultiArray, f"{topic}/lift_position_controller/commands", 10
        )
        self.finger_pub = self.create_publisher(
            Float64MultiArray, f"{topic}/gripper_position_controller/commands", 10
        )

    def read_imu(self, msg):
        measured = yaw_of(msg.orientation)
        if self.imu_offset is None:
            self.imu_offset = self.start_yaw - measured
        self.heading = angle_error(measured + self.imu_offset, 0.0)

    def read_odom(self, msg):
        p = msg.pose.pose.position
        old = self.last_odom
        self.last_odom = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        if old is not None and self.imu_offset is not None:
            distance = (p.x - old[0]) * math.cos(old[2]) + (p.y - old[1]) * math.sin(old[2])
            self.x += distance * math.cos(self.heading)
            self.y += distance * math.sin(self.heading)

    def read_joints(self, msg):
        self.joints = dict(zip(msg.name, msg.position))

    def read_scan(self, msg):
        self.scan = msg

    def seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def step(self):
        rclpy.spin_once(self, timeout_sec=0.02)
        if not rclpy.ok():
            raise ExternalShutdownException()

    def drive(self, speed=0.0, angular=0.0):
        self.velocity_command = (speed, angular)

    def publish_drive(self):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.twist.linear.x, command.twist.angular.z = self.velocity_command
        self.drive_pub.publish(command)

    def settle(self, duration=0.2):
        start = self.seconds()
        wall_limit = time.monotonic() + max(5, 4 * duration)
        self.drive()
        while self.seconds() - start < duration:
            self.step()
            if time.monotonic() > wall_limit:
                raise RuntimeError("Gazebo clock stopped while waiting")

    def wait_for(self, condition, description, wall_timeout=25):
        limit = time.monotonic() + wall_timeout
        while not condition():
            self.step()
            if time.monotonic() > limit:
                raise RuntimeError(f"Timed out waiting for {description}")

    def actuator(self, publisher, suffixes, target, *, tolerance=0.012):
        self.command_positions(publisher, suffixes, [target] * len(suffixes), tolerance)

    def command_positions(self, publisher, suffixes, targets, tolerance):
        command = Float64MultiArray(data=targets)
        next_publish = -math.inf

        def reached():
            nonlocal next_publish
            now = self.seconds()
            if now >= next_publish:
                publisher.publish(command)
                next_publish = now + 0.2
            return all(abs(self.joints.get(f"{self.ns}/{name}", math.inf) - goal) <= tolerance
                       for name, goal in zip(suffixes, targets))

        self.wait_for(reached, f"{tuple(suffixes)} at {targets}")
        self.settle(0.35)

    def lift(self, height):
        self.actuator(self.lift_pub, ("lift_joint",), height)

    def fingers(self, position):
        self.actuator(self.finger_pub, ("left_finger_joint", "right_finger_joint"), position)

    def face(self, target):
        def aligned():
            error = angle_error(target, self.heading)
            self.drive(angular=clamp(2.6 * error, 0.65))
            return abs(error) < 0.012
        self.wait_for(aligned, f"heading {target:.2f} rad")
        self.settle()

    def move(self, goal_x, goal_y, *, speed=0.22, reverse=False):
        def reached():
            dx, dy = goal_x - self.x, goal_y - self.y
            remaining = math.hypot(dx, dy)
            if remaining < 0.014:
                return True
            error = angle_error(math.atan2(dy, dx) + (math.pi if reverse else 0), self.heading)
            linear = min(speed, max(0.045, remaining * 1.25)) if abs(error) < 0.45 else 0.0
            self.drive(-linear if reverse else linear, clamp(2.2 * error, 0.65))
            return False
        self.wait_for(reached, f"waypoint ({goal_x:.2f}, {goal_y:.2f})", wall_timeout=85)
        self.settle()

    def carry_to_transfer(self):
        self.get_logger().info("TR | collecting the top Earth Block from red storage")
        self.fingers(OPEN)
        self.lift(0.375)
        self.move(-3.76, 4.29, speed=0.12)
        self.fingers(GRIP)
        self.lift(0.63)
        self.get_logger().info("TR | carrying Earth Block toward the red ramp")
        self.move(-3.76, 3.77, speed=0.16, reverse=True)
        self.face(0)
        self.move(-3.50, 3.77, speed=0.16)
        self.face(-math.pi / 2)
        self.move(-3.50, -1.06, speed=0.23)
        self.face(-math.pi / 2)
        self.get_logger().info("TR | lowering and releasing onto the Transfer Area")
        self.lift(0.035)
        self.fingers(OPEN)
        self.move(-3.50, -0.35, speed=0.13, reverse=True)
        self.get_logger().info("TR | clear of the handover")

    def transfer_face(self):
        """Fit the near face of a 350 mm box in the transfer approach window."""
        scan = self.scan
        points = []
        for index, distance in enumerate(scan.ranges):
            angle = scan.angle_min + index * scan.angle_increment
            if abs(angle) < 0.28 and math.isfinite(distance):
                x, y = distance * math.cos(angle), distance * math.sin(angle)
                if 0.70 < x < 1.07 and abs(y) < 0.26:
                    points.append((x, y))
        center_hits = [x for x, y in points if abs(y) < 0.06]
        if not center_hits:
            return None
        front = median(center_hits)
        side_hits = [y for x, y in points if abs(x - front) < 0.03]
        if not side_hits or max(side_hits) - min(side_hits) < 0.26:
            return None
        return front + 0.175, (min(side_hits) + max(side_hits)) / 2

    def collect_from_transfer(self):
        self.get_logger().info("BR | watching the Transfer Area with onboard LiDAR")
        self.fingers(OPEN)
        self.lift(0.024)
        candidate = None
        first_seen = 0.0

        def block_is_stable():
            nonlocal candidate, first_seen
            hit = self.transfer_face()
            if hit is None or candidate is None or math.dist(hit, candidate) > 0.035:
                candidate = hit
                first_seen = self.seconds()
            return candidate is not None and self.seconds() - first_seen > 2.7

        self.wait_for(block_is_stable, "a stable Earth Block in the BR scan", wall_timeout=160)
        depth, lateral = candidate
        self.get_logger().info(f"BR | detected an Earth Block {depth:.2f} m ahead")
        target_x = self.x + (depth - 0.52) * math.cos(self.heading) - lateral * math.sin(self.heading)
        target_y = self.y + (depth - 0.52) * math.sin(self.heading) + lateral * math.cos(self.heading)
        self.move(target_x, target_y, speed=0.12)
        self.face(math.pi)
        self.fingers(GRIP)
        self.lift(0.32)
        # First withdraw straight along the gripper axis to keep the cube clear of the area edge.
        self.move(BR_START[0], target_y, speed=0.13, reverse=True)
        self.get_logger().info("BR | lifted the Earth Block and backed onto Level 1")

    def run(self):
        self.wait_for(lambda: self.imu_offset is not None and self.last_odom is not None
                      and self.joints and self.scan is not None, "onboard sensors")
        self.settle(0.5)
        if self.role == "transporter":
            self.carry_to_transfer()
        else:
            self.collect_from_transfer()
        rclpy.spin(self)


def main():
    rclpy.init()
    node = TransferRobot()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        node.get_logger().error(f"{node.role} | {exc}; estimated pose ({node.x:.3f}, {node.y:.3f})")
    finally:
        if rclpy.ok():
            node.drive()
            node.publish_drive()
        node.destroy_node()
        rclpy.try_shutdown()
