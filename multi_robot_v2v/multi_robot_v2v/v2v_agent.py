"""V2V agent: one instance runs on every robot.

Publishes   /<me>/pose        geometry_msgs/PoseStamped  (true pose from the simulator, like GPS)
            /<me>/v2v_status  std_msgs/String            (what this robot knows about the others)
            /<me>/cmd_vel     geometry_msgs/Twist
Subscribes  /<other>/odom and /<other>/pose for every other robot (V2V)
            /<me>/scan, /<me>/ground_truth (Odometry bridged from Gazebo), /v2v/leader,
            /leader/cmd_vel (keyboard teleop goes to whoever is the leader)
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .convoy import (Pose2D, follow_cmd, safety_filter, status_text, target_of,
                     wander_cmd)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def sector_min(scan, center_deg, width_deg=40):
    best = 3.5
    for i, r in enumerate(scan.ranges):
        a = math.degrees(scan.angle_min + i * scan.angle_increment)
        if abs((a - center_deg + 180) % 360 - 180) <= width_deg / 2 and math.isfinite(r) and r > 0.05:
            best = min(best, r)
    return best


class V2VAgent(Node):
    def __init__(self):
        super().__init__("v2v_agent")
        self.me = self.declare_parameter("robot_name", "robot1").value
        self.robots = list(self.declare_parameter("robots", ["robot1", "robot2", "robot3"]).value)
        self.leader = self.declare_parameter("leader", "robot1").value
        self.follow_dist = self.declare_parameter("follow_distance", 0.6).value
        self.leader_mode = self.declare_parameter("leader_mode", "wander").value  # wander | teleop

        self.poses = {}          # robot name -> Pose2D (own pose included)
        self.speeds = {}         # robot name -> linear speed from shared odom
        self.scan = None
        self.teleop = Twist()

        self.pose_pub = self.create_publisher(PoseStamped, f"/{self.me}/pose", 10)
        self.status_pub = self.create_publisher(String, f"/{self.me}/v2v_status", 10)
        self.cmd_pub = self.create_publisher(Twist, f"/{self.me}/cmd_vel", 10)

        self.create_subscription(Odometry, f"/{self.me}/ground_truth", self.on_ground_truth, 10)
        self.create_subscription(LaserScan, f"/{self.me}/scan", lambda m: setattr(self, "scan", m), 10)
        self.create_subscription(String, "/v2v/leader", self.on_leader, 10)
        self.create_subscription(Twist, "/leader/cmd_vel", lambda m: setattr(self, "teleop", m), 10)
        for other in self.robots:
            if other == self.me:
                continue
            self.create_subscription(PoseStamped, f"/{other}/pose",
                                     lambda m, n=other: self.on_pose(n, m), 10)
            self.create_subscription(Odometry, f"/{other}/odom",
                                     lambda m, n=other: self.speeds.__setitem__(n, m.twist.twist.linear.x), 10)

        self.create_timer(0.1, self.step)
        self.create_timer(1.0, self.publish_status)
        self.get_logger().info(f"{self.me} up, leader is {self.leader}")

    def on_ground_truth(self, msg):
        p = msg.pose.pose
        self.poses[self.me] = Pose2D(p.position.x, p.position.y, yaw_of(p.orientation))
        out = PoseStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "world"
        out.pose = p
        self.pose_pub.publish(out)

    def on_pose(self, name, msg):
        p = msg.pose
        self.poses[name] = Pose2D(p.position.x, p.position.y, yaw_of(p.orientation))

    def on_leader(self, msg):
        if msg.data in self.robots and msg.data != self.leader:
            self.leader = msg.data
            self.get_logger().info(f"New leader: {self.leader}")

    def step(self):
        me = self.poses.get(self.me)
        if me is None or self.scan is None:
            return
        front, left, right = (sector_min(self.scan, 0), sector_min(self.scan, 60), sector_min(self.scan, -60))
        target = target_of(self.me, self.robots, self.leader)

        if target is None:  # leader
            if self.leader_mode == "teleop":
                lin, ang = self.teleop.linear.x, self.teleop.angular.z
            else:
                lin, ang = wander_cmd(front, left, right)
            lin, ang = safety_filter(lin, ang, front, left, right)
        elif target in self.poses:
            t = self.poses[target]
            lin, ang = follow_cmd(me, t, self.follow_dist)
            lin, ang = safety_filter(lin, ang, front, left, right,
                                     ahead_dist=math.hypot(t.x - me.x, t.y - me.y))
        else:
            lin, ang = 0.0, 0.0  # no V2V data from the robot ahead yet

        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(lin), float(ang)
        self.cmd_pub.publish(cmd)

    def publish_status(self):
        me = self.poses.get(self.me)
        if me is None:
            return
        dists = {n: math.hypot(p.x - me.x, p.y - me.y) for n, p in self.poses.items() if n != self.me}
        role = "LEADER" if self.me == self.leader else "FOLLOWER"
        self.status_pub.publish(String(data=status_text(self.me, role, target_of(self.me, self.robots, self.leader), dists)))


def main():
    rclpy.init()
    node = V2VAgent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
