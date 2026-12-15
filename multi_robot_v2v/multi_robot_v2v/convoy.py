"""Convoy logic without ROS, so it can be unit tested.

Order:   the leader drives first; every other robot follows the robot directly
         ahead of it in the convoy order (robot2 follows robot1, robot3 follows robot2).
Follow:  steer towards the shared pose of the robot ahead and stop at follow_dist.
Safety:  anything closer than stop_dist in front means stop.
Avoid:   if the laser sees an obstacle that is not the robot ahead, turn to the
         freer side and drive past.
"""
import math
from dataclasses import dataclass


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def convoy_order(robots, leader):
    """Leader first, then the remaining robots in their configured order."""
    return [leader] + [r for r in robots if r != leader]


def target_of(me, robots, leader):
    """Name of the robot that `me` follows, or None if `me` is the leader."""
    order = convoy_order(robots, leader)
    i = order.index(me)
    return None if i == 0 else order[i - 1]


def follow_cmd(me: Pose2D, target: Pose2D, follow_dist=0.6, kp_lin=0.8, kp_ang=2.0,
               max_lin=0.18, max_ang=1.5):
    """Velocity that drives `me` to follow_dist behind `target`."""
    dx, dy = target.x - me.x, target.y - me.y
    dist = math.hypot(dx, dy)
    heading_err = wrap(math.atan2(dy, dx) - me.yaw)
    angular = max(-max_ang, min(max_ang, kp_ang * heading_err))
    gap = dist - follow_dist
    if gap <= 0.0:
        return 0.0, angular * 0.5  # close enough: only keep facing the robot ahead
    linear = min(max_lin, kp_lin * gap) * max(0.0, math.cos(heading_err))  # slow when misaligned
    return linear, angular


def safety_filter(linear, angular, front, left, right, ahead_dist=None,
                  stop_dist=0.4, avoid_dist=0.5, turn=0.8):
    """Apply collision rules to a velocity command.

    front/left/right: closest laser ranges in those sectors.
    ahead_dist: distance to the robot being followed (so it is not treated as an obstacle).
    """
    robot_in_front = ahead_dist is not None and abs(front - ahead_dist) < 0.25
    if front < stop_dist:
        return 0.0, (0.0 if robot_in_front else (turn if left > right else -turn))
    if front < avoid_dist and not robot_in_front:
        return min(linear, 0.08), (turn if left > right else -turn)
    return linear, angular


def wander_cmd(front, left, right, speed=0.15, avoid_dist=0.6, turn=0.9):
    """Simple leader behaviour: drive forward, turn towards the freer side near obstacles."""
    if front < avoid_dist:
        return 0.0, turn if left > right else -turn
    return speed, 0.0


def status_text(me, role, target, distances):
    others = ", ".join(f"{n} at {d:.2f} m" for n, d in sorted(distances.items()))
    follow = f" following {target}" if target else ""
    return f"{me} [{role}]{follow} · sees {others}" if others else f"{me} [{role}]{follow}"
