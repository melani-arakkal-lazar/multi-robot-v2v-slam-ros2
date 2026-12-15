import math

from multi_robot_v2v.convoy import (Pose2D, convoy_order, follow_cmd, safety_filter,
                                    status_text, target_of, wander_cmd)

ROBOTS = ["robot1", "robot2", "robot3"]


def test_chain_order_and_leader_switch():
    assert target_of("robot1", ROBOTS, "robot1") is None
    assert target_of("robot2", ROBOTS, "robot1") == "robot1"
    assert target_of("robot3", ROBOTS, "robot1") == "robot2"
    assert convoy_order(ROBOTS, "robot3") == ["robot3", "robot1", "robot2"]
    assert target_of("robot1", ROBOTS, "robot3") == "robot3"
    assert target_of("robot3", ROBOTS, "robot3") is None


def test_follower_drives_forward_when_far_and_stops_at_gap():
    me = Pose2D(0, 0, 0)
    lin, ang = follow_cmd(me, Pose2D(2.0, 0, 0))
    assert lin > 0 and abs(ang) < 1e-9
    lin, _ = follow_cmd(me, Pose2D(0.5, 0, 0), follow_dist=0.6)
    assert lin == 0.0


def test_follower_turns_towards_target():
    _, ang = follow_cmd(Pose2D(0, 0, 0), Pose2D(0, 2.0, 0))
    assert ang > 0  # target on the left


def test_safety_stop_and_avoid():
    assert safety_filter(0.2, 0.0, front=0.3, left=2.0, right=0.5) == (0.0, 0.8)
    lin, ang = safety_filter(0.2, 0.0, front=0.45, left=0.5, right=2.0)
    assert lin <= 0.08 and ang < 0  # pillar ahead, right side freer
    # robot ahead at the laser distance is not avoided, only followed
    assert safety_filter(0.1, 0.2, front=0.45, left=2, right=2, ahead_dist=0.5) == (0.1, 0.2)


def test_wander_turns_near_wall():
    assert wander_cmd(2.0, 1.0, 1.0)[0] > 0
    assert wander_cmd(0.3, 2.0, 0.5) == (0.0, 0.9)


def test_status_text():
    s = status_text("robot3", "FOLLOWER", "robot2", {"robot1": 1.214, "robot2": 0.62})
    assert s == "robot3 [FOLLOWER] following robot2 · sees robot1 at 1.21 m, robot2 at 0.62 m"


def test_convoy_converges_in_simulation():
    """Kinematic simulation: two followers settle about 0.6 m behind the robot ahead."""
    poses = {"robot1": Pose2D(0, 0.55, 0), "robot2": Pose2D(-1.5, 0.55, 0), "robot3": Pose2D(-3.0, 0.55, 0)}
    dt = 0.1
    for _ in range(300):
        for me in ROBOTS:
            p = poses[me]
            t = target_of(me, ROBOTS, "robot1")
            lin, ang = (0.1, 0.0) if t is None else follow_cmd(p, poses[t])
            p.yaw += ang * dt
            p.x += lin * math.cos(p.yaw) * dt
            p.y += lin * math.sin(p.yaw) * dt
    for me, ahead in (("robot2", "robot1"), ("robot3", "robot2")):
        gap = math.hypot(poses[ahead].x - poses[me].x, poses[ahead].y - poses[me].y)
        assert 0.6 <= gap < 0.8
