<p align="center"><img src="assets/banner.svg" alt="Multi-robot convoy" width="100%"></p>

> Three TurtleBot3 robots in one Gazebo world that each build their own SLAM map, share their positions over ROS 2 topics (vehicle-to-vehicle communication) and drive as a leader-follower convoy with leader switching.

## 🚦 Mission
- Launch 3 robots together in one Gazebo world (namespaces `robot1`, `robot2`, `robot3`)
- Run SLAM on every robot so each one builds a map and knows its position
- Share `/odom` and `/pose` (V2V) and subscribe to the other robots
- Use the shared data for cooperation: follow, keep distance, avoid collisions, switch leader

## 🛰️ System
| Robot | Role | Start (x, y) |
|---|---|---|
| robot1 | Leader: drives by itself (wander) or by keyboard | (0.0, 0.55) |
| robot2 | Follows robot1, 0.6 m behind | (-0.7, 0.55) |
| robot3 | Follows robot2, 0.6 m behind | (-1.4, 0.55) |

### V2V communication

```mermaid
flowchart LR
    T([keyboard / wander]) -->|/leader/cmd_vel| R1((robot1<br/>LEADER))
    R1 -->|/robot1/pose| R2((robot2))
    R2 -->|/robot2/pose| R3((robot3))
    R1 -.->|/robot1/pose| R3
    V([/v2v/leader]) -.->|switch leader| R1 & R2 & R3
```

| Topic | Type | Content | Published by | Subscribed by |
|---|---|---|---|---|
| `/robotN/odom` | nav_msgs/Odometry | wheel odometry | Gazebo bridge | the other two robots |
| `/robotN/pose` | geometry_msgs/PoseStamped | true position and heading (like GPS) | own v2v_agent | the other two robots |
| `/robotN/v2v_status` | std_msgs/String | what this robot knows about the others | own v2v_agent | monitoring |
| `/v2v/leader` | std_msgs/String | name of the new leader | one command | all agents |
| `/leader/cmd_vel` | geometry_msgs/Twist | keyboard commands for the current leader | teleop | current leader |

Example status: `robot3 [FOLLOWER] following robot2 · sees robot1 at 1.21 m, robot2 at 0.62 m`

### SLAM
One `slam_toolbox` per robot publishes `/robotN/map`. A static transform `world -> robotN/map` at each spawn position hangs all three maps under one shared world frame, so they line up in RViz.

### Cooperation
- **Follow:** each follower steers to the shared `/pose` of the robot ahead and stops 0.6 m behind it.
- **Keep distance, avoid:** anything closer than 0.4 m in front means stop; if the laser sees a pillar, the robot turns to the free side and drives past.
- **Switch leader:** one message on `/v2v/leader` names a new leader and the convoy reorders itself.

## ✅ Results
| Requirement | How | Status |
|---|---|---|
| 2-3 robots in Gazebo | 3 TurtleBot3 Burgers in namespaces robot1-3 | Done |
| SLAM on every robot | one slam_toolbox per robot, maps aligned in world frame | Done |
| Share /odom and /pose | every robot publishes both | Done |
| Subscribe to others | each agent listens to the other two robots | Done |
| Cooperative behaviour | leader-follower convoy with safe distance | Done |
| Leader switching | one command picks the new leader | Done |

### 💡 Lessons learned
- **Namespaces matter:** every topic and TF frame needs a robot prefix. SLAM wrote all maps to one `/map` until it was remapped per robot.
- **Odometry drifts:** on a slow laptop the wheels slipped and odometry drifted. Sharing the true position (like GPS) fixed the convoy.

## 🧰 Stack
ROS 2 Jazzy · Gazebo Harmonic · TurtleBot3 Burger · slam_toolbox · ros_gz_bridge · RViz · Python · Ubuntu 24.04 (WSL)

## 💻 Code
A clean reimplementation (2026) of the project's `v2v_agent` node and launch file, written with AI assistance. It is not the originally submitted code.

```
multi_robot_v2v/multi_robot_v2v/convoy.py      convoy order, follow controller, safety rules (no ROS needed)
multi_robot_v2v/multi_robot_v2v/v2v_agent.py   ROS 2 node running on every robot
multi_robot_v2v/launch/multi_robot.launch.py   Gazebo world, 3 robots, bridges, SLAM, agents
multi_robot_v2v/config/slam.yaml               slam_toolbox settings
multi_robot_v2v/test/test_convoy.py            unit tests incl. a kinematic convoy simulation
```

### Run (ROS 2 Jazzy, Gazebo Harmonic)
```bash
cd ~/ros2_ws/src && git clone https://github.com/melani-arakkal-lazar/multi-robot-v2v-slam-ros2
cd ~/ros2_ws && colcon build --packages-select multi_robot_v2v && source install/setup.bash
ros2 launch multi_robot_v2v multi_robot.launch.py

# watch what each robot knows
ros2 topic echo /robot3/v2v_status
# make robot3 the leader
ros2 topic pub --once /v2v/leader std_msgs/String "data: robot3"
```
Tests (no ROS needed): `cd multi_robot_v2v && python -m pytest test`

## Next steps
Merge the three maps into one, add formations, and test on real TurtleBot3 robots.

*M.Sc. Intelligent Robotics, Deggendorf Institute of Technology (Campus Cham), 2026*
