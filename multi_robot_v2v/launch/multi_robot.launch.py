"""Three TurtleBot3 Burgers in one Gazebo Harmonic world (ROS 2 Jazzy).

Per robot (namespace robotN):
  robot_state_publisher with frame prefix robotN/
  spawn in Gazebo, ros_gz_bridge for cmd_vel, odom, scan, tf and ground-truth pose
  slam_toolbox writing /robotN/map in frame robotN/map
  static transform world -> robotN/map at the spawn position, so all maps line up
  v2v_agent
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

ROBOTS = [("robot1", 0.0, 0.55), ("robot2", -0.7, 0.55), ("robot3", -1.4, 0.55)]


def robot_nodes(name, x, y, urdf, sdf, slam_cfg):
    names = [r[0] for r in ROBOTS]
    bridge_args = [
        f"/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        f"/{name}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        f"/{name}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
        f"/{name}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        f"/{name}/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        f"/{name}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
    ]
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=name,
             parameters=[{"robot_description": urdf, "frame_prefix": f"{name}/", "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-name", name, "-file", sdf, "-x", str(x), "-y", str(y), "-z", "0.01",
                        "-robot_namespace", name]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=bridge_args,
             remappings=[(f"/{name}/tf", "/tf")], parameters=[{"use_sim_time": True}]),
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", namespace=name,
             parameters=[slam_cfg, {"use_sim_time": True, "odom_frame": f"{name}/odom",
                                    "base_frame": f"{name}/base_footprint", "map_frame": f"{name}/map",
                                    "scan_topic": f"/{name}/scan"}],
             remappings=[("/map", f"/{name}/map"), ("/map_metadata", f"/{name}/map_metadata")]),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--x", str(x), "--y", str(y), "--frame-id", "world", "--child-frame-id", f"{name}/map"]),
        Node(package="multi_robot_v2v", executable="v2v_agent", namespace=name, output="screen",
             parameters=[{"robot_name": name, "robots": names, "leader": "robot1", "use_sim_time": True}]),
    ]


def generate_launch_description():
    tb3 = get_package_share_directory("turtlebot3_gazebo")
    ros_gz = get_package_share_directory("ros_gz_sim")
    pkg = get_package_share_directory("multi_robot_v2v")
    world = os.path.join(tb3, "worlds", "turtlebot3_world.world")
    sdf = os.path.join(tb3, "models", "turtlebot3_burger", "model.sdf")
    urdf_path = os.path.join(get_package_share_directory("turtlebot3_description"), "urdf", "turtlebot3_burger.urdf")
    with open(urdf_path) as f:
        urdf = f.read()
    slam_cfg = os.path.join(pkg, "config", "slam.yaml")

    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-r {world}"}.items())]
    for name, x, y in ROBOTS:
        actions += robot_nodes(name, x, y, urdf, sdf, slam_cfg)
    return LaunchDescription(actions)
