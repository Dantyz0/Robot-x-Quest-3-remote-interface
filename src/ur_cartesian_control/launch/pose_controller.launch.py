from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("tf_prefix", default_value=""),
            DeclareLaunchArgument(
                "joint_trajectory_action",
                default_value="/joint_trajectory_controller/follow_joint_trajectory",
            ),
            Node(
                package="ur_cartesian_control",
                executable="pose_controller",
                output="screen",
                parameters=[
                    {
                        "tf_prefix": LaunchConfiguration("tf_prefix"),
                        "joint_trajectory_action": LaunchConfiguration("joint_trajectory_action"),
                    }
                ],
            ),
        ]
    )
