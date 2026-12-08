from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="prehend_ros2",
                executable="scara_node",
                name="prehend_scara",
                output="screen",
                parameters=[{"t1": 0.2, "t2": 0.5, "z": 0.1, "t4": 0.0}],
            ),
            Node(
                package="prehend_ros2",
                executable="cell_node",
                name="prehend_cell",
                output="screen",
            ),
        ]
    )
