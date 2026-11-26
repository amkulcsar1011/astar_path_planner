import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("astar_path_planner")
    rviz_config = os.path.join(pkg_share, "config", "astar.rviz")

    planner_node = Node(
        package="astar_path_planner",
        executable="astar_planner_node",
        name="astar_planner_node",
        output="screen",
        parameters=[
            {
                "file_name": "map_simple.csv",
                "heuristic_weight": 1.0,
                "allow_diagonal": True,
                "step_rate_hz": 12.0,
                "loop_delay_sec": 3.0,
            }
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
    )

    return LaunchDescription([planner_node, rviz_node])
