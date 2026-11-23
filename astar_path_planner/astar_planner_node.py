"""ROS 2 node for visualizing 2D A* path planning in RViz2 via MarkerArray."""

import os
from typing import List, Tuple

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from astar_path_planner.astar_solver import AStarPlanner, Coord, load_map_from_csv


class AStarPlannerNode(Node):
    """Publishes step-by-step A* search progress and final path as MarkerArray."""

    def __init__(self) -> None:
        super().__init__("astar_planner_node")

        self.declare_parameter("file_name", "map_simple.csv")
        self.declare_parameter("heuristic_weight", 1.0)
        self.declare_parameter("allow_diagonal", True)
        self.declare_parameter("step_rate_hz", 15.0)
        self.declare_parameter("loop_delay_sec", 3.0)

        file_param = str(self.get_parameter("file_name").value)
        self.heuristic_weight = float(self.get_parameter("heuristic_weight").value)
        self.allow_diagonal = bool(self.get_parameter("allow_diagonal").value)
        step_rate_hz = max(1.0, float(self.get_parameter("step_rate_hz").value))
        self.loop_delay_sec = max(0.0, float(self.get_parameter("loop_delay_sec").value))

        self.map_path = self._resolve_map_path(file_param)
        self._init_planner()

        self.marker_pub = self.create_publisher(
            MarkerArray, "/marker_array_topic", 10
        )
        self.pause_ticks_remaining = 0
        self.pause_ticks_total = int(self.loop_delay_sec * step_rate_hz)

        self.timer = self.create_timer(1.0 / step_rate_hz, self._timer_callback)
        self.get_logger().info(
            f"Started A* planner node with map: {self.map_path} "
            f"(weight={self.heuristic_weight}, diagonal={self.allow_diagonal})"
        )

    def _resolve_map_path(self, file_param: str) -> str:
        """Resolve map file path from either absolute path or package csv directory."""
        if os.path.isabs(file_param) and os.path.isfile(file_param):
            return file_param
        share_dir = get_package_share_directory("astar_path_planner")
        candidate = os.path.join(share_dir, "csv", os.path.basename(file_param))
        if os.path.isfile(candidate):
            return candidate
        return file_param

    def _init_planner(self) -> None:
        """Load map CSV and initialize the AStarPlanner instance."""
        width, height, start, goal, obstacles = load_map_from_csv(self.map_path)
        self.planner = AStarPlanner(
            width=width,
            height=height,
            start=start,
            goal=goal,
            obstacles=obstacles,
            heuristic_weight=self.heuristic_weight,
            allow_diagonal=self.allow_diagonal,
        )

    @staticmethod
    def _make_color(r: float, g: float, b: float, a: float = 1.0) -> ColorRGBA:
        return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))

    @staticmethod
    def _make_points(coords: List[Coord], z: float = 0.0) -> List[Point]:
        return [Point(x=float(x), y=float(y), z=float(z)) for x, y in coords]

    def _timer_callback(self) -> None:
        """Advance A* search by one step or loop after finishing."""
        if not self.planner.finished:
            self.planner.step()
            if self.planner.finished:
                self.pause_ticks_remaining = self.pause_ticks_total
                self.get_logger().info(
                    f"Search finished -> Found: {self.planner.path_found}, "
                    f"Cost: {self.planner.total_cost:.2f}, "
                    f"Visited: {len(self.planner.closed_set)}"
                )
        elif self.loop_delay_sec > 0.0:
            if self.pause_ticks_remaining > 0:
                self.pause_ticks_remaining -= 1
            else:
                self.planner.reset()

        self._publish_markers()

    def _publish_markers(self) -> None:
        """Build and publish the full MarkerArray for RViz2 visualization."""
        now = self.get_clock().now().to_msg()
        marker_array = MarkerArray()

        clear_marker = Marker()
        clear_marker.header.frame_id = "map"
        clear_marker.header.stamp = now
        clear_marker.action = Marker.DELETEALL
        marker_array.markers.append(clear_marker)

        # 1. Obstacles (red 3D blocks)
        if self.planner.obstacles:
            obs_m = Marker()
            obs_m.header.frame_id = "map"
            obs_m.header.stamp = now
            obs_m.ns = "obstacles"
            obs_m.id = 1
            obs_m.type = Marker.CUBE_LIST
            obs_m.action = Marker.ADD
            obs_m.scale.x = 0.9
            obs_m.scale.y = 0.9
            obs_m.scale.z = 0.6
            obs_m.color = self._make_color(0.9, 0.2, 0.2, 0.95)
            obs_m.points = self._make_points(sorted(self.planner.obstacles), z=0.3)
            marker_array.markers.append(obs_m)

        # 2. Visited nodes (light blue tiles)
        if self.planner.closed_set:
            closed_m = Marker()
            closed_m.header.frame_id = "map"
            closed_m.header.stamp = now
            closed_m.ns = "visited"
            closed_m.id = 2
            closed_m.type = Marker.CUBE_LIST
            closed_m.action = Marker.ADD
            closed_m.scale.x = 0.85
            closed_m.scale.y = 0.85
            closed_m.scale.z = 0.05
            closed_m.color = self._make_color(0.25, 0.55, 0.95, 0.55)
            closed_m.points = self._make_points(sorted(self.planner.closed_set), z=0.025)
            marker_array.markers.append(closed_m)

        # 3. Open frontier nodes (cyan tiles)
        if self.planner.open_set:
            open_m = Marker()
            open_m.header.frame_id = "map"
            open_m.header.stamp = now
            open_m.ns = "frontier"
            open_m.id = 3
            open_m.type = Marker.CUBE_LIST
            open_m.action = Marker.ADD
            open_m.scale.x = 0.75
            open_m.scale.y = 0.75
            open_m.scale.z = 0.08
            open_m.color = self._make_color(0.1, 0.9, 0.9, 0.7)
            open_m.points = self._make_points(sorted(self.planner.open_set), z=0.04)
            marker_array.markers.append(open_m)

        # 4. Start (green) and Goal (orange) markers
        for idx, (coord, color, ns) in enumerate(
            [
                (self.planner.start, self._make_color(0.1, 0.9, 0.2, 1.0), "start"),
                (self.planner.goal, self._make_color(1.0, 0.55, 0.0, 1.0), "goal"),
            ],
            start=4,
        ):
            ep_m = Marker()
            ep_m.header.frame_id = "map"
            ep_m.header.stamp = now
            ep_m.ns = ns
            ep_m.id = idx
            ep_m.type = Marker.CYLINDER
            ep_m.action = Marker.ADD
            ep_m.pose.position.x = float(coord[0])
            ep_m.pose.position.y = float(coord[1])
            ep_m.pose.position.z = 0.25
            ep_m.scale.x = 0.85
            ep_m.scale.y = 0.85
            ep_m.scale.z = 0.5
            ep_m.color = color
            marker_array.markers.append(ep_m)

        # 5. Current / Final path (thick bright yellow-green line)
        if len(self.planner.current_path) >= 2:
            path_m = Marker()
            path_m.header.frame_id = "map"
            path_m.header.stamp = now
            path_m.ns = "path"
            path_m.id = 6
            path_m.type = Marker.LINE_STRIP
            path_m.action = Marker.ADD
            path_m.scale.x = 0.25
            path_m.color = (
                self._make_color(0.2, 1.0, 0.3, 1.0)
                if self.planner.path_found
                else self._make_color(1.0, 0.9, 0.1, 0.95)
            )
            path_m.points = self._make_points(self.planner.current_path, z=0.2)
            marker_array.markers.append(path_m)

        # 6. Status text overlay
        status_str = (
            "PATH FOUND"
            if self.planner.path_found
            else ("NO PATH" if self.planner.finished else "SEARCHING...")
        )
        text_m = Marker()
        text_m.header.frame_id = "map"
        text_m.header.stamp = now
        text_m.ns = "status"
        text_m.id = 7
        text_m.type = Marker.TEXT_VIEW_FACING
        text_m.action = Marker.ADD
        text_m.pose.position.x = float(self.planner.width) / 2.0
        text_m.pose.position.y = -1.5
        text_m.pose.position.z = 0.5
        text_m.scale.z = 0.9
        text_m.color = self._make_color(0.2, 1.0, 0.4, 1.0)
        text_m.text = (
            f"{status_str} | Cost: {self.planner.total_cost:.2f} | "
            f"Visited: {len(self.planner.closed_set)}"
        )
        marker_array.markers.append(text_m)

        self.marker_pub.publish(marker_array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AStarPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
