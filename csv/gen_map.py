#!/usr/bin/env python3
"""Generator script for 2D grid test maps in CSV format."""

import csv
import os


def save_map(filename, width, height, start, goal, obstacles):
    """Save grid bounds, start, goal, and obstacle coordinates to a CSV file."""
    os.makedirs(os.path.dirname(filename), exist_ok=True)
    reserved = {start, goal}
    clean_obstacles = sorted(set(obstacles) - reserved)

    with open(filename, mode="w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["x", "y", "type"])
        writer.writerow([width, height, "bounds"])
        writer.writerow([start[0], start[1], "start"])
        writer.writerow([goal[0], goal[1], "goal"])
        for ox, oy in clean_obstacles:
            writer.writerow([ox, oy, "obstacle"])


def generate_all():
    base_dir = os.path.dirname(os.path.abspath(__file__))

    # 1. Simple L-shaped obstacle map (15x15)
    obs_simple = [(7, y) for y in range(2, 10)] + [(x, 9) for x in range(4, 8)]
    save_map(
        os.path.join(base_dir, "map_simple.csv"),
        width=15,
        height=15,
        start=(2, 2),
        goal=(12, 12),
        obstacles=obs_simple,
    )

    # 2. Slalom course with alternating walls (20x20)
    obs_slalom = (
        [(5, y) for y in range(4, 17)]
        + [(10, y) for y in range(0, 13)]
        + [(14, y) for y in range(6, 20)]
    )
    save_map(
        os.path.join(base_dir, "map_slalom.csv"),
        width=20,
        height=20,
        start=(1, 10),
        goal=(18, 10),
        obstacles=obs_slalom,
    )

    # 3. U-trap and corridor maze (25x25)
    obs_maze = (
        [(12, y) for y in range(5, 20)]
        + [(x, 19) for x in range(6, 13)]
        + [(x, 5) for x in range(6, 13)]
        + [(17, y) for y in range(0, 10)]
        + [(17, y) for y in range(15, 25)]
    )
    save_map(
        os.path.join(base_dir, "map_maze.csv"),
        width=25,
        height=25,
        start=(2, 12),
        goal=(22, 12),
        obstacles=obs_maze,
    )
    print("Successfully generated map_simple.csv, map_slalom.csv, and map_maze.csv")


if __name__ == "__main__":
    generate_all()
