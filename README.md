# `astar_path_planner` package

ROS 2 Python package. ![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue)

## Description / Leírás

**ENG:** A 2D grid-based **A\* (A-Star)** heuristic path planning and obstacle avoidance package implemented in Python for ROS 2 Humble. The node loads map boundaries, start/goal coordinates, and static obstacles from `.csv` files, and visualizes the step-by-step search frontier, explored cells, optimal collision-free path, and path cost in **RViz2** via `visualization_msgs/msg/MarkerArray`.

**HUN:** 2D rácstérképen működő **A\* (A-Star)** heurisztikus útvonaltervező és akadálykerülő ROS 2 csomag Python nyelven (ROS 2 Humble környezetben). A node `.csv` fájlokból olvassa be a pálya méretét, a kezdő- és célpontot, valamint az akadályok koordinátáit, majd lépésről lépésre megjeleníti **RViz2-ben** (`visualization_msgs/msg/MarkerArray` segítségével) a keresési folyamatot, az akadályokat, a megtalált legrövidebb útvonalat és annak költségét.

## Visualization / Megjelenítés (RViz2)

### Simple L-obstacle map (`map_simple.csv`)
![Simple Map Result](img/result_simple.png)

### Maze map (`map_maze.csv`)
![Maze Map Result](img/result_maze.png)

## Packages and build / Telepítés és fordítás

It is assumed that the workspace is `~/ros2_ws/`.

### Clone the package
```bash
cd ~/ros2_ws/src
git clone https://github.com/amkulcsar1011/astar_path_planner.git
```

### Build ROS 2 package
```bash
cd ~/ros2_ws
colcon build --packages-select astar_path_planner --symlink-install
```

### Run ROS 2 package
Don't forget to source before ROS commands:
```bash
source ~/ros2_ws/install/setup.bash
```

Launch with RViz2 (simple map):
```bash
ros2 launch astar_path_planner launch_simple.launch.py
```

Launch with RViz2 (maze map):
```bash
ros2 launch astar_path_planner launch_maze.launch.py
```

Or run the node standalone with custom parameters:
```bash
ros2 run astar_path_planner astar_planner_node --ros-args -p file_name:=map_slalom.csv -p allow_diagonal:=true
```

## Parameters / Paraméterek

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `file_name` | `string` | `"map_simple.csv"` | Map CSV file name in `csv/` or an absolute file path. |
| `heuristic_weight` | `double` | `1.0` | Weight factor applied to the heuristic distance ($1.0$ = optimal A\*). |
| `allow_diagonal` | `bool` | `true` | Enable 8-connected diagonal grid movement (`true`) or 4-connected (`false`). |
| `step_rate_hz` | `double` | `15.0` | Visualization step frequency in Hz. |
| `loop_delay_sec` | `double` | `3.0` | Pause duration in seconds before restarting the search animation. |

## Core Algorithm Snippet / Algoritmus részlet

The A\* node expansion logic in `astar_path_planner/astar_solver.py` combines the accumulated path cost $g(n)$ with the weighted Euclidean/Manhattan heuristic $h(n)$:

```python
tentative_g = self.g_score[current] + step_cost
if tentative_g < self.g_score.get(neighbor, float("inf")):
    self.came_from[neighbor] = current
    self.g_score[neighbor] = tentative_g
    f_score = tentative_g + self.heuristic_weight * self._heuristic(
        neighbor, self.goal
    )
    self._counter += 1
    heapq.heappush(self.open_heap, (f_score, self._counter, neighbor))
    self.open_set.add(neighbor)
```

## Diagram

Made with [Mermaid diagram](https://mermaid.js.org/):

```mermaid
flowchart LR
    P1{{"file_name\n(param)"}} --> N(["/astar_planner_node"])
    P2{{"heuristic_weight\n(param)"}} --> N
    P3{{"allow_diagonal\n(param)"}} --> N
    N -->|"visualization_msgs/msg/MarkerArray"| T["/marker_array_topic"]
    T --> R(["rviz2"])
```

## AI Tool Usage & References / AI-eszközök használata

* A dokumentáció és a Python forrásfájlok elkészítése a **Google Gemini** AI asszisztens segítségével készült.
* A csomag szerkezete a Széchenyi István Egyetem [ros2_py_template](https://github.com/sze-info/ros2_py_template) sablonjára épül.
