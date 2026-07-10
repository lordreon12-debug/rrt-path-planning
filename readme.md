# RRT* Path Planning — Interactive Visualizer

An interactive RRT* (Rapidly-exploring Random Tree Star) demo in Python with Pygame. Draw obstacles, pick a start and goal, and watch the tree grow and progressively shorten its path to the target.

![Demo](demo.gif)

## Run it

Requirements: Python 3.x

```bash
pip install -r requirements.txt
python main.py
```

Files:
- `rrt_star.py` — RRT* implementation (nodes, planner).
- `main.py` — Pygame window, drawing, controls.

## Controls

Everything is mouse + a couple of keys:

1. **Left click (1st):** set START (green point).
2. **Left click (2nd):** set GOAL (red point).
3. **Left click (further):** draw an obstacle — each click adds a polygon vertex.
4. **Right click:** close the obstacle currently being drawn (last point connects back to the first).
5. **Enter:** start RRT* planning (the tree begins growing and searching for a path).
6. **`C` key:** clear everything (start, goal, obstacles, tree) and start over.

## Algorithm (brief)

- **RRT\*:** the tree grows through the space via random sampling, gradually reaching toward the goal.
- **Rewiring:** every time a new node is added, nearby neighbors are checked for a cheaper (shorter) connection, so the path keeps getting shorter over time.
- **KD-tree (scipy):** speeds up nearest-neighbor queries against the tree.

## Configuration (optional, in code)

In the `RRTStarPlanner` class (`rrt_star.py`) you can tune:

- `step_size` — how far the tree can extend in one iteration.
- `max_iter` — number of iterations (attempts) to run.
- `rewire_radius` — how far to look for neighbors when optimizing the path.
- `goal_sample_rate` — how often the algorithm samples the goal directly.
- `search_area` — map size, should match the window dimensions.
