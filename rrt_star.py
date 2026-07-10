import math
import random
import numpy as np
from shapely.geometry import LineString, Polygon as ShapelyPolygon
from scipy.spatial import KDTree
from typing import List, Tuple, Optional

class Node:
    """Represents a single point in the RRT tree."""
    def __init__(self, x: float, y: float):
        self.x = x
        self.y = y
        self.cost = 0.0  # Total distance from start to this node
        self.parent: Optional['Node'] = None

class RRTStarPlanner:
    """
    RRT* (Rapidly-exploring Random Tree Star) Path Planner.
    """
    def __init__(self, start: Tuple[float, float], goal: Tuple[float, float],
                 obstacles: List[List[Tuple[float, float]]], search_area: List[float],
                 step_size: float = 15.0, max_iter: int = 3000, rewire_radius: float = 70.0):
        
        self.start = Node(*start)
        self.goal = Node(*goal)
        self.obstacles = [ShapelyPolygon(obs) for obs in obstacles] # using Shapely for collision checks
        self.min_x, self.max_x, self.min_y, self.max_y = search_area
        
        # Parameters
        self.step_size = step_size          # Max distance to move per iteration
        self.max_iter = max_iter            # Total iterations to run
        self.rewire_radius = rewire_radius  # Radius to look for better parents
        self.goal_sample_rate = 10          # % chance to sample goal directly
        
        self.node_list: List[Node] = [self.start]
        self.kdtree = KDTree([(self.start.x, self.start.y)])

    def plan(self):
        """
        Generator that runs the algorithm step-by-step.
        Yields the current iteration count (useful for UI progress bars).
        """
        for i in range(self.max_iter):
            # 1. Random Sampling
            rnd_node = self._get_random_node()
            
            # 2. Find Nearest Node in Tree
            # We rebuild KDTree periodically or simply search list (KDTree is faster for large N)
            self.kdtree = KDTree([(node.x, node.y) for node in self.node_list])
            _, nearest_idx = self.kdtree.query([rnd_node.x, rnd_node.y])
            nearest_node = self.node_list[nearest_idx]

            # 3. Steer: Move from nearest towards random point by 'step_size'
            new_node = self._steer(nearest_node, rnd_node, self.step_size)

            # 4. Collision Check & Add to Tree
            if self._is_collision_free(nearest_node, new_node):
                # Find neighbors within rewire radius
                near_indices = self.kdtree.query_ball_point([new_node.x, new_node.y], self.rewire_radius)
                near_nodes = [self.node_list[idx] for idx in near_indices]

                # 5. Choose Best Parent (Minimize Cost)
                new_node = self._choose_best_parent(new_node, near_nodes, nearest_node)
                self.node_list.append(new_node)
                
                # 6. Rewire (Optimize Tree)
                # Check if new_node can be a better parent for existing neighbors
                self._rewire(new_node, near_nodes)

            yield i # Pause here to let UI draw

    def _get_random_node(self) -> Node:
        """Samples a random point or the goal point based on a bias."""
        if random.randint(0, 100) > self.goal_sample_rate:
            return Node(random.uniform(self.min_x, self.max_x),
                        random.uniform(self.min_y, self.max_y))
        return Node(self.goal.x, self.goal.y)

    def _steer(self, from_node: Node, to_node: Node, max_extend: float) -> Node:
        """Calculates a new point in the direction of to_node, limited by max_extend."""
        dist, angle = self._calc_dist_and_angle(from_node, to_node)
        dist = min(max_extend, dist)
        
        new_x = from_node.x + dist * math.cos(angle)
        new_y = from_node.y + dist * math.sin(angle)
        
        new_node = Node(new_x, new_y)
        new_node.parent = from_node
        new_node.cost = from_node.cost + dist
        return new_node

    def _choose_best_parent(self, new_node: Node, near_nodes: List[Node], default_parent: Node) -> Node:
        """Checks near_nodes to see if one offers a cheaper path to new_node."""
        best_parent = default_parent
        min_cost = default_parent.cost + self._calc_dist(default_parent, new_node)

        for neighbor in near_nodes:
            # Cost if we connect neighbor -> new_node
            cost = neighbor.cost + self._calc_dist(neighbor, new_node)
            if cost < min_cost and self._is_collision_free(neighbor, new_node):
                min_cost = cost
                best_parent = neighbor
        
        new_node.parent = best_parent
        new_node.cost = min_cost
        return new_node

    def _rewire(self, new_node: Node, near_nodes: List[Node]):
        """Checks if new_node is a better parent for any neighbor."""
        for neighbor in near_nodes:
            # Cost if we connect new_node -> neighbor
            new_cost = new_node.cost + self._calc_dist(new_node, neighbor)
            
            if new_cost < neighbor.cost and self._is_collision_free(new_node, neighbor):
                neighbor.parent = new_node
                neighbor.cost = new_cost

    def _is_collision_free(self, node1: Node, node2: Node) -> bool:
        """Checks if the line segment between two nodes intersects any obstacle."""
        line = LineString([(node1.x, node1.y), (node2.x, node2.y)])
        for obs in self.obstacles:
            if line.intersects(obs):
                return False
        return True

    def get_final_path(self) -> List[Tuple[float, float]]:
        """Backtracks from the goal to the start to find the path."""
        # Find the node closest to the goal that is collision free
        best_node = None
        min_dist = float('inf')
        
        for node in self.node_list:
            dist = self._calc_dist(node, self.goal)
            if dist < 20.0: # Tolerance to reach goal
                if dist < min_dist and self._is_collision_free(node, self.goal):
                    min_dist = dist
                    best_node = node
        
        if not best_node: return []

        path = [(self.goal.x, self.goal.y)]
        curr = best_node
        while curr:
            path.append((curr.x, curr.y))
            curr = curr.parent
        return path[::-1] # Reverse to get Start -> Goal

    @staticmethod
    def _calc_dist(n1: Node, n2: Node) -> float:
        return math.hypot(n1.x - n2.x, n1.y - n2.y)

    @staticmethod
    def _calc_dist_and_angle(n1: Node, n2: Node) -> Tuple[float, float]:
        dx, dy = n2.x - n1.x, n2.y - n1.y
        return math.hypot(dx, dy), math.atan2(dy, dx)