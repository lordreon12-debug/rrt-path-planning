import pygame
import time
from typing import List, Tuple
from rrt_star import RRTStarPlanner 

class RRTApp:
    def __init__(self):
        pygame.init()
        self.WIDTH, self.HEIGHT = 1000, 700
        self.screen = pygame.display.set_mode((self.WIDTH, self.HEIGHT))
        pygame.display.set_caption("RRT* Visualizer")
        self.clock = pygame.time.Clock()
        self.font = pygame.font.SysFont("Arial", 16)
        
        # Colors
        self.WHITE = (255, 255, 255)
        self.BLACK = (0, 0, 0)
        self.RED = (200, 0, 0)
        self.GREEN = (0, 200, 0)
        self.BLUE = (0, 0, 200)
        self.GRAY = (200, 200, 200)

        # State
        self.start_pos = None
        self.goal_pos = None
        self.obstacles = []     # List of polygon points
        self.curr_poly = []     # Points for drawing current polygon
        self.planner = None     # Instance of RRTStarPlanner
        self.planner_gen = None # Generator for stepping through algo
        self.path = []
        self.planning = False
        
    def run(self):
        running = True
        while running:
            # 1. Event Handling
            for event in pygame.event.get():
                if event.type == pygame.QUIT: running = False
                self.handle_input(event)

            # 2. Logic Update
            if self.planning and self.planner_gen:
                try:
                    # Run 50 iterations per frame for speed
                    for _ in range(50): 
                        next(self.planner_gen)
                except StopIteration:
                    print("Planning Finished")
                    self.path = self.planner.get_final_path()
                    self.planning = False

            # 3. Drawing
            self.draw()
            self.clock.tick(60) # Limit FPS
        pygame.quit()

    def handle_input(self, event):
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_RETURN: # Start Planning
                if self.start_pos and self.goal_pos:
                    self.start_planning()
            elif event.key == pygame.K_c: # Clear All
                self.__init__() # dirty reset
                
        if event.type == pygame.MOUSEBUTTONDOWN:
            pos = event.pos
            # Left Click
            if event.button == 1:
                if not self.start_pos: self.start_pos = pos
                elif not self.goal_pos: self.goal_pos = pos
                else: self.curr_poly.append(pos) # Add obstacle vertex
            # Right Click: Finish Obstacle
            elif event.button == 3:
                if len(self.curr_poly) > 2:
                    self.obstacles.append(self.curr_poly)
                    self.curr_poly = []

    def start_planning(self):
        print("Starting RRT*...")
        self.planning = True
        self.planner = RRTStarPlanner(
            start=self.start_pos,
            goal=self.goal_pos,
            obstacles=self.obstacles,
            search_area=[0, self.WIDTH, 0, self.HEIGHT],
        )
        self.planner_gen = self.planner.plan() # Create the generator

    def draw(self):
        self.screen.fill(self.WHITE)
        
        # Instructions
        text = "L-Click: Start->Goal->Obstacles | R-Click: Close Obstacle | Enter: Run | C: Clear"
        self.screen.blit(self.font.render(text, True, self.BLACK), (10, 10))

        # Draw Obstacles
        for obs in self.obstacles:
            pygame.draw.polygon(self.screen, self.BLACK, obs)
        if len(self.curr_poly) > 1:
            pygame.draw.lines(self.screen, self.BLACK, False, self.curr_poly, 2)

        # Draw Start/Goal
        if self.start_pos: pygame.draw.circle(self.screen, self.GREEN, self.start_pos, 8)
        if self.goal_pos: pygame.draw.circle(self.screen, self.RED, self.goal_pos, 8)

        # Draw RRT Tree (Edges)
        if self.planner:
            for node in self.planner.node_list:
                if node.parent:
                    pygame.draw.line(self.screen, self.GRAY, (node.parent.x, node.parent.y), (node.x, node.y))

        # Draw Final Path
        if self.path and len(self.path) > 1:
            pygame.draw.lines(self.screen, self.BLUE, False, self.path, 4)

        pygame.display.flip()

if __name__ == '__main__':
    app = RRTApp()
    app.run()