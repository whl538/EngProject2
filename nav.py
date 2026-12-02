# TODO: Implement
import sys

sys.path.append('/maze_mapping')
sys.path.append('/devices')

from utils import enum
from graph import Graph
from maze import Cell, Maze, Status

from drive import Drive

# --- Maze Constants ---
MAZE_SIDE_LENGTH = 16
CELL_SIDE_LENGTH = 160

ROBOT_START_X = 0
ROBOT_START_Y = 0

# --- Robot Constants ---
ROBOT_WIDTH = 100
TOF_THRESHOLD = CELL_SIDE_LENGTH - ROBOT_WIDTH  # Threshold for triggering dropping of a node
WALL_THRESHOLD = 40  # Threshold for triggering a stop in front of a wall
MAP_SPEED = 500  # Speed at which to map the maze

Orientation = enum(
    LEFT = -1,
    RIGHT = 1,
    UP = -2,
    DOWN = 2,
)

# --- Misc Constants ---
GRAPH_SAVE_LOCATION = ('/maze_mapping/graph.json')
PATH_SAVE_LOCATION = ('/maze_mapping/path.json')

class Navigation():
    def __init__(self,drive: Drive,
                 maze: Maze=Maze(MAZE_SIDE_LENGTH, MAZE_SIDE_LENGTH, ROBOT_START_X, ROBOT_START_Y),
                 graph: Graph=Graph(),
                 starting_orientation=Orientation.RIGHT):
        """
        Initialises an instance of the Navigation class.
        """
        self.maze = maze
        self.drive = drive
        self.graph = graph
        
        self.robot_x = ROBOT_START_X
        self.robot_y = ROBOT_START_Y
        self.robot_orientation = starting_orientation
        
        self.last_node_visited = self.maze.get_cell(ROBOT_START_X, ROBOT_START_Y)
        self.last_path = []
        self.highest_node = 0
        
        self.maze.get_cell(ROBOT_START_X, ROBOT_START_Y).toggle_robot()
        self.maze.get_cell(ROBOT_START_X, ROBOT_START_Y).add_node("START")
        
    
    # --- Robot Methods --- 
    def get_robot_position(self):
        """
        Returns the x and y position of the robot.
        """
        return (self.robot_x, self.robot_y)
    
    def get_robot_cell(self):
        """
        Returns the robot's current cell.
        """
        return self.maze.get_cell(self.robot_x, self.robot_y)
    
    def update_robot_position(self, x, y):
        """
        Updates the x and y position of the robot.
        """
        self.get_robot_cell.toggle_robot()
        self.robot_x = x
        self.robot_y = y
        
        new_cell = self.maze.get_cell(x, y)
        new_cell.toggle_robot()
        
        if new_cell.has_node() and (new_cell not self.last_node_visited):
            self.update_last_visited_node(new_cell)
        
    def calculate_robot_orientation(self, angle):
        """
        Calculates and sets the robot orientation after turning a specific angle.
        Left turns represented by either -(angle) or angle > 180.
        """
        angle %= 360
        
        if self.robot_orientation == Orientation.RIGHT:
            if angle == 90:
                self.robot_orientation == Orientation.DOWN
            elif angle == 180:
                self.robot_orientation == Orientation.LEFT
            elif angle == 270:
                self.robot_orientation == Orientation.UP
                
        elif self.robot_orientation == Orientation.DOWN:
            if angle == 90:
                self.robot_orientation == Orientation.LEFT
            elif angle == 180:
                self.robot_orientation == Orientation.UP
            elif angle == 270:
                self.robot_orientation == Orientation.RIGHT
                
        elif self.robot_orientation == Orientation.LEFT:
            if angle == 90:
                self.robot_orientation == Orientation.UP
            elif angle == 180:
                self.robot_orientation == Orientation.RIGHT
            elif angle == 270:
                self.robot_orientation == Orientation.DOWN
                
        elif self.robot_orientation == Orientation.UP:
            if angle == 90:
                self.robot_orientation == Orientation.RIGHT
            elif angle == 180:
                self.robot_orientation == Orientation.DOWN
            elif angle == 270:
                self.robot_orientation == Orientation.LEFT
            
        
    
    def update_last_visited_node(self, cell):
        graph = self.graph.get_graph()
        
        (l_drive, right_drive) = self.drive.read_encoders()
        angle = self.drive.read_imu()

        if self.last_node_visited not in graph or node not in graph[self.last_node_visited]:
            self.graph.add_edge(self.last_node_visited, node, l_drive, angle)
        self.last_node_visited = cell
        self.last_path.append(cell)
        self.drive.reset_encoders()
    
    def calculate_cells_moved(self):
        """
        Calculates and returns the number of cells the robot has moved by
        since its position was last updated.
        """
        (encoder_l, encoder_r) = self.drive.read_encoders()
        encoder_mm = self.drive.ticks_to_mm(encoder_l)
        
        robot_x_mm = self.robot_x * CELL_SIDE_LENGTH
        robot_y_mm = self.robot_y * CELL_SIDE_LENGTH
        
        mm_moved = ((encoder_mm - robot_x_mm) * int(abs(self.robot_orientation) == 1)) + (encoder_mm - robot_y_mm) * int(abs(self.robot_orientation) == 2))
        
        cells_moved = abs(mm_moved) // CELL_SIDE_LENGTH
        
        if mm_moved < 0:
            cells_moved *= -1
        
        return cells_moved
            
                
    # --- Decision Functions ---
    def position_update_flag(self):
        """
        Decides whether to update the robot's position.
        Returns True if position should be updated, False otherwise.
        """
        return self.calculate_cells_moved != 0
    
    def calculate_new_position(self):
        """
        Calculates the robot's new position and updates it.
        """
        
        cells_moved = self.calculate_cells_moved()
        
        robot_x_mm = self.robot_x * CELL_SIDE_LENGTH
        robot_y_mm = self.robot_y * CELL_SIDE_LENGTH   
        
        if abs(self.robot_orientation) == 1:  # Facing left or right - Update x
            new_y = self.robot_y
            new_x = self.robot_x + (cells_moved * self.robot_orientation)
        elif abs(self.robot_orientation) == 2:  # Facing up or down - Update y
            new_x = self.robot_x
            new_y = self.robot_y + (cells_moved * (self.robot_orientation / abs(self.robot_orientation)))
        
        self.update_robot_position(new_x, new_y)
    
    def drop_node(self):
        """
        Decides whether to drop a node at the robot's current position based on the TOF readings.
        Returns True if a node is dropped, False otherwise.
        """
        cell = self.get_robot_cell()
        
        if cell.has_node():
            return False
        
        (tof_l, tof_c, tof_r) = self.drive.read_tofs()
        if tof_l >= TOF_THRESHOLD or tof_r >= TOF_THRESHOLD:  # tof_c doesn't indicate nodes
            self.highest_node += 1
            cell.add_node(self.highest_node)
            cell.set_status(Status.NODE)
            self.update_last_visited_node(cell)
            return True
        else:
            return False
    
    def mark_visited(self):
        """
        Decides whether to mark the robot's current cell as visited.
        Returns True if marked visited, False otherwise.
        """
        cell = self.get_robot_cell()
        
        # Only two conditions to not set as visited is if it is already visited, or is a node of some type.
        if cell.get_status() == Status.VISITED or cell.has_node():
            return False
        
        cell.set_status(Status.VISITED)
        return True
    
    def should_move_forward(self):
        """
        Decides whether to move forward to the next cell in front.
        Returns True if should move forward, False otherwise.
        """
        (tof_l, tof_c, tof_r) = self.drive.read_tofs()
        imu = self.drive.read_imu()
        
        x = self.robot_x
        y = self.robot_y
        
        if abs(self.robot_orientation) == 1:  # Facing Left or Right (Update x)
            new_x += self.robot_orientation
            new_y = y
        elif abs(self.robot_orientation) == 2:  # Facing Up or Down (Update y)
            new_y += (self.robot_orientation / abs(self.robot_orientation))
            new_x = x
        
        # Check if we are in front of a wall
        if tof_c >= WALL_THRESHOLD:
            return False
        
        # Check if at a node
        if tof_l >= TOF_THRESHOLD or tof_r >= TOF_THRESHOLD:
            # If the cell in front isn't yet explored, keep exploring the current path
            if self.maze.get_cell(new_x, new_y).get_status != Status.VISITED:
                return True
            # Otherwise, no need to keep exploring. Stop!
            return False
        
    def turn_left(self, target_angle):
        """
        Decides whether the robot should turn left.
        Returns True if should turn left, False otherwise.
        Used for deciding the quickest way to a target angle
        """
        curr_angle = self.drive.read_imu()
        
        l = curr_angle + (360 - target_angle)
        r = target_angle - curr_angle
        
        return min(l, r) == l
        
        
    def decision_loop(self):
        """
        The robot's decision loop, called when entering a new cell, runs in the following order:
          1. Calculate and update the robot's current position
          2. Decide whether to drop a Node.
          3. Decide whether to mark the cell as visited.    
        """
        self.calculate_new_position()
        self.drop_node()
        self.mark_visited()
    
    # --- Movement Functions ---
    def backtrack(self):
        """
        Backtracks to the last node visited.
        """
        (l_encoder, r_encoder) = self.drive.read_encoders()
        
        if l_encoder != 0:  # Not currently at a node
            target = l_encoder
            self.drive.pid_turn_right((self.drive.read_imu() - 180) % 360)
            self.drive.pid_drive_to_target(l_encoder)  # Last node reset the encoders when dropped
            self.calculate_robot_orientation(180)
        else:
            curr_cell = self.last_path.pop()
            curr_angle = self.drive.read_imu()
            target_cell = self.last_path[-1]
            (distance, angle) = self.graph.get_shortest_path(curr_cell, target_cell)
            
            if self.turn_left(angle):
                self.drive.pid_turn_left(angle)
            else:
                self.drive.pid_turn_right(angle)
                
            self.calculate_robot_orientation(angle-curr_angle)
            
            self.drive.reset_encoders()
            self.drive.pid_drive_to_target(distance)
        
        self.calculate_new_position()
            
    # --- Solving Functions ---
    def find_end(self):
        """
        Scans the maze in 2x2 squares for an area with node density 1.0, and gives this as an endpoint.
        """
        x = 0
        y = 0
        for x in range(MAZE_SIDE_LENGTH - 2):
            for y in range(MAZE_SIDE_LENGTH - 2):
                scan = self.maze.scan_area(x, x+1, y, y+1)
                if self.maze.get_node_density() == 1:
                    return scan
    
    def find_first_end(self, scan, start):
        """
        Returns the x and y coordinate of the first endpoint identified after a given scan.
        """
        nodes = []
            
        for row in scan:
            for cell in row:
                nodes.append(cell)
                cell.set_status(Status.END)
        
        for row in scan:
            for cell in row:
                nodes_in_path = 0
                path = self.graph.get_shortest_path(start, cell)
                for node in nodes:
                    if node in path:
                        nodes_in_path += 1
                if nodes_in_path == 1:
                    return cell.get_coords()
    
    def map_maze(self):
        if not self.maze.is_explored():  # Run if the maze hasn't been fully explored
            while self.should_move_forward():
                self.drive.straight(MAP_SPEED) # Move forward while it can (non-blocking)
                if self.position_update_flag():  # If the position needs to be updated, run the decision loop
                    self.decision_loop()
                    
            self.drive.stop() # Stop when can no longer move forward - run decision loop one final time (if needed) then go from there
            if self.position_update_flag():
                self.decision_loop()
            current_cell = self.maze.get_cell(self.robot_x, self.robot_y)
            if current_cell.has_node():
                (tof_l, tof_c, tof_r) = self.drive.read_tofs()
                curr_angle = self.drive.read_imu()
                if tof_r > TOF_THRESHOLD: # Explore this branch further, prioritising right turns
                    self.drive.pid_turn_right((curr_angle + 90) % 360)
                    self.calculate_robot_orientation(90)
                    self.map_maze()
                if tof_l > TOF_THRESHOLD:
                    self.drive.pid_turn_left((curr_angle - 90) % 360)
                    self.calculate_robot_orientation(-90)
                    self.map_maze()
                
            self.backtrack()  # Backtrack (runs blocking functions)
        
        else:  # Once the maze is fully explored, do some cleanup
            self.drive.stop()
            # 1. Search maze in 2x2 squares for a node density of 1.0
            scan = self.find_end()
                        
            # 2. When found, set all nodes in cluster to end points and calculate shortest path from start to end.
            start_cell = self.maze.get_cell(ROBOT_START_X, ROBOT_START_Y)
            (x, y) = self.find_first_end(scan, start_cell)
        
            end_cell = self.maze.get_cell(x, y)
            
            # 3. Store both maze and shortest path in json
            self.graph.write_graph_json(GRAPH_SAVE_LOCATION)
            self.graph.write_path_json(PATH_SAVE_LOCATION, start_cell, end_cell)
    
    def solve(self):
        pass
                    