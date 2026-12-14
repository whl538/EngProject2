import sys
from time import sleep_ms

sys.path.append('./maze_mapping')
sys.path.append('./devices')

from utils import enum
from graph import Graph
from maze import Cell, Maze, Status

from Drive import Drive

# --- Maze Constants ---
MAZE_SIDE_LENGTH = 12
CELL_SIDE_LENGTH = 160

ROBOT_START_X = 0
ROBOT_START_Y = 0

# --- Robot Constants ---
ROBOT_WIDTH = 106
TOF_THRESHOLD = CELL_SIDE_LENGTH - ROBOT_WIDTH  # Threshold for triggering dropping of a node
WALL_THRESHOLD = 75  # Threshold for triggering a stop in front of a wall
MAP_SPEED = 500  # Max speed at which to map the maze
NODE_OFFSET = 0  # How far forward to go from the start of a node before turning

MAX_TURN_SPEED = 800 # Max speed to turn when solving the maze

DRIVE_BREAK_THRESHOLD = 1.5
TURN_BREAK_THRESHOLD = 1.5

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
        self.robot_x = x
        self.robot_y = y
        
        new_cell = self.maze.get_cell(x, y)
        
        if (new_cell.has_node()) and (self.last_node_visited != new_cell):
            self.update_last_visited_node(new_cell)
    
    def calculate_robot_orientation(self, angle):
        """
        Calculates and sets the robot orientation after turning a specific angle.
        Left turns represented by either -(angle) or angle > 180.
        """
        angle %= 360
        
        if self.robot_orientation == Orientation.RIGHT:
            if angle == 90:
                self.robot_orientation = Orientation.DOWN
            elif angle == 180:
                self.robot_orientation = Orientation.LEFT
            elif angle == 270:
                self.robot_orientation = Orientation.UP
                
        elif self.robot_orientation == Orientation.DOWN:
            if angle == 90:
                self.robot_orientation = Orientation.LEFT
            elif angle == 180:
                self.robot_orientation = Orientation.UP
            elif angle == 270:
                self.robot_orientation = Orientation.RIGHT
                
        elif self.robot_orientation == Orientation.LEFT:
            if angle == 90:
                self.robot_orientation = Orientation.UP
            elif angle == 180:
                self.robot_orientation = Orientation.RIGHT
            elif angle == 270:
                self.robot_orientation = Orientation.DOWN
                
        elif self.robot_orientation == Orientation.UP:
            if angle == 90:
                self.robot_orientation = Orientation.RIGHT
            elif angle == 180:
                self.robot_orientation = Orientation.DOWN
            elif angle == 270:
                self.robot_orientation = Orientation.LEFT
            
    def update_last_visited_node(self, cell):
        """
        Updates the last cell the robot has visited. Adds edge to graph if not already present.
        """
        graph = self.graph.get_graph()
        
        (l_drive, _) = self.drive.read_encoders()
        angle = self.drive.read_imu()

        last_node = self.last_node_visited.get_node()
        curr_node = cell.get_node()

        if last_node not in graph or curr_node not in graph[last_node]:
            self.graph.add_edge(last_node, curr_node, l_drive + self.drive.mm_to_ticks(NODE_OFFSET), angle)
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
        
        mm_moved = ((encoder_mm - robot_x_mm) * int(abs(self.robot_orientation) == 1)) + ((encoder_mm - robot_y_mm) * int(abs(self.robot_orientation) == 2))
        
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
        
        (tof_l, _, tof_r) = self.drive.read_tofs()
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
        
        new_x = self.robot_x
        new_y = self.robot_y
        
        if abs(self.robot_orientation) == 1:  # Facing Left or Right (Update x)
            new_x += self.robot_orientation
        elif abs(self.robot_orientation) == 2:  # Facing Up or Down (Update y)
            new_y += (self.robot_orientation / abs(self.robot_orientation))
        
        # Check if we are in front of a wall
        if tof_c <= WALL_THRESHOLD:
            return False
        
        # Check if at a node
        if tof_l >= TOF_THRESHOLD or tof_r >= TOF_THRESHOLD:
            # If the cell in front isn't yet explored, keep exploring the current path
            if self.maze.get_cell(new_x, new_y).get_status != Status.VISITED:
                return True
            # Otherwise, no need to keep exploring. Stop!
            return False
        
        return True
    
    def decision_loop(self):
        """
        The robot's decision loop, called when entering a new cell, runs in the following order:
          1. Calculate and update the robot's current position
          2. Decide whether to drop a Node.
          3. Decide whether to mark the cell as visited.    
        """
        self.calculate_new_position()
        node = self.drop_node()
        self.mark_visited()
        
        return node
    
    # --- Movement Functions ---
    def backtrack(self):
        """
        Backtracks to the last node visited.
        """
        (l_encoder, _) = self.drive.read_encoders()
        
        if l_encoder != 0:  # Not currently at a node
            target = l_encoder  # Record distance from last node
            self.drive.pid_turn((self.drive.read_imu() - 180) % 360)
            self.calculate_robot_orientation(180)
            self.drive.pid_drive_to_target(target)  # Last node reset the encoders when dropped
        else:
            curr_cell = self.last_path.pop()
            curr_angle = self.drive.read_imu()
            target_cell = self.last_path[-1]
            (distance, angle) = self.graph.get_shortest_path(curr_cell, target_cell)
            
            self.drive.pid_turn(angle)
                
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
        return None
    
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
    
    def map_test(self):
        while self.should_move_forward():
            self.drive.pid_tof(MAP_SPEED, TOF_THRESHOLD)  # Move forward while we can (non-blocking)
            if self.position_update_flag():  # If the position needs to be updated, run the decision loop
                node_dropped = self.decision_loop()
                if node_dropped:
                    self.drive.stop()
                    sleep_ms(2000)
                    
        self.drive.stop()  # Stop when can no longer move forward - run decision loop one final time (if needed), then move on
        if self.position_update_flag():
            self.decision_loop()
    
    def map_maze(self):
        while not self.maze.is_explored():  # Run while the maze hasn't been fully explored
            self.map_test()
        
        # Once the maze is fully explored, do some cleanup
        self.drive.stop()
        # 1. Search maze in 2x2 squares for a node density of 1.0
        scan = self.find_end()
        if not scan:
            raise Exception("Error finding end of maze!")
        # 2. When found, set all nodes in cluster to end points and calculate shortest path from start to end
        start_cell = self.maze.get_cell(ROBOT_START_X, ROBOT_START_Y)
        (x, y) = self.find_first_end(scan, start_cell)
        
        end_cell = self.maze.get_cell(x, y)
        
        # 3. Store both maze and shortest path in json
        self.graph.write_graph_json(GRAPH_SAVE_LOCATION)
        self.graph.write_path_json(PATH_SAVE_LOCATION, start_cell.get_node(), end_cell.get_node())
        
        # Return True to stop duplicate saves
        return True
    
    def solve(self):
        path = self.graph.load_path_from_json(PATH_SAVE_LOCATION)
        
        nodes = list(path.keys())
        
        start_node = nodes[0]
        end_node = nodes[-1]
        
        return_path = self.graph.get_shortest_path(end_node, start_node)
        
        for node in path:
            # Check if at the end. If so, don't do any more navigation
            if node != end_node:
                angle = node["Angle"]  # Get angle to turn to next node
                self.drive.pid_turn(angle, MAX_TURN_SPEED, TURN_BREAK_THRESHOLD)  # Turn to face the next node
                sleep_ms(500)  # Take a short break to stabilise
                self.drive.reset_encoders()  # Reset encoder values
                distance = node["Distance"]  # Get the distance to the next node
                self.drive.pid_drive_to_target(distance, DRIVE_BREAK_THRESHOLD)  # Drive to next node (blocking)
                sleep_ms(250)  # Take a short break to stabilise
            
        sleep_ms(5000)  # Sleep for 5 seconds once reaching the end
        
        for node in return_path:
            # Take the path in reverse, doing the exact same thing as before.
            if node != start_node:
                angle = node["Angle"]  # Get angle to turn to next node
                self.drive.pid_turn(angle, MAX_TURN_SPEED, TURN_BREAK_THRESHOLD)  # Turn to face the next node
                sleep_ms(500)  # Take a short break to stabilise
                self.drive.reset_encoders()  # Reset encoder values
                distance = node["Distance"]  # Get the distance to the next node
                self.drive.pid_drive_to_target(distance, DRIVE_BREAK_THRESHOLD)  # Drive to next node (blocking)
                sleep_ms(250)  # Take a short break to stabilise
        