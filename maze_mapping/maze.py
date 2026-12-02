import sys

sys.path.append('../')

from utils import enum

Status = enum(
    UNVISITED = 0,
    VISITED = 1,
    NODE = 2,
    START = 3,
    END = 4
)

class Cell():
    def __init__(self, x, y):
        """
        Initialises a cell at coordinates (x, y).
        """
        self.x = x
        self.y = y
        self.robot = False
        self.node = None
        self.status = Status.UNVISITED
        
    def set_status(self, status):
        self.status = status
    
    def get_status(self):
        return self.status
    
    def get_coords(self):
        return (self.x, self.y)
    
    def toggle_robot(self):
        self.robot = not self.robot
        
    def has_robot(self):
        return self.robot
    
    def has_node(self):
        return bool(self.node)
    
    def add_node(self, id):
        if self.has_node():
            print("This cell already has a node!")
        else:
            self.node = id
    
    def get_node(self):
        return self.node

    def __str__(self):
        return f"Cell at ({self.x}, {self.y}).\n\tStatus: {self.status}.\n\tHas Robot? {self.robot}.\n\tNode: {self.node}."
    
class Maze():
    def __init__(self, length, width, start_x=0, start_y=0):
        """
        Initialises a maze with the desired length and width (number of cells). Represented as a 2D list.
        Optional parameters for an (x, y) coordinate of a starting position. Defaults to the top left corner.
        """
        if start_x >= length or start_y >= width:
            raise ValueError("Your start point is out of bounds!")
        
        maze = [[Cell(x, y) for x in range(length)] for y in range(width)]
        maze[start_y][start_x].set_status(Status.START)
        
        self.length = length
        self.width = width
        self.maze = maze
        self.last_scan = []
    
    def get_cell(self, x, y) -> Cell:
        """
        Gets the cell at coordinates (x, y).
        """
        return self.maze[y][x]
    
    def set_cell_status(self, x, y, status):
        """
        Sets the status of the cell at coordinates (x, y).
        """
        self.get_cell(x, y).set_status(status)
    
    def add_node(self, x, y, id):
        """
        Adds a node with the given id to the cell at coordinates (x, y).
        """
        cell = self.get_cell(x, y)
        cell.set_status(Status.NODE)
        cell.add_node(id)
    
    def is_visited(self, x, y):
        """
        Returns True if the cell at (x, y) is visited.
        """
        return self.get_cell(x, y).get_status() == Status.VISITED
    
    def is_explored(self):
        """
        Returns True if the maze has been fully explored.
        """
        for row in self.maze:
            for cell in row:
                if cell.get_status() == Status.UNVISITED:
                    return False
        return True
    
    def is_node(self, x, y):
        """
        Returns True if the cell at (x, y) has a node.
        """
        return self.get_cell(x, y).has_node()
    
    def scan_area(self, x_start, x_end, y_start, y_end):
        """
        Scans a given area of cells.
        """
        scan = []
        for y in range(y_start, y_end+1):
            row = []
            for x in range(x_start, x_end+1):
                row.append(self.get_cell(x, y))
            scan.append(row)
        
        self.last_scan = scan
        
        rows = []
        for row in scan:
            cells = []
            for cell in row:
                cells.append(cell.get_status())
            rows.append(cells)

        print("\n".join(str(row) for row in rows))
        
        return scan
            
    
    def scan_3x3(self, x, y):
        """
        Scans surrounding cells (3x3 grid, with the cell at the centre, unless an edge cell).
        """
        scan = []
        
        # Check 4 corners
        if (x, y) == (0, 0):
            scan.append([self.get_cell(x, y), self.get_cell(x+1, y)])
            scan.append([self.get_cell(x, y+1), self.get_cell(x+1, y+1)])
        elif (x, y) == (self.length-1, 0):
            scan.append([self.get_cell(x-1, y), self.get_cell(x, y)])
            scan.append([self.get_cell(x-1, y+1), self.get_cell(x, y+1)])
        elif (x, y) == (0, self.width-1):
            scan.append([self.get_cell(x, y-1), self.get_cell(x+1, y-1)])
            scan.append([self.get_cell(x, y), self.get_cell(x+1, y)])
        elif (x, y) == (self.length-1, self.width-1):
            scan.append([self.get_cell(x-1, y-1), self.get_cell(x, y-1)])
            scan.append([self.get_cell(x-1, y), self.get_cell(x, y)])
        # Check edges
        elif x == 0:
            scan.append([self.get_cell(x, y-1), self.get_cell(x+1, y-1)])
            scan.append([self.get_cell(x, y), self.get_cell(x+1, y)])
            scan.append([self.get_cell(x, y+1), self.get_cell(x+1, y+1)])
        elif x == self.length-1:
            scan.append([self.get_cell(x-1, y-1), self.get_cell(x, y-1)])
            scan.append([self.get_cell(x-1, y), self.get_cell(x, y)])
            scan.append([self.get_cell(x-1, y+1), self.get_cell(x, y+1)])
        elif y == 0:
            scan.append([self.get_cell(x-1, y), self.get_cell(x, y), self.get_cell(x+1, y)])
            scan.append([self.get_cell(x-1, y+1), self.get_cell(x, y+1), self.get_cell(x+1, y+1)])
        elif y == self.width-1:
            scan.append([self.get_cell(x-1, y-1), self.get_cell(x, y-1), self.get_cell(x+1, y-1)])
            scan.append([self.get_cell(x-1, y), self.get_cell(x, y), self.get_cell(x+1, y)])
        else:
            scan.append([self.get_cell(x-1, y-1), self.get_cell(x, y-1), self.get_cell(x+1, y-1)])
            scan.append([self.get_cell(x-1, y), self.get_cell(x, y), self.get_cell(x+1, y)])
            scan.append([self.get_cell(x-1, y+1), self.get_cell(x, y+1), self.get_cell(x+1, y+1)])

        rows = []
        for row in scan:
            cells = []
            for cell in row:
                cells.append(cell.get_status())
            rows.append(cells)

        print("\n".join(str(row) for row in rows))
        
        self.last_scan = scan

        return scan
    
    def get_node_density(self):
        """
        Gets the density of nodes in the last scan's area.
        """
        num_nodes = 0
        num_cells = 0
        cells = self.last_scan

        for row in cells:
            for cell in row:
                num_cells += 1
                if cell.has_node():
                    num_nodes += 1

        return num_nodes / num_cells
    
    def __str__(self):
        rows = []
        for row in self.maze:
            cells = []
            for cell in row:
                cells.append(cell.get_status())
            rows.append(cells)

        return "\n".join(str(row) for row in rows)

if __name__ == "__main__":
    m = Maze(5, 5, 4, 0)

    m.scan_area(3, 4, 0, 1)