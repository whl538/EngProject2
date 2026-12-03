from heapq import heapify, heappop, heappush
import json

class Graph():
    def __init__(self, graph: dict={}):
        """
        Initialises a graph with no shortest path.
        If no graph dict is given, an empty graph is created.
        """
        self.graph = graph
        self.shortest_path = []
        
    def load_graph_from_json(self, file_path):
        """
        Takes a json path and loads a graph.
        """
        with open(file_path, "r") as f:
            self.graph = json.load(f)
            
    def load_path_from_json(self, file_path):
        """
        Takes a json path and loads a path to take. Returns the info dictionary.
        """
        with open(file_path, "r") as f:
            data = json.load(f)
            self.shortest_path = list(data.keys())
            
            return data
    
    def get_graph(self):
        """
        Returns the graph.
        """
        return self.graph
    
    def add_edge(self, node1, node2, weight, angle=0):
        """
        Adds an edge with the given weight and angle between node1 and node2.
        """
        if node1 not in self.graph:
            self.graph[node1] = {}
        if node2 not in self.graph:
            self.graph[node2] = {}
        self.graph[node1][node2] = (weight, angle)
        self.graph[node2][node1] = (weight, (360 - angle) % 360)
        
    def get_shortest_distances(self, source):
        """
        Gets the shortest distances from the source node to all other nodes.
        """
        distances = {node: float("inf") for node in self.graph}
        distances[source] = 0
        
        predecessors = {node: None for node in self.graph}
        
        # Initialise a priority queue
        pq = [(0, source)]
        heapify(pq)
        
        visited = set()
        
        while pq:
            current_distance, current_node = heappop(pq)
            
            if current_node in visited:
                continue
            visited.add(current_node)
            
            for neighbour, (weight, _) in self.graph[current_node].items():
                # Calculate the distance from current_node to its neighbour
                neighbour_distance = current_distance + weight
                if neighbour_distance < distances[neighbour]:
                    distances[neighbour] = neighbour_distance
                    heappush(pq, (neighbour_distance, neighbour))
        
        # Construct the path
        for node, distance in distances.items():
            for neighbour, (weight, _) in self.graph[node].items():
                if distances[neighbour] == distance + weight:
                    predecessors[neighbour] = node
        
        return distances, predecessors
    
    def get_shortest_path(self, source, target):
        """
        Gets the shortest path from source to target.
        """
        # Generate the predecessors dict
        _, predecessors = self.get_shortest_distances(source)
        
        path = []
        current_node = target
        
        # Backtrack from the current node using predecessors
        while current_node:
            path.append(current_node)
            current_node = predecessors[current_node]
        
        # Reverse the path and return it
        path.reverse()
        
        self.shortest_path = path
        
        shortest_path_dict = {}
        for i, node in enumerate(self.shortest_path):
            distance, angle = (0, 0)
            
            if i != len(self.shortest_path) - 1:
                distance, angle = self.graph[node][self.shortest_path[i+1]]
            shortest_path_dict[node] = {"Distance": distance, "Angle": angle}
            
        return shortest_path_dict
    
    def write_graph_json(self, file_path):
        """
        Writes the graph to a json.
        """
        try:
            json_str = json.dumps(self.graph, indent=4)
            with open(file_path, "w") as f:
                f.write(json_str)
            print(f"Successfully dumped {file_path}!")
        except:
            print(f"Error dumping {file_path}!")
            
    def write_path_json(self, file_path, source, target):
        """
        Writes information (nodes, distances, and angles) about the last saved path to a json.
        """
        shortest_path_dict = self.get_shortest_path(source, target)
        try:
            json_str = json.dumps(shortest_path_dict, indent=4)
            with open(file_path, "w") as f:
                f.write(json_str)
            print(f"Successfully dumped {file_path}!")
        except:
            print(f"Error dumping {file_path}!")