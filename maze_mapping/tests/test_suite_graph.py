import pytest
import sys
import os

sys.path.append('..')

from graph import Graph

# Test graph dictionary
g1 = {
      "A": {"B": (3, 0), "C": (3, 0)},
      "B": {"A": (3, 0), "D": (3.5, 0), "E": (2.8, 0)},
      "C": {"A": (3, 0), "E": (2.8, 0), "F": (3.5, 0)},
      "D": {"B": (3.5, 0), "E": (3.1, 0), "G": (10, 0)},
      "E": {"B": (2.8, 0), "C": (2.8, 0), "D": (3.1, 0), "G": (7, 0)},
      "F": {"G": (2.5, 0), "C": (3.5, 0)},
      "G": {"F": (2.5, 0), "E": (7, 0), "D": (10, 0)}
     }

# Initialise test graphs
graph1 = Graph(g1)
graph2 = Graph()

def test_get_graph():
    assert graph1.get_graph() == g1
    assert graph2.get_graph() == {}

def test_add_edge():
    graph2.add_edge("A", "B", 3)
    graph2.add_edge("A", "C", 3, 90)

    assert graph2.get_graph() == {"A": {"B": (3, 0), "C": (3, 90)},
                                  "B": {"A": (3, 0)},
                                  "C": {"A": (3, 270)}
                                  }
    
def test_get_shortest_distances():
    distances, predecessors = graph1.get_shortest_distances("B")

    assert distances == {'A': 3, 'B': 0, 'C': 5.6, 'D': 3.5, 'E': 2.8, 'F': 9.1, 'G': 9.8}
    assert predecessors == {'A': 'B', 'B': None, 'C': 'E', 'D': 'B', 'E': 'B', 'F': 'C', 'G': 'E'}

def test_get_shortest_path():
    path = list(graph1.get_shortest_path("B", "F").keys())

    assert path == ['B', 'E', 'C', 'F']

def test_write_graph_json():
    if os.path.exists('graph_test.json'):
        os.remove('graph_test.json')

    graph1.write_graph_json('graph_test.json')

    assert os.path.exists('graph_test.json')

def test_write_path_json():
    if os.path.exists('path_test.json'):
        os.remove('path_test.json')

    graph1.write_path_json('path_test.json', "B", "F")

    assert os.path.exists('path_test.json')

def test_read_graph_json():
    graph2.load_graph_from_json('graph_test.json')

    assert graph2.get_graph() == {'A': {'B': [3, 0], 'C': [3, 0]},
                                  'B': {'A': [3, 0], 'D': [3.5, 0], 'E': [2.8, 0]},
                                  'C': {'A': [3, 0], 'E': [2.8, 0], 'F': [3.5, 0]},
                                  'D': {'B': [3.5, 0], 'E': [3.1, 0], 'G': [10, 0]},
                                  'E': {'B': [2.8, 0], 'C': [2.8, 0], 'D': [3.1, 0], 'G': [7, 0]},
                                  'F': {'G': [2.5, 0], 'C': [3.5, 0]},
                                  'G': {'F': [2.5, 0], 'E': [7, 0], 'D': [10, 0]}
                                  }

def test_read_path_json():
    assert graph2.load_path_from_json('path_test.json') == {'B': {'Distance': 2.8, 'Angle': 0},
                                                            'E': {'Distance': 2.8, 'Angle': 0},
                                                            'C': {'Distance': 3.5, 'Angle': 0},
                                                            'F': {'Distance': 0, 'Angle': 0}
                                                            }