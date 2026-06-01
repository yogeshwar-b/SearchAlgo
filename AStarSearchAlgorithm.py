import heapq
import math

DIRECTIONS = [
    (1, 0, 1.0),            # South
    (1, 1, math.sqrt(2)),   # South-East
    (0, 1, 1.0),            # East
    (-1, 1, math.sqrt(2)),  # North-East
    (-1, 0, 1.0),           # North
    (-1, -1, math.sqrt(2)), # North-West
    (0, -1, 1.0),           # West
    (1, -1, math.sqrt(2))   # South-West
]

def get_euclidean_heuristic(curr, end):

    return (end[0] - curr[0])**2 + (end[1] - curr[1])**2

def get_obstacle_heuristic(curr, end, terrain, alpha=5.0):
    h = get_euclidean_heuristic(curr, end)
    obstacle_count = 0
    R, C = len(terrain), len(terrain[0])
    
    for dr in [-1, 0, 1]:
        for dc in [-1, 0, 1]:
            nr, nc = curr[0] + dr, curr[1] + dc
            if 0 <= nr < R and 0 <= nc < C:
                if terrain[nr][nc] == 0:
                    obstacle_count += 1
                    
    return h + (alpha * obstacle_count)

def a_star_search(terrain, start, end, heuristic_type="euclidean"):
    R, C = len(terrain), len(terrain[0])
    counter = 0
    
    if heuristic_type == "obstacle":
        h_start = get_obstacle_heuristic(start, end, terrain)
    else:
        h_start = get_euclidean_heuristic(start, end)
        
    open_set = [(h_start, 0.0, counter, start)]
    g_score = {start: 0.0}
    parent = {start: None}

    while open_set:
        f, current_g, _, curr = heapq.heappop(open_set)

        if curr == end:
            path = []
            while curr is not None:
                path.append(curr)
                curr = parent[curr]
            return path[::-1]

        for dr, dc, move_cost in DIRECTIONS:
            neighbor = (curr[0] + dr, curr[1] + dc)
            
            if 0 <= neighbor[0] < R and 0 <= neighbor[1] < C:
                if terrain[neighbor[0]][neighbor[1]] == 0:
                    continue 
                
                tentative_g = current_g + move_cost
                
                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    g_score[neighbor] = tentative_g
                    
                    if heuristic_type == "obstacle":
                        h = get_obstacle_heuristic(neighbor, end, terrain)
                    else:
                        h = get_euclidean_heuristic(neighbor, end)
                        
                    f_score = tentative_g + h
                    parent[neighbor] = curr
                    counter += 1
                    heapq.heappush(open_set, (f_score, tentative_g, counter, neighbor))
                    
    return None


test_case_1 = {
    "terrain": [
        [1, 1, 1, 1, 1, 1, 1],
        [1, 0, 0, 1, 0, 0, 1],
        [1, 1, 1, 1, 1, 0, 1],
        [0, 1, 0, 0, 1, 1, 1],
        [1, 1, 1, 1, 1, 0, 1],
        [1, 0, 0, 1, 1, 1, 1],
        [1, 1, 1, 1, 0, 1, 1]
    ],
    "start": (0, 0),
    "end": (6, 6),
    "expected": [(0, 0), (1, 0), (2, 1), (2, 2), (2, 3), (3, 4),(4, 4),(5, 5),(6, 6)]
}

test_case_2 = {
    "terrain": [
        [1, 1, 1, 0, 1, 1],
        [1, 0, 1, 0, 1, 1],
        [1, 1, 1, 1, 1, 0],
        [0, 1, 0, 1, 1, 1],
        [1, 1, 1, 1, 0, 1],
        [1, 0, 1, 1, 1, 1]
    ],
    "start": (0, 0),
    "end": (5, 5),
    "expected":[(0, 0),(1, 0),(2, 1),(2, 2),(3, 3),(4, 3),(5, 4),(5, 5)]
}


def run_all_tests():
    test_cases = [
        ("Test Case 1", test_case_1),
        ("Test Case 2", test_case_2)
    ]
    
    for name, data in test_cases:
        print(f"\n=== {name} ===")
        print(f"Expected Result: {data['expected']}")
        
        res_euc = a_star_search(data["terrain"], data["start"], data["end"], "euclidean")
        print(f"Euclidean Path: {res_euc}")
        
        res_obs = a_star_search(data["terrain"], data["start"], data["end"], "obstacle")
        print(f"Obstacle Path:  {res_obs}")

run_all_tests()