import urllib.request
import json

def get_osrm_distance_matrix(points):
    """
    Fetch walking/driving distances between all pairs of points using the OSRM Table API.
    Returns a matrix where matrix[i][j] is the distance from points[i] to points[j] in meters.
    """
    coords = ";".join([f"{p['lng']},{p['lat']}" for p in points])
    url = f"http://router.project-osrm.org/table/v1/driving/{coords}?annotations=distance"
    
    req = urllib.request.Request(url, headers={'User-Agent': 'DeliveryOptimizer/1.0'})
    with urllib.request.urlopen(req, timeout=15) as response:
        data = json.loads(response.read().decode('utf-8'))
        
    if data.get("code") != "Ok":
        raise Exception("Failed to fetch distance matrix from OSRM. Ensure coordinates are valid.")
        
    return data["distances"]

def compute_distances(points):
    return get_osrm_distance_matrix(points)

def greedy_tsp(points):
    """
    Greedy / Nearest Neighbor algorithm for TSP. Always picks the closest
    unvisited node based on the OSRM true road distance matrix.
    """
    if not points:
        return [], 0
    if len(points) == 1:
        return [0], 0
    
    dist = compute_distances(points)
    n = len(points)
    
    unvisited = set(range(1, n))
    current = 0 # Warehouse
    path = [0]
    total_dist = 0.0
    
    while unvisited:
        # Find next unvisited node with minimal road distance
        next_node = min(unvisited, key=lambda x: dist[current][x])
        total_dist += dist[current][next_node]
        path.append(next_node)
        unvisited.remove(next_node)
        current = next_node
        
    # Return to warehouse
    total_dist += dist[current][0]
    path.append(0)
    
    return path, total_dist

def branch_and_bound_tsp(points):
    """
    Branch and Bound (DFS) algorithm for TSP. Finds the guaranteed shortest
    possible real-road route. Because it calculates all permutations, 
    we limit its use to 8 points.
    """
    if not points:
        return [], 0
    if len(points) == 1:
        return [0], 0
        
    dist = compute_distances(points)
    n = len(points)
    
    best_path = None
    min_dist = float('inf')
    
    def dfs(current, visited, current_path, current_dist):
        nonlocal best_path, min_dist
        
        # Base case
        if len(visited) == n:
            final_dist = current_dist + dist[current][0]
            if final_dist < min_dist:
                min_dist = final_dist
                # Keep a copy of current_path
                best_path = list(current_path) + [0]
            return
            
        for next_node in range(n):
            if next_node not in visited:
                next_dist = current_dist + dist[current][next_node]
                
                # Prune branch
                if next_dist < min_dist:
                    visited.add(next_node)
                    current_path.append(next_node)
                    
                    dfs(next_node, visited, current_path, next_dist)
                    
                    # Backtrack
                    current_path.pop()
                    visited.remove(next_node)
                    
    dfs(0, {0}, [0], 0.0)
    
    return best_path, min_dist
