# Delivery Route Optimizer

A Flask app for routing in a network of servers or delivery stops. Enter the direct cost between nodes (latency in ms, distance or time), and it:

1. Computes **all-pairs shortest paths** with Floyd–Warshall, stepping through every intermediate matrix so you can watch the algorithm work.
2. Shows the **actual route** for any pair. Click a cell in the output matrix.
3. Plans the **best delivery tour** starting and ending at S0 that visits every node. The tour runs over the shortest-path distances, using exact branch and bound for up to 10 nodes and nearest-neighbour above that, and expands each hop into the real route it travels.
4. Detects **negative cycles**, where shortest paths are undefined, and says so instead of returning wrong numbers.

## Run

```bash
pip install -r requirements.txt
flask --app app run        # http://127.0.0.1:5000
```

Debug mode is off by default because the Werkzeug debugger allows code execution. Enable it only locally with `FLASK_DEBUG=1`.

## API

`POST /calculate` with `{"matrix": [[0, 5, "INF"], [...], ...]}`. Cells can be numbers, numeric strings, `"INF"`, `""` or `null`.

Response:
- `steps`: each intermediate matrix
- `final_matrix`
- `paths[i][j]`: the node list for each route, or `null` if unreachable
- `negative_cycle`: the nodes on a negative cycle
- `tour`: `{order, length, method, legs}`, or `null` if no round trip exists

Invalid input returns `400` with an `error` message, for example a non-square matrix, a non-numeric cell or more than 50 nodes. Request bodies over 256 KB return `413`.

`tsp.py` also contains `get_osrm_distance_matrix(points)` for real road distances between `{lat, lng}` points via the public OSRM API.

## Tests

```bash
pip install pytest && pytest -q
```

23 tests cover input validation, Floyd–Warshall against brute force on random graphs, path reconstruction, negative cycles, branch-and-bound optimality against brute force, edge cases and every API error path.

## Changelog

### 2026-11-17

- Replaced unvalidated parsing that crashed with HTTP 500 on bad input. The server now returns clear `400` errors, and the UI shows them instead of a generic alert.
- Added negative-cycle detection, shortest-path reconstruction (click a cell to see the route) and request size limits.
- Wired the previously unused TSP code into a real feature: an optimal delivery tour over the shortest-path matrix. Branch and bound now uses a proper lower bound and a greedy starting tour.
- Turned off `debug=True`, switched OSRM calls to HTTPS, removed a committed `__pycache__`, and added tests and CI.
