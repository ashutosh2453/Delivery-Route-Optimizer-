"""All-pairs shortest paths (Floyd–Warshall) with input validation, path reconstruction
and negative-cycle detection. Pure functions so they can be tested without Flask."""

from __future__ import annotations

import math

INF = math.inf
MAX_NODES = 50  # Floyd–Warshall is O(n^3); this keeps a single request cheap.


class MatrixError(ValueError):
    """The submitted distance matrix is invalid."""


def parse_matrix(raw, max_nodes: int = MAX_NODES) -> list[list[float]]:
    """Convert a JSON matrix (numbers, numeric strings, "INF", "", null) into floats.

    Raises MatrixError with a user-facing message for anything malformed.
    """
    if not isinstance(raw, list) or not raw:
        raise MatrixError("'matrix' must be a non-empty list of rows")
    n = len(raw)
    if n > max_nodes:
        raise MatrixError(f"at most {max_nodes} nodes are supported (got {n})")
    dist: list[list[float]] = []
    for i, row in enumerate(raw):
        if not isinstance(row, list) or len(row) != n:
            raise MatrixError(f"row {i} must contain exactly {n} values (the matrix must be square)")
        parsed = []
        for j, val in enumerate(row):
            if val is None or (isinstance(val, str) and val.strip().upper() in ("", "INF", "∞")):
                parsed.append(INF)
                continue
            if isinstance(val, bool):
                raise MatrixError(f"cell ({i}, {j}) must be a number or INF")
            try:
                num = float(val)
            except (TypeError, ValueError):
                raise MatrixError(f"cell ({i}, {j}) has invalid value {val!r}; use a number or INF") from None
            if math.isnan(num):
                raise MatrixError(f"cell ({i}, {j}) is not a number")
            parsed.append(num)
        dist.append(parsed)
    for i in range(n):
        if dist[i][i] > 0:
            dist[i][i] = 0.0  # travelling from a node to itself costs nothing
    return dist


def floyd_warshall(dist: list[list[float]]):
    """Run Floyd–Warshall, recording each intermediate matrix.

    Returns (steps, final, next_hop, negative_cycle_nodes) where steps[0] is the
    input (k = -1) and next_hop[i][j] is the first node after i on a shortest i→j path.
    """
    n = len(dist)
    d = [row[:] for row in dist]
    nxt = [[j if d[i][j] < INF else None for j in range(n)] for i in range(n)]
    steps = [{"k": -1, "matrix": [row[:] for row in d]}]
    for k in range(n):
        for i in range(n):
            if d[i][k] == INF:
                continue
            for j in range(n):
                through_k = d[i][k] + d[k][j]
                if through_k < d[i][j]:
                    d[i][j] = through_k
                    nxt[i][j] = nxt[i][k]
        steps.append({"k": k, "matrix": [row[:] for row in d]})
    negative = [i for i in range(n) if d[i][i] < 0]
    return steps, d, nxt, negative


def reconstruct_path(nxt, i: int, j: int) -> list[int] | None:
    """Node sequence of a shortest i→j path, or None if j is unreachable from i."""
    if nxt[i][j] is None:
        return None
    path = [i]
    while i != j:
        i = nxt[i][j]
        path.append(i)
        if len(path) > len(nxt) + 1:  # only possible with a negative cycle
            return None
    return path


def to_json_matrix(m: list[list[float]]) -> list[list]:
    """INF -> "INF"; whole numbers rendered as ints so the UI shows 7 instead of 7.0."""
    return [["INF" if v == INF else (int(v) if float(v).is_integer() else round(v, 6)) for v in row] for row in m]
