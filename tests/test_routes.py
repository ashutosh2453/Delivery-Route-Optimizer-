import itertools
import math
import random

import pytest

from app import app
from floyd import INF, MatrixError, floyd_warshall, parse_matrix, reconstruct_path
from tsp import EXACT_LIMIT, branch_and_bound_tsp, greedy_tsp, plan_tour

SAMPLE = [[0, 3, "INF", 7], [8, 0, 2, "INF"], [5, "INF", 0, 1], [2, "INF", "INF", 0]]


@pytest.fixture
def client():
    app.config["TESTING"] = True
    return app.test_client()


# ---------------------------------------------------------------- parsing

def test_parse_matrix_accepts_mixed_inputs():
    m = parse_matrix([[0, "4", None], ["inf", "", 2.5], [" INF ", 1, 9]])
    assert m == [[0, 4, INF], [INF, 0, 2.5], [INF, 1, 0]]  # diagonal forced to 0


@pytest.mark.parametrize("raw,msg", [
    (None, "non-empty list"), ([], "non-empty list"), ([[0, 1], [1]], "square"),
    ([[0, "abc"], [1, 0]], "invalid value 'abc'"), ([[0, True], [1, 0]], "number or INF"),
    ([[0, "nan"], [1, 0]], "not a number"), ([[0] * 51 for _ in range(51)], "at most 50"),
])
def test_parse_matrix_rejects_bad_input(raw, msg):
    with pytest.raises(MatrixError, match=msg):
        parse_matrix(raw)


# ---------------------------------------------------------------- Floyd–Warshall

def test_floyd_warshall_distances_and_paths():
    steps, d, nxt, neg = floyd_warshall(parse_matrix(SAMPLE))
    assert len(steps) == 5 and steps[0]["k"] == -1 and neg == []
    assert d == [[0, 3, 5, 6], [5, 0, 2, 3], [3, 6, 0, 1], [2, 5, 7, 0]]
    assert reconstruct_path(nxt, 0, 3) == [0, 1, 2, 3]
    assert reconstruct_path(nxt, 3, 2) == [3, 0, 1, 2]
    assert reconstruct_path(nxt, 1, 1) == [1]


def test_unreachable_nodes_have_no_path():
    _, d, nxt, _ = floyd_warshall(parse_matrix([[0, 1, "INF"], [1, 0, "INF"], ["INF", "INF", 0]]))
    assert d[0][2] == INF and reconstruct_path(nxt, 0, 2) is None


def test_negative_cycle_is_detected():
    *_, neg = floyd_warshall(parse_matrix([[0, 1, "INF"], ["INF", 0, -1], [-1, "INF", 0]]))
    assert neg == [0, 1, 2]


def test_matches_brute_force_on_random_graphs():
    rng = random.Random(7)
    for _ in range(30):
        n = rng.randint(2, 6)
        raw = [[0 if i == j else (rng.randint(1, 20) if rng.random() < 0.6 else "INF") for j in range(n)] for i in range(n)]
        _, d, nxt, _ = floyd_warshall(parse_matrix(raw))
        w = parse_matrix(raw)
        for i, j in itertools.product(range(n), repeat=2):
            best = INF
            for k in range(n - 1):  # all simple paths via permutations of intermediates
                for mid in itertools.permutations([x for x in range(n) if x not in (i, j)], k):
                    route = [i, *mid, j]
                    best = min(best, sum(w[a][b] for a, b in zip(route, route[1:])))
            if i == j:
                best = 0
            assert d[i][j] == best
            path = reconstruct_path(nxt, i, j)
            if best < INF:
                assert sum(w[a][b] for a, b in zip(path, path[1:])) == best


# ---------------------------------------------------------------- tours

def _brute_force(dist):
    n = len(dist)
    best = INF
    for perm in itertools.permutations(range(1, n)):
        tour = [0, *perm, 0]
        best = min(best, sum(dist[a][b] for a, b in zip(tour, tour[1:])))
    return best


def test_branch_and_bound_is_optimal_and_never_worse_than_greedy():
    rng = random.Random(11)
    for _ in range(25):
        n = rng.randint(2, 8)
        dist = [[0 if i == j else rng.randint(1, 50) for j in range(n)] for i in range(n)]
        tour, length = branch_and_bound_tsp(dist)
        assert length == _brute_force(dist)
        assert sorted(tour[1:-1]) == list(range(1, n)) and tour[0] == tour[-1] == 0
        assert length <= greedy_tsp(dist)[1]


def test_tour_edge_cases():
    assert greedy_tsp([]) == ([], 0.0) and branch_and_bound_tsp([[0]]) == ([0, 0], 0.0)
    assert branch_and_bound_tsp([[0, 1], [INF, 0]]) == (None, INF)  # cannot return to depot
    big = [[0 if i == j else 1 for j in range(EXACT_LIMIT + 1)] for i in range(EXACT_LIMIT + 1)]
    with pytest.raises(ValueError):
        branch_and_bound_tsp(big)
    assert plan_tour(big)[2].startswith("nearest-neighbour")


# ---------------------------------------------------------------- HTTP API

def test_calculate_returns_steps_paths_and_tour(client):
    body = client.post("/calculate", json={"matrix": SAMPLE}).get_json()
    assert body["final_matrix"][0] == [0, 3, 5, 6]
    assert body["steps"][0]["matrix"][0] == [0, 3, "INF", 7]
    assert body["paths"][0][3] == [0, 1, 2, 3]
    assert body["negative_cycle"] == []
    tour = body["tour"]
    assert tour["order"][0] == tour["order"][-1] == 0 and tour["method"].startswith("branch-and-bound")
    assert tour["length"] == _brute_force(parse_matrix([[0, 3, 5, 6], [5, 0, 2, 3], [3, 6, 0, 1], [2, 5, 7, 0]]))
    assert all(leg[0] == a and leg[-1] == b for leg, a, b in zip(tour["legs"], tour["order"], tour["order"][1:]))


def test_calculate_reports_negative_cycles(client):
    body = client.post("/calculate", json={"matrix": [[0, 1], [-5, 0]]}).get_json()
    assert body["negative_cycle"] == [0, 1] and body["paths"] is None and body["tour"] is None


def test_unreachable_depot_gives_no_tour(client):
    body = client.post("/calculate", json={"matrix": [[0, 1], ["INF", 0]]}).get_json()
    assert body["tour"] is None and body["paths"][1][0] is None


@pytest.mark.parametrize("payload", [None, {"nope": 1}, {"matrix": [[0, 1]]}, {"matrix": [[0, "x"], [1, 0]]}])
def test_calculate_returns_400_with_message(client, payload):
    resp = client.post("/calculate", json=payload) if payload is not None else client.post("/calculate", data="not json")
    assert resp.status_code == 400
    assert resp.get_json()["error"]


def test_oversized_body_is_rejected(client):
    resp = client.post("/calculate", data="x" * (300 * 1024), content_type="application/json")
    assert resp.status_code == 413


def test_debug_mode_is_not_enabled_by_default():
    assert app.debug is False
