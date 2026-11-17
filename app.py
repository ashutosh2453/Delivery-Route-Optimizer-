import math
import os

from flask import Flask, jsonify, render_template, request

from floyd import MatrixError, floyd_warshall, parse_matrix, reconstruct_path, to_json_matrix
from tsp import plan_tour

app = Flask(__name__)
app.config["MAX_CONTENT_LENGTH"] = 256 * 1024  # a 50x50 matrix is far smaller than this


@app.route('/')
def index():
    return render_template('index.html')


@app.route('/calculate', methods=['POST'])
def calculate():
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or 'matrix' not in data:
        return jsonify(error="Request body must be JSON with a 'matrix' field."), 400
    try:
        dist = parse_matrix(data['matrix'])
    except MatrixError as exc:
        return jsonify(error=str(exc)), 400

    steps, final, nxt, negative = floyd_warshall(dist)
    n = len(dist)
    result = {
        'steps': [{'k': s['k'], 'matrix': to_json_matrix(s['matrix'])} for s in steps],
        'final_matrix': to_json_matrix(final),
        'negative_cycle': negative,
    }
    if negative:
        # Shortest paths are undefined when a negative cycle is reachable.
        result['paths'] = None
        result['tour'] = None
        return jsonify(result)

    result['paths'] = [[reconstruct_path(nxt, i, j) for j in range(n)] for i in range(n)]
    tour, length, method = plan_tour(final)
    result['tour'] = None if tour is None or math.isinf(length) else {
        'order': tour,
        'length': int(length) if float(length).is_integer() else round(length, 6),
        'method': method,
        # Expand each hop of the tour into the actual shortest path it travels along.
        'legs': [reconstruct_path(nxt, a, b) for a, b in zip(tour, tour[1:])],
    }
    return jsonify(result)


@app.errorhandler(413)
def too_large(_):
    return jsonify(error="Request body is too large."), 413


if __name__ == '__main__':
    # Never enable the Werkzeug debugger by default: it allows arbitrary code execution.
    app.run(debug=os.getenv('FLASK_DEBUG') == '1')
