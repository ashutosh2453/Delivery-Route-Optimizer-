from flask import Flask, render_template, request, jsonify
import copy

app = Flask(__name__)

@app.route('/')
def index():
    return render_template('index.html')

@app.route('/calculate', methods=['POST'])
def calculate():
    data = request.json
    matrix = data.get('matrix')
    n = len(matrix)
    
    # distance matrix
    dist = []
    # parse matrix and replace nulls or string "INF" with float('inf')
    for i in range(n):
        row = []
        for j in range(n):
            val = matrix[i][j]
            if val is None or val == "" or str(val).upper() == "INF":
                row.append(float('inf'))
            else:
                row.append(float(val))
        dist.append(row)
        
    steps = []
    # Save the initial state
    steps.append({"k": -1, "matrix": [[v if v != float('inf') else "INF" for v in row] for row in dist]})
    
    for k in range(n):
        for i in range(n):
            for j in range(n):
                if dist[i][k] != float('inf') and dist[k][j] != float('inf'):
                    dist[i][j] = min(dist[i][j], dist[i][k] + dist[k][j])
        
        # Save intermediate state
        current_matrix = [[v if v != float('inf') else "INF" for v in row] for row in dist]
        steps.append({"k": k, "matrix": current_matrix})
                
    result = {
        'steps': steps,
        'final_matrix': steps[-1]['matrix']
    }
    
    return jsonify(result)

if __name__ == '__main__':
    app.run(debug=True)
