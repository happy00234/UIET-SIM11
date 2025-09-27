import asyncio
import json
import websockets
from flask import Flask, request, jsonify
import threading
import random
import time
import math
import heapq

app = Flask(__name__)

# --- CORS ---
@app.after_request
def add_cors_headers(resp):
    resp.headers['Access-Control-Allow-Origin'] = '*'
    resp.headers['Access-Control-Allow-Methods'] = 'GET,POST,OPTIONS'
    resp.headers['Access-Control-Allow-Headers'] = 'Content-Type'
    return resp

# ---------------------------
# Globals
# ---------------------------
connected = set()
async_loop = None
collision_count = 0
goal_reached = False
current_obstacles = []
CANVAS_WIDTH = 650
CANVAS_HEIGHT = 600

# Robot/goal parameters
ROBOT_RADIUS = 18.0
GOAL_RADIUS  = 33.0   # adjust if simulator uses a different detection radius

# ---------------------------
# Utilities
# ---------------------------
def corner_to_coords(corner: str, margin=20):
    c = corner.upper()
    x = CANVAS_WIDTH - margin if "E" in c else margin
    y = CANVAS_HEIGHT - margin if ("S" in c or "B" in c) else margin
    if c in ("NE", "EN", "TR"): x, y = (CANVAS_WIDTH - margin, margin)
    if c in ("NW", "WN", "TL"): x, y = (margin, margin)
    if c in ("SE", "ES", "BR"): x, y = (CANVAS_WIDTH - margin, CANVAS_HEIGHT - margin)
    if c in ("SW", "WS", "BL"): x, y = (margin, CANVAS_HEIGHT - margin)
    return {"x": x, "y": y}

def generate_random_obstacles(count=8):
    obstacles = []
    for _ in range(count):
        x = random.randint(50, CANVAS_WIDTH - 50)
        y = random.randint(50, CANVAS_HEIGHT - 50)
        obstacles.append({"x": x, "y": y, "size": 25})
    return obstacles

# ---------------------------
# Visibility-graph helpers
# ---------------------------
def inflate_square(obs, inflate):
    cx, cy, s = float(obs['x']), float(obs['y']), float(obs.get('size', 25))
    half = s/2.0 + inflate
    return [
        (cx - half, cy - half),
        (cx + half, cy - half),
        (cx + half, cy + half),
        (cx - half, cy + half),
    ]

def _ccw(a,b,c):
    return (c[1]-a[1])*(b[0]-a[0]) > (b[1]-a[1])*(c[0]-a[0])

def _seg_inter(a,b,c,d):
    return _ccw(a,c,d) != _ccw(b,c,d) and _ccw(a,b,c) != _ccw(a,b,d)

def seg_intersects_inflated_square(p, q, square_pts):
    minx = min(p[0], q[0]); maxx = max(p[0], q[0])
    miny = min(p[1], q[1]); maxy = max(p[1], q[1])
    sx = [v[0] for v in square_pts]; sy = [v[1] for v in square_pts]
    if maxx < min(sx)-1e-6 or minx > max(sx)+1e-6 or maxy < min(sy)-1e-6 or miny > max(sy)+1e-6:
        return False
    # Slight inward shrink to avoid false positives on tangency
    shrink = 1e-3
    box = [(min(sx)+shrink, min(sy)+shrink),
           (max(sx)-shrink, min(sy)+shrink),
           (max(sx)-shrink, max(sy)-shrink),
           (min(sx)+shrink, max(sy)-shrink)]
    for i in range(4):
        a = box[i]
        b = box[(i+1)%4]
        if _seg_inter(p, q, a, b):
            return True
    # midpoint inside check with original box
    mx = 0.5*(p[0]+q[0]); my = 0.5*(p[1]+q[1])
    if min(sx)-1e-6 <= mx <= max(sx)+1e-6 and min(sy)-1e-6 <= my <= max(sy)+1e-6:
        return True
    return False

def line_of_sight(p, q, inflated_squares):
    if not (0 <= p[0] <= CANVAS_WIDTH and 0 <= p[1] <= CANVAS_HEIGHT and
            0 <= q[0] <= CANVAS_WIDTH and 0 <= q[1] <= CANVAS_HEIGHT):
        return False
    for sq in inflated_squares:
        if seg_intersects_inflated_square(p, q, sq):
            return False
    return True

def dijkstra(nodes, adj, start_idx, goal_idx):
    N = len(nodes)
    dist = [math.inf]*N
    prev = [-1]*N
    dist[start_idx] = 0.0
    pq = [(0.0, start_idx)]
    while pq:
        d,u = heapq.heappop(pq)
        if d != dist[u]: continue
        if u == goal_idx: break
        for v, w in adj[u]:
            nd = d + w
            if nd < dist[v]:
                dist[v] = nd
                prev[v] = u
                heapq.heappush(pq, (nd, v))
    if dist[goal_idx] == math.inf:
        return []
    path = []
    cur = goal_idx
    while cur != -1:
        path.append(nodes[cur])
        cur = prev[cur]
    path.reverse()
    return path

def clip_to_goal_radius(p, q, goal_center, R):
    px, py = p; qx, qy = q; cx, cy = goal_center
    dx, dy = qx - px, qy - py
    fx, fy = px - cx, py - cy
    a = dx*dx + dy*dy
    b = 2*(fx*dx + fy*dy)
    c = fx*fx + fy*fy - R*R
    disc = b*b - 4*a*c
    if disc < 0:
        return q
    disc = math.sqrt(disc)
    t1 = (-b - disc) / (2*a)
    t2 = (-b + disc) / (2*a)
    t_candidates = [t for t in (t1, t2) if 0 <= t <= 1]
    if not t_candidates:
        return q
    t_enter = min(t_candidates)
    return (px + t_enter*dx, py + t_enter*dy)

def collinear(a,b,c,eps=1e-2):
    ax,ay=a; bx,by=b; cx,cy=c
    return abs((bx-ax)*(cy-ay) - (by-ay)*(cx-ax)) < eps

def point_in_square(p, sq):
    xs = [v[0] for v in sq]; ys = [v[1] for v in sq]
    return (min(xs) - 1e-6) <= p[0] <= (max(xs) + 1e-6) and (min(ys) - 1e-6) <= p[1] <= (max(ys) + 1e-6)

def push_out_of_blocks(p, inflated, max_tries=12, step=6.0):
    x,y = p
    for _ in range(max_tries):
        inside = None
        for sq in inflated:
            if point_in_square((x,y), sq):
                inside = sq
                break
        if not inside:
            return (x,y)
        cx = sum(v[0] for v in inside)/4.0; cy = sum(v[1] for v in inside)/4.0
        dx, dy = (x - cx), (y - cy)
        n = math.hypot(dx, dy) or 1.0
        x += step*(dx/n); y += step*(dy/n)
        x = min(max(0, x), CANVAS_WIDTH); y = min(max(0, y), CANVAS_HEIGHT)
    return (x,y)

# ---------------------------
# WebSocket
# ---------------------------
async def ws_handler(websocket, path=None):
    global collision_count, goal_reached
    print("Client connected via WebSocket")
    connected.add(websocket)
    try:
        async for message in websocket:
            try:
                data = json.loads(message)
                if isinstance(data, dict):
                    if data.get("type") == "collision" and data.get("collision"):
                        collision_count += 1
                        print(f"Collision detected! Total collisions: {collision_count}")
                    elif data.get("type") == "goal_reached":
                        goal_reached = True
                        print(f"Goal reached! Robot position: {data.get('robot_position')}")
            except Exception as e:
                print(f"Error processing message: {e}")
            print("Received from simulator:", message)
    except websockets.exceptions.ConnectionClosed:
        print("Client disconnected")
    finally:
        connected.remove(websocket)

def broadcast(msg: dict):
    if not connected:
        return False
    for ws in list(connected):
        try:
            asyncio.run_coroutine_threadsafe(ws.send(json.dumps(msg)), async_loop)
        except Exception as e:
            print(f"Error broadcasting message: {e}")
    return True

# ---------------------------
# Movement Endpoints
# ---------------------------
@app.route('/move', methods=['POST'])
def move():
    global goal_reached
    data = request.get_json()
    if not data or 'x' not in data or 'y' not in data:
        return jsonify({'error': 'Missing parameters. Please provide "x" and "y".'}), 400
    x, y = float(data['x']), float(data['y'])
    goal_reached = False
    msg = {"command": "move", "target": {"x": x, "y": y}}
    if not broadcast(msg):
        return jsonify({'error': 'No connected simulators.'}), 400
    return jsonify({'status': 'move command sent', 'command': msg})

@app.route('/move_rel', methods=['POST'])
def move_rel():
    global goal_reached
    data = request.get_json()
    if not data or 'angle' not in data or 'distance' not in data:
        return jsonify({'error': 'Missing parameters. Please provide "angle" and "distance".'}), 400
    goal_reached = False
    msg = {"command": "move_relative", "angle": float(data['angle']), "distance": float(data['distance'])}
    if not broadcast(msg):
        return jsonify({'error': 'No connected simulators.'}), 400
    return jsonify({'status': 'move relative command sent', 'command': msg})

@app.route('/stop', methods=['POST'])
def stop():
    msg = {"command": "stop"}
    if not broadcast(msg):
        return jsonify({'error': 'No connected simulators.'}), 400
    return jsonify({'status': 'stop command sent', 'command': msg})

# ---------------------------
# Goal Management
# ---------------------------
@app.route('/goal', methods=['POST'])
def set_goal():
    global goal_reached
    data = request.get_json() or {}
    if 'corner' in data:
        pos = corner_to_coords(str(data['corner']))
    elif 'x' in data and 'y' in data:
        pos = {"x": float(data['x']), "y": float(data['y'])}
    else:
        return jsonify({'error': 'Provide {"corner":"NE|NW|SE|SW"} OR {"x":..,"y":..}'}), 400
    goal_reached = False
    msg = {"command": "set_goal", "position": pos}
    if not broadcast(msg):
        return jsonify({'error': 'No connected simulators.'}), 400
    return jsonify({'status': 'goal set', 'goal': pos})

@app.route('/goal/status', methods=['GET'])
def get_goal_status():
    return jsonify({
        'goal_reached': goal_reached,
        'status': 'reached' if goal_reached else 'not_reached'
    })

# ---------------------------
# Obstacles
# ---------------------------
@app.route('/obstacles', methods=['GET'])
def get_obstacles():
    return jsonify({'obstacles': current_obstacles, 'count': len(current_obstacles)})

@app.route('/obstacles/random', methods=['POST'])
def generate_obstacles():
    global current_obstacles
    data = request.get_json() or {}
    count = int(data.get('count', 8))
    obstacles = generate_random_obstacles(count)
    current_obstacles = obstacles
    msg = {"command": "set_obstacles", "obstacles": obstacles}
    if not broadcast(msg):
        return jsonify({'error': 'No connected simulators.'}), 400
    return jsonify({'status': 'random obstacles generated', 'obstacles': obstacles, 'count': len(obstacles)})

@app.route('/obstacles/positions', methods=['POST'])
def set_obstacle_positions():
    global current_obstacles
    data = request.get_json() or {}
    obstacles = data.get('obstacles')
    if not isinstance(obstacles, list) or not obstacles:
        return jsonify({'error': 'Provide "obstacles" as a non-empty list.'}), 400
    norm = []
    for obs in obstacles:
        if not isinstance(obs, dict) or 'x' not in obs or 'y' not in obs:
            return jsonify({'error': 'Each obstacle needs "x" and "y".'}), 400
        norm.append({"x": float(obs['x']), "y": float(obs['y']), "size": float(obs.get('size', 20))})
    current_obstacles = norm
    msg = {"command": "set_obstacles", "obstacles": norm}
    if not broadcast(msg):
        return jsonify({'error': 'No connected simulators.'}), 400
    return jsonify({'status': 'obstacles updated', 'count': len(norm)})

# ---------------------------
# System
# ---------------------------
@app.route('/collisions', methods=['GET'])
def get_collisions():
    return jsonify({'count': collision_count})

@app.route('/reset', methods=['POST'])
def reset():
    global collision_count, goal_reached, current_obstacles
    collision_count = 0
    goal_reached = False
    current_obstacles = []
    if not broadcast({"command": "reset"}):
        return jsonify({'status': 'reset done (no simulators connected)', 'collisions': collision_count, 'goal_reached': goal_reached})
    return jsonify({'status': 'reset broadcast', 'collisions': collision_count, 'goal_reached': goal_reached})

@app.route('/status', methods=['GET'])
def get_status():
    return jsonify({
        'connected_simulators': len(connected),
        'collision_count': collision_count,
        'goal_reached': goal_reached,
        'canvas_width': CANVAS_WIDTH,
        'canvas_height': CANVAS_HEIGHT
    })

# ---------------------------
# Planner: Visibility Graph on Inflated Obstacles
# ---------------------------
@app.route('/plan', methods=['POST'])
def plan():
    try:
        data = request.get_json() or {}
        if 'start' not in data or 'goal' not in data:
            return jsonify({'error': 'Provide start and goal with x,y'}), 400
        start = (float(data['start']['x']), float(data['start']['y']))
        goal  = (float(data['goal']['x']),  float(data['goal']['y']))

        inflated = [inflate_square(obs, ROBOT_RADIUS) for obs in current_obstacles]
        start = push_out_of_blocks(start, inflated)
        goal  = push_out_of_blocks(goal, inflated)

        canvas_corners = [(0,0),(CANVAS_WIDTH,0),(CANVAS_WIDTH,CANVAS_HEIGHT),(0,CANVAS_HEIGHT)]
        nodes = [start, goal] + canvas_corners
        for sq in inflated:
            nodes.extend(sq)

        n = len(nodes)
        adj = [[] for _ in range(n)]
        for i in range(n):
            for j in range(i+1, n):
                if line_of_sight(nodes[i], nodes[j], inflated):
                    w = math.hypot(nodes[i][0]-nodes[j][0], nodes[i][1]-nodes[j][1])
                    adj[i].append((j, w))
                    adj[j].append((i, w))

        path = dijkstra(nodes, adj, 0, 1)
        if not path:
            return jsonify({'waypoints': [], 'count': 0})

        # Robust goal clipping with stronger inward bias (3 px)
        if len(path) >= 2:
            p, q = path[-2], path[-1]
            q_clip = clip_to_goal_radius(p, q, goal, GOAL_RADIUS)
            if math.hypot(q[0]-goal[0], q[1]-goal[1]) <= GOAL_RADIUS + 1e-6:
                q_clip = q
            dx, dy = q_clip[0]-p[0], q_clip[1]-p[1]
            nlen = math.hypot(dx, dy) or 1.0
            q_clip = (q_clip[0] + 3.0*dx/nlen, q_clip[1] + 3.0*dy/nlen)
            path[-1] = q_clip

        smooth = []
        for p in path:
            if len(smooth) < 2:
                smooth.append(p); continue
            if collinear(smooth[-2], smooth[-1], p):
                smooth[-1] = p
            else:
                smooth.append(p)

        waypoints = [{'x': float(x), 'y': float(y)} for (x,y) in smooth]
        return jsonify({'waypoints': waypoints, 'count': len(waypoints)})

    except Exception as e:
        return jsonify({'error': str(e)}), 500

# ---------------------------
# Flask thread + WebSocket loop
# ---------------------------
def start_flask():
    print("Routes:", sorted([f"{r.rule} {','.join(sorted(r.methods))}" for r in app.url_map.iter_rules()]))
    print("Starting Flask server on http://localhost:5001")
    app.run(host='0.0.0.0', port=5001, debug=False, use_reloader=False)

async def main():
    global async_loop
    async_loop = asyncio.get_running_loop()
    ws_server = await websockets.serve(ws_handler, "localhost", 8080)
    print("WebSocket server started on ws://localhost:8080")
    await ws_server.wait_closed()

if __name__ == "__main__":
    print("🚀 Starting 2D Robot Server...")
    print("Flask server will run on: http://localhost:5001")
    print("WebSocket server will run on: ws://localhost:8080")
    print("Press Ctrl+C to stop")
    flask_thread = threading.Thread(target=start_flask, daemon=True)
    flask_thread.start()
    time.sleep(1)
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n🛑 Server stopped by user")
