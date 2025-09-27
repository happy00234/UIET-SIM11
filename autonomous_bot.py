import time
import requests

API = "http://localhost:5001"

def log(msg):
    print(f"[AI BOT] {msg}")

def req(method, path, json=None, timeout=8):
    url = f"{API}{path}"
    if method == "GET":
        r = requests.get(url, timeout=timeout)
    else:
        r = requests.post(url, json=json or {}, timeout=timeout)
    if not r.ok:
        raise RuntimeError(f"{method} {path} HTTP {r.status_code}: {r.text[:200]}")
    return r.json()

def reset_system():
    try:
        req("POST", "/reset")
        log("System reset")
    except Exception as e:
        log(f"Reset failed: {e}")

def set_random_obstacles(count=8):
    j = req("POST", "/obstacles/random", {"count": int(count)})
    c = j.get("count", len(j.get("obstacles", [])))
    log(f"Random obstacles set: {c}")

def set_goal(x, y):
    req("POST", "/goal", {"x": float(x), "y": float(y)})
    log(f"Goal set to ({int(x)},{int(y)})")

def plan_optimal(start, goal):
    j = req("POST", "/plan", {"start": {"x": float(start[0]), "y": float(start[1])},
                              "goal":  {"x": float(goal[0]),  "y": float(goal[1])}})
    wps = j.get("waypoints", [])
    log(f"Planned {len(wps)} waypoints")
    return wps

def move_to(x, y):
    req("POST", "/move", {"x": float(x), "y": float(y)})

def goal_reached():
    try:
        j = req("GET", "/goal/status")
        return bool(j.get("goal_reached", False))
    except:
        return False

def run_once(start=(320,300), goal=(550,80), obstacle_count=8, delay_ms=100):
    log("Starting autonomous optimal run")
    reset_system()
    set_random_obstacles(obstacle_count)
    set_goal(goal[0], goal[1])
    waypoints = plan_optimal(start, goal)
    if not waypoints:
        log("No path returned by /plan; aborting")
        return
    sent = 0
    for w in waypoints:
        # Pre-send early stop in case we've already crossed the disk
        if goal_reached():
            log("🎯 Goal reached (pre-send check)")
            return
        move_to(w["x"], w["y"])
        sent += 1
        time.sleep(delay_ms/1000.0)
        # Early stop if the simulator already reported goal reached
        if goal_reached():
            log("🎯 Goal reached (early stop)")
            return
    log(f"Streamed {sent}/{len(waypoints)} waypoints")
    # Tight confirmation: check quickly up to 2 seconds
    for _ in range(20):
        if goal_reached():
            log("🎯 Goal reached")
            return
        time.sleep(0.1)
    log("Goal not confirmed within timeout")

if __name__ == "__main__":
    print("🚀 AI Bot: Optimal path runner using environment routes")
    print("Make sure server.py is running and simulator.html is open and connected")
    print("-"*60)
    run_once(start=(320,300), goal=(550,80), obstacle_count=12)
