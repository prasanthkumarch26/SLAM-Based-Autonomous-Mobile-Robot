# import math
# from mpl_toolkits.mplot3d import Axes3D
import RPi.GPIO as GPIO
import time
import numpy as np
import heapq
from picamera2 import Picamera2
import cv2
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import sys
import collections

# --- Configuration ---
# GPIO Pins (Using BCM numbering)
TRIG = 23 # Ultrasonic Trigger pin
ECHO = 24 # Ultrasonic Echo pin
IN1 = 17  # Motor Front - Input 1
IN2 = 27  # Motor Front - Input 2
IN3 = 5   # Motor Right - Input 3
IN4 = 6   # Motor Right - Input 4

# Map Configuration
CELL_SIZE_CM = 10.0
ROOM_SIZE_CM = 500
GRID_SIZE = int(ROOM_SIZE_CM // CELL_SIZE_CM)

# Obstacle Detection
OBSTACLE_THRESHOLD_CM = 30.0

# --- IMPORTANT: Motor Calibration ---
FORWARD_DURATION = 0.15 # Time (seconds) needed to move forward ~CELL_SIZE_CM
TURN_DURATION_RIGHT = 0.30
TURN_DURATION_LEFT = 0.30 

# Robot Constants & State Representation
NORTH = 0; EAST = 1; SOUTH = 2; WEST = 3
orientations = ['N', 'E', 'S', 'W']

# Grid Cell States / Values used in the numpy array
FREE = 0; START = 1; GOAL = 2; PATH = 3; OBSTACLE = -1

# --- Global State Variables ---
grid = np.zeros((GRID_SIZE, GRID_SIZE), dtype=int)
robot_pos = (GRID_SIZE // 2, GRID_SIZE // 2)
robot_orientation = NORTH
goal_pos = None
current_path = []
obstacle_mode = {"active": False}
last_obstacle_check_time = 0.0
obstacle_check_interval = 0.15
running = True

# --- Point Cloud Visualization ---
point_cloud_history = collections.deque(maxlen=500) # Store recent 3D points
max_point_cloud_points = 500 # Limit number of points displayed for performance

# --- GPIO Setup ---
try:
    GPIO.setwarnings(False)
    GPIO.setmode(GPIO.BCM)
    GPIO.setup(TRIG, GPIO.OUT)
    GPIO.setup(ECHO, GPIO.IN)
    GPIO.setup([IN1, IN2, IN3, IN4], GPIO.OUT)
    GPIO.output([IN1, IN2, IN3, IN4], False)
    print("GPIO Initialized.")
except Exception as e:
    print(f"Error initializing GPIO: {e}"); sys.exit(1)

# --- Camera Setup ---
camera_active = False
picam2 = None
# Camera resolution
IMG_WIDTH, IMG_HEIGHT = 640, 480
try:
    picam2 = Picamera2()
    preview_config = picam2.create_preview_configuration(main={"size": (IMG_WIDTH, IMG_HEIGHT), "format": "RGB888"})
    picam2.configure(preview_config)
    picam2.start()
    print("Camera initialized successfully.")
    camera_active = True
except Exception as e:
    print(f"Error initializing camera: {e}. Camera disabled.")

# --- ASSUMED Camera Intrinsics ---
# Focal length in pixels (adjust based on camera/lens)
FX = 450.0 # This might need adjustment if IMG_WIDTH/HEIGHT changes significantly
FY = 450.0 # This might need adjustment if IMG_WIDTH/HEIGHT changes significantly
# Principal point (image center)
CX = IMG_WIDTH / 2.0
CY = IMG_HEIGHT / 2.0
# Camera intrinsic matrix
CAM_MATRIX = np.array([[FX, 0, CX],
                       [0, FY, CY],
                       [0, 0, 1]])
# Distortion coefficients (assuming none for simplicity)
DIST_COEFFS = np.zeros((4, 1))

# --- ORB Detector ---
orb = cv2.ORB_create(nfeatures=500) # Limit features for performance


# --- Matplotlib Setup ---
# -- Figure 1: 2D Grid Map --
color_map_list = ['#FFFFFF', '#FF0000', '#00FF00', '#0000FF', '#000000']
cmap = ListedColormap(color_map_list)
color_map_indices = {OBSTACLE: 4, FREE: 0, START: 1, GOAL: 2, PATH: 3}
fig_map, ax_map = plt.subplots(figsize=(7, 7))
grid[robot_pos[1], robot_pos[0]] = START

def get_color_grid_data(current_grid_state):
    color_data = np.zeros_like(current_grid_state, dtype=float)
    for r in range(GRID_SIZE):
        for c in range(GRID_SIZE):
            color_index = color_map_indices.get(current_grid_state[r, c], color_map_indices[FREE])
            color_data[r, c] = color_index
    return color_data
im_map = ax_map.imshow(get_color_grid_data(grid), cmap=cmap, origin='lower',
                       vmin=0, vmax=len(color_map_list)-1, interpolation='nearest')
ax_map.set_xticks(np.arange(-0.5, GRID_SIZE, 1), minor=True)
ax_map.set_yticks(np.arange(-0.5, GRID_SIZE, 1), minor=True)
ax_map.grid(which='minor', color='gray', linestyle='-', linewidth=0.5)
ax_map.tick_params(which='both', bottom=False, left=False, labelbottom=False, labelleft=False)
ax_map.set_title("2D Grid Map | Click to Set Goal | 'O' Toggle")


# -- Figure 2: 3D Point Cloud Simulation --
fig_pc = plt.figure(figsize=(5, 5))
ax_pc = fig_pc.add_subplot(111, projection='3d')
pc_scatter = None # Placeholder for the scatter plot object

def setup_point_cloud_plot():
    """Sets up the axes labels and limits for the 3D plot."""
    ax_pc.set_xlabel("X (Cam Right)")
    ax_pc.set_ylabel("Y (Cam Down)")
    ax_pc.set_zlabel("Z (Cam Fwd)")
    ax_pc.set_title("Sparse Point Cloud Sim (Camera Frame)")
    ax_pc.set_xlim(-100, 100)
    ax_pc.set_ylim(-100, 100)
    ax_pc.set_zlim(0, ROOM_SIZE_CM)
setup_point_cloud_plot()



# --- Sensor Function ---
def measure_distance(trig_pin, echo_pin):
    try:
        GPIO.output(trig_pin, False); time.sleep(0.02)
        GPIO.output(trig_pin, True); time.sleep(0.00001); GPIO.output(trig_pin, False)
        pulse_start_time = time.time(); timeout_start = pulse_start_time + 0.1
        while GPIO.input(echo_pin) == 0:
            pulse_start_time = time.time()
            if pulse_start_time > timeout_start: return None
        pulse_end_time = pulse_start_time; timeout_end = pulse_end_time + 0.1
        while GPIO.input(echo_pin) == 1:
            pulse_end_time = time.time()
            if pulse_end_time > timeout_end: return None
        pulse_duration = pulse_end_time - pulse_start_time
        distance = (pulse_duration * 34300) / 2
        return round(distance, 2) if distance > 0 else None
    except Exception: return None


# --- Motor Control Functions ---
def move_forward():
    GPIO.output(IN1, False)
    GPIO.output(IN2, True)
    GPIO.output(IN3, False)
    GPIO.output(IN4, True)
    time.sleep(FORWARD_DURATION)
    stop()

def move_backward():
    GPIO.output(IN1, True)
    GPIO.output(IN2, False)
    GPIO.output(IN3, True)
    GPIO.output(IN4, False)
    time.sleep(FORWARD_DURATION)
    stop()

def turn_right():
    GPIO.output(IN1, True)
    GPIO.output(IN2, False)
    GPIO.output(IN3, False)
    GPIO.output(IN4, True)
    time.sleep(TURN_DURATION_RIGHT)
    stop()

def turn_left():
    GPIO.output(IN1, False)
    GPIO.output(IN2, True)
    GPIO.output(IN3, True)
    GPIO.output(IN4, False)
    time.sleep(TURN_DURATION_LEFT)
    stop()

def stop():
    GPIO.output(IN1, False)
    GPIO.output(IN2, False)
    GPIO.output(IN3, False)
    GPIO.output(IN4, False)
    time.sleep(0.05)


# --- A* Path Planning (Same as before) ---
def heuristic(a, b): return abs(a[0] - b[0]) + abs(a[1] - b[1])


def is_valid(pos): x, y = pos; return 0 <= x < GRID_SIZE and 0 <= y < GRID_SIZE


def get_neighbors(pos):
    x, y = pos; neighbors = [];
    for dx, dy in [(0, 1), (1, 0), (0, -1), (-1, 0)]: # N, E, S, W
        neighbor_pos = (x + dx, y + dy)
        if is_valid(neighbor_pos): neighbors.append(neighbor_pos)
    return neighbors


def astar(current_grid_state, start_pos, goal_pos_target):
    if not is_valid(start_pos) or not is_valid(goal_pos_target): return None
    if current_grid_state[start_pos[1], start_pos[0]] == OBSTACLE: return None
    if current_grid_state[goal_pos_target[1], goal_pos_target[0]] == OBSTACLE: return None
    open_set = []; heapq.heappush(open_set, (heuristic(start_pos, goal_pos_target), 0, start_pos))
    came_from = {start_pos: None}
    g_score = {(c, r): float('inf') for r in range(GRID_SIZE) for c in range(GRID_SIZE)}
    g_score[start_pos] = 0
    while open_set:
        _, current_g, current_pos = heapq.heappop(open_set)
        if current_pos == goal_pos_target:
            path = []; temp = current_pos
            while temp is not None: path.append(temp); temp = came_from[temp]
            return path[::-1]
        for neighbor_pos in get_neighbors(current_pos):
            nx, ny = neighbor_pos
            if current_grid_state[ny, nx] != OBSTACLE:
                tentative_g_score = current_g + 1
                if tentative_g_score < g_score.get(neighbor_pos, float('inf')):
                    came_from[neighbor_pos] = current_pos; g_score[neighbor_pos] = tentative_g_score
                    f_score = tentative_g_score + heuristic(neighbor_pos, goal_pos_target)
                    is_in_open_set = any(item[2] == neighbor_pos for item in open_set)
                    if not is_in_open_set: heapq.heappush(open_set, (f_score, tentative_g_score, neighbor_pos))
    return None



# --- Helper Functions ---
def get_required_turn(current_orientation, target_pos, current_pos):
    if target_pos == current_pos: return None
    dx = target_pos[0] - current_pos[0]; dy = target_pos[1] - current_pos[1]
    if dx == 0 and dy > 0: target_orientation = NORTH
    elif dx > 0 and dy == 0: target_orientation = EAST
    elif dx == 0 and dy < 0: target_orientation = SOUTH
    elif dx < 0 and dy == 0: target_orientation = WEST
    else: return None
    turn = (target_orientation - current_orientation + 4) % 4
    if turn == 1: return 'right'
    if turn == 3: return 'left'
    if turn == 2: return '180'
    return None

def update_map_display():
    """Updates the 2D Matplotlib map plot."""
    global grid, im_map, fig_map
    color_data = get_color_grid_data(grid)
    im_map.set_data(color_data)
    try: fig_map.canvas.draw_idle()
    except Exception: pass

def update_point_cloud_display():
    """Updates the 3D Matplotlib point cloud plot."""
    global point_cloud_history, ax_pc, fig_pc, pc_scatter
    if not point_cloud_history:
        if pc_scatter is not None:
            pc_scatter.remove()
            pc_scatter = None
        try: fig_pc.canvas.draw_idle()
        except Exception: pass
        return
    points = np.array(list(point_cloud_history))
    if pc_scatter is not None:
        pc_scatter.remove()
        pc_scatter = None
    pc_scatter = ax_pc.scatter(points[:, 0], points[:, 2], -points[:, 1],
                                c='blue', marker='.', s=5)
    try: fig_pc.canvas.draw_idle()
    except Exception: pass


# --- Core Robot Logic Step ---
def robot_update_step():
    """Function called periodically by the Matplotlib timer."""
    global robot_pos, robot_orientation, grid, current_path, goal_pos, running
    global last_obstacle_check_time, point_cloud_history

    if not running: return

    map_display_needs_update = False
    point_cloud_needs_update = False

    # --- 1. Sensor Readings & Camera ---
    current_frame = None
    if camera_active:
        try:
            current_frame = picam2.capture_array()
            current_frame = cv2.flip(current_frame, -1)
            # current_frame = cv2.flip(current_frame, 1)
            cv2.imshow("Pi Camera", current_frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                print("Quit key pressed in Camera window."); running = False; plt.close(fig_map); plt.close(fig_pc); return
        except Exception as e:
            print(f"Error capturing frame: {e}")

    distance_cm = measure_distance(TRIG, ECHO)

    # --- 2. Point Cloud Generation ---
    if current_frame is not None and distance_cm is not None and distance_cm < ROOM_SIZE_CM:
        try:
            frame_gray = cv2.cvtColor(current_frame, cv2.COLOR_RGB2GRAY)
            keypoints = orb.detect(frame_gray, None)
            center_region_width = IMG_WIDTH / 3
            center_min_x = (IMG_WIDTH / 2) - (center_region_width / 2)
            center_max_x = (IMG_WIDTH / 2) + (center_region_width / 2)
            central_keypoints_2d = []
            for kp in keypoints:
                u, v = kp.pt
                if center_min_x <= u <= center_max_x:
                    central_keypoints_2d.append((u, v))
            if central_keypoints_2d:
                Z = distance_cm
                new_points_3d = []
                for u, v in central_keypoints_2d:
                    X = (u - CX) * Z / FX
                    Y = (v - CY) * Z / FY
                    new_points_3d.append((X, Y, Z))
                point_cloud_history.extend(new_points_3d)
                point_cloud_needs_update = True
        except Exception as e:
            print(f"Error during ORB/PointCloud processing: {e}")

    # --- 3. Obstacle Detection & Map Update (Ultrasonic) ---
    current_time = time.time()
    if distance_cm is not None and current_time - last_obstacle_check_time > obstacle_check_interval:
        if distance_cm < OBSTACLE_THRESHOLD_CM :
            dx, dy = 0, 0
            if robot_orientation == NORTH: dy = 1
            elif robot_orientation == EAST: dx = 1
            elif robot_orientation == SOUTH: dy = -1
            elif robot_orientation == WEST: dx = -1
            obstacle_cell = (robot_pos[0] + dx, robot_pos[1] + dy)
            if is_valid(obstacle_cell):
                ox, oy = obstacle_cell
                if grid[oy, ox] == FREE:
                    grid[oy, ox] = OBSTACLE
                    map_display_needs_update = True
                    path_nodes = [tuple(p) for p in current_path]
                    if obstacle_cell in path_nodes:
                        print("Sensor obstacle blocks path. Clearing.")
                        grid[grid == PATH] = FREE; current_path = []; stop()
        last_obstacle_check_time = current_time

    # --- 4. Path Planning ---
    if goal_pos is not None and not current_path:
        # print(f"Planning path from {robot_pos} to {goal_pos}...") # Less verbose
        grid[grid == PATH] = FREE
        grid[robot_pos[1], robot_pos[0]] = START
        if is_valid(goal_pos) and grid[goal_pos[1], goal_pos[0]] != OBSTACLE: grid[goal_pos[1], goal_pos[0]] = GOAL
        else: goal_pos = None
        if goal_pos:
            path = astar(grid, robot_pos, goal_pos)
            if path:
                current_path = path[1:]
                # print(f"Path found ({len(current_path)} steps).") # Less verbose
                for p_x, p_y in current_path:
                    if grid[p_y, p_x] == FREE: grid[p_y, p_x] = PATH
                map_display_needs_update = True
            else:
                # print("No path found. Robot stopping.") # Less verbose
                if is_valid(goal_pos) and grid[goal_pos[1], goal_pos[0]] == GOAL: grid[goal_pos[1], goal_pos[0]] = FREE
                goal_pos = None; stop(); map_display_needs_update = True

    # --- 5. Movement Execution ---
    if current_path:
        next_pos = current_path[0]
        turn_needed = get_required_turn(robot_orientation, next_pos, robot_pos)
        if turn_needed:
            if turn_needed == 'left': turn_left(); robot_orientation = (robot_orientation - 1 + 4) % 4
            elif turn_needed == 'right': turn_right(); robot_orientation = (robot_orientation + 1) % 4
            elif turn_needed == '180': turn_right(); robot_orientation = (robot_orientation + 1) % 4; time.sleep(0.1); turn_right(); robot_orientation = (robot_orientation + 1) % 4
            time.sleep(0.1)
        else:
            dist_before_move = measure_distance(TRIG, ECHO)
            obstacle_immediately_in_front = False
            if dist_before_move is not None and dist_before_move < OBSTACLE_THRESHOLD_CM:
                dx, dy = 0, 0
                if robot_orientation == NORTH: dy = 1
                elif robot_orientation == EAST: dx = 1
                elif robot_orientation == SOUTH: dy = -1
                elif robot_orientation == WEST: dx = -1
                front_cell = (robot_pos[0] + dx, robot_pos[1] + dy)
                if is_valid(front_cell) and front_cell == next_pos:
                     # print(f"Immediate obstacle ({dist_before_move:.1f} cm). Replanning.") # Less verbose
                     if grid[front_cell[1], front_cell[0]] != OBSTACLE: grid[front_cell[1], front_cell[0]] = OBSTACLE; map_display_needs_update = True
                     grid[grid == PATH] = FREE; current_path = []; stop()
                     obstacle_immediately_in_front = True
            if not turn_needed and not obstacle_immediately_in_front:
                grid[robot_pos[1], robot_pos[0]] = FREE
                move_forward()
                robot_pos = next_pos
                grid[robot_pos[1], robot_pos[0]] = START
                current_path.pop(0)
                map_display_needs_update = True
                if not current_path:
                    print("Goal Reached!")
                    goal_pos = None; stop()

    # --- 6. Update GUI Displays ---
    if map_display_needs_update: update_map_display()
    if point_cloud_needs_update: update_point_cloud_display()

# --- GUI Event Handlers (for 2D Map Window) ---
def on_click_map(event):
    global goal_pos, grid, current_path, obstacle_mode
    if event.inaxes != ax_map: return
    if not fig_map.canvas.widgetlock.available(event.inaxes): return
    x, y = int(event.xdata + 0.5), int(event.ydata + 0.5)
    if not is_valid((x, y)): return
    clicked_pos = (x, y)
    if obstacle_mode["active"]:
        if clicked_pos == robot_pos or clicked_pos == goal_pos: return
        if grid[y, x] == OBSTACLE: grid[y, x] = FREE
        elif grid[y,x] == FREE: grid[y, x] = OBSTACLE
        else: return
        path_nodes = [tuple(p) for p in current_path]
        if clicked_pos in path_nodes: print("Manual obstacle blocks path."); grid[grid == PATH] = FREE; current_path = []; stop()
        update_map_display()
    else:
        if clicked_pos == robot_pos or grid[y, x] == OBSTACLE: return
        if goal_pos is not None and is_valid(goal_pos):
             if grid[goal_pos[1], goal_pos[0]] == GOAL: grid[goal_pos[1], goal_pos[0]] = FREE
        grid[grid == PATH] = FREE
        goal_pos = clicked_pos
        grid[y, x] = GOAL
        current_path = []; stop()
        update_map_display()

def on_key_map(event):
    global obstacle_mode, fig_map
    if event.key is None: return
    if event.key.lower() == 'o':
        obstacle_mode["active"] = not obstacle_mode["active"]
        mode_str = "ON" if obstacle_mode["active"] else "OFF"
        # print(f"Obstacle Toggle Mode: {mode_str}") # Less verbose
        title_prefix = "OBSTACLE MODE" if obstacle_mode["active"] else "Set Goal Mode"
        ax_map.set_title(f"2D Grid Map | {title_prefix} | 'O' Toggle")
        try: fig_map.canvas.draw_idle()
        except Exception: pass

def on_close(event):
    global running
    # print(f"Plot window closed ({event.canvas.figure == fig_map and 'Map' or 'PointCloud'}).") # Less verbose
    running = False
    try: plt.close(fig_map)
    except Exception: pass
    try: plt.close(fig_pc)
    except Exception: pass

# Connect events
fig_map.canvas.mpl_connect('button_press_event', on_click_map)
fig_map.canvas.mpl_connect('key_press_event', on_key_map)
fig_map.canvas.mpl_connect('close_event', on_close)
fig_pc.canvas.mpl_connect('close_event', on_close)

# --- Timer Setup ---
timer_interval = 200
timer_map = fig_map.canvas.new_timer(interval=timer_interval)
timer_map.add_callback(robot_update_step)
timer_map.start()
print(f"Robot update timer started ({timer_interval}ms interval).")
print("--- Robot Ready ---")


