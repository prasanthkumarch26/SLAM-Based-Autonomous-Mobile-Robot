from config import *
import cv2
from hardware.ultrasonic import measure_distance
from hardware.motor_control import *
from utils.helper import *
from navigation.astar import astar
from visualization.setup import *
from perception.camera import *
import time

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