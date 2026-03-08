from config import *
from setup import *
from utils.helper import is_valid, update_map_display
from hardware.motor_control import stop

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