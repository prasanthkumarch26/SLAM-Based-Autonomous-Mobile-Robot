from config import *
from visualization.setup import get_color_grid_data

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


def is_valid(pos): x, y = pos; return 0 <= x < GRID_SIZE and 0 <= y < GRID_SIZE


def get_neighbors(pos):
    x, y = pos; neighbors = [];
    for dx, dy in [(0, 1), (1, 0), (0, -1), (-1, 0)]: # N, E, S, W
        neighbor_pos = (x + dx, y + dy)
        if is_valid(neighbor_pos): neighbors.append(neighbor_pos)
    return neighbors
