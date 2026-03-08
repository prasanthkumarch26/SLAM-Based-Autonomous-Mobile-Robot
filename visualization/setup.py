from config import *
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap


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
