import heapq
from config import *
from utils.helper import is_valid, get_neighbors

def heuristic(a, b): return abs(a[0] - b[0]) + abs(a[1] - b[1])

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