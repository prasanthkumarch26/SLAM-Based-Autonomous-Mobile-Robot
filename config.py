import numpy as np
import collections

# GPIO Pins (Using BCM numbering)
TRIG = 23 # Ultrasonic Trigger pin
ECHO = 24 # Ultrasonic Echo pin
IN1 = 17  # Motor Front - Input 1
IN2 = 27  # Motor Front - Input 2
IN3 = 5   # Motor Right - Input 3
IN4 = 6   # Motor Right - Input 4

# Map
CELL_SIZE_CM = 10.0
ROOM_SIZE_CM = 500
GRID_SIZE = int(ROOM_SIZE_CM // CELL_SIZE_CM)

# Obstacle
OBSTACLE_THRESHOLD_CM = 30.0

# Motor Calibration
FORWARD_DURATION = 0.15
TURN_DURATION_RIGHT = 0.30
TURN_DURATION_LEFT = 0.30

# Robot Orientation
NORTH = 0
EAST = 1
SOUTH = 2
WEST = 3

orientations = ['N','E','S','W']

# Grid States
FREE = 0
START = 1
GOAL = 2
PATH = 3
OBSTACLE = -1

# Camera Parameters

camera_active = False
picam2 = None

# Camera resolution
IMG_WIDTH = 640
IMG_HEIGHT = 480

# Focal length in pixels (adjust based on camera/lens)
FX = 450.0
FY = 450.0

# Principal point (image center)
CX = IMG_WIDTH / 2
CY = IMG_HEIGHT / 2

# Camera intrinsic matrix
CAM_MATRIX = np.array([[FX, 0, CX],
                       [0, FY, CY],
                       [0, 0, 1]])

# Distortion coefficients (assuming none for simplicity)
DIST_COEFFS = np.zeros((4, 1))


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

