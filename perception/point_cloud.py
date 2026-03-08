from config import *

def generate_points(keypoints, depth):
    points = []
    for kp in keypoints:
        u, v = kp.pt
        X = (u - CX) * depth / FX
        Y = (v - CY) * depth / FY
        Z = depth
        points.append((X, Y, Z))
    return points
