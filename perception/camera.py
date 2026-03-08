from picamera2 import Picamera2
import cv2
from config import *

def init_camera():
    try:
        picam2 = Picamera2()
        preview_config = picam2.create_preview_configuration(main={"size": (IMG_WIDTH, IMG_HEIGHT), "format": "RGB888"})
        picam2.configure(preview_config)
        picam2.start()
        print("Camera initialized successfully.")
        camera_active = True
    except Exception as e:
        print(f"Error initializing camera: {e}. Camera disabled.")

def capture_frame(cam):
    frame = cam.capture_array()
    return cv2.flip(frame, -1)

orb = cv2.ORB_create(nfeatures=500) # Limit features for performance