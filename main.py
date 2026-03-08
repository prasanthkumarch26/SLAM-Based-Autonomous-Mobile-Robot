from hardware.gpio_setup import cleanup_gpio
from control.logic import robot_update_step
from hardware.motor_control import stop
from visualization.setup import *
import time
import cv2

def main():
    # --- Timer Setup ---
    timer_interval = 200
    timer_map = fig_map.canvas.new_timer(interval=timer_interval)
    timer_map.add_callback(robot_update_step)
    timer_map.start()
    print(f"Robot update timer started ({timer_interval}ms interval).")
    print("--- Robot Ready ---")
    

if __name__ == "__main__":
    # --- Main Execution ---
    try:
        plt.show()
    finally:
        print("Exiting program. Cleaning up...")
        running = False; time.sleep(0.3)
        print("Stopping motors..."); stop()
        print("Cleaning up GPIO...")
        cleanup_gpio
        if camera_active and picam2:
            print("Stopping camera...");
            try: picam2.stop()
            except Exception: pass
        print("Closing OpenCV windows..."); cv2.destroyAllWindows()
        print("Cleanup complete. Goodbye!")
