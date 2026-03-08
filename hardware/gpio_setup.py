import RPi.GPIO as GPIO
from config import *
import sys

def init_gpio():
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

def cleanup_gpio():
    GPIO.cleanup()
