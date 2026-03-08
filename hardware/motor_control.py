import time
import RPi.GPIO as GPIO
from config import *

def stop():
    GPIO.output(IN1, False)
    GPIO.output(IN2, False)
    GPIO.output(IN3, False)
    GPIO.output(IN4, False)
    time.sleep(0.05)

def move_forward():

    GPIO.output(IN1, False)
    GPIO.output(IN2, True)
    GPIO.output(IN3, False)
    GPIO.output(IN4, True)

    time.sleep(FORWARD_DURATION)

    stop()

def move_backward():

    GPIO.output(IN1, True)
    GPIO.output(IN2, False)
    GPIO.output(IN3, True)
    GPIO.output(IN4, False)

    time.sleep(FORWARD_DURATION)

    stop()

def turn_left():

    GPIO.output(IN1, False)
    GPIO.output(IN2, True)
    GPIO.output(IN3, True)
    GPIO.output(IN4, False)

    time.sleep(TURN_DURATION_LEFT)

    stop()

def turn_right():

    GPIO.output(IN1, True)
    GPIO.output(IN2, False)
    GPIO.output(IN3, False)
    GPIO.output(IN4, True)

    time.sleep(TURN_DURATION_RIGHT)

    stop()