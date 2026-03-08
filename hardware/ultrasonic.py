import time
import RPi.GPIO as GPIO

def measure_distance(trig_pin, echo_pin):
    try:
        GPIO.output(trig_pin, False); time.sleep(0.02)
        GPIO.output(trig_pin, True); time.sleep(0.00001); GPIO.output(trig_pin, False)
        pulse_start_time = time.time(); timeout_start = pulse_start_time + 0.1
        while GPIO.input(echo_pin) == 0:
            pulse_start_time = time.time()
            if pulse_start_time > timeout_start: return None
        pulse_end_time = pulse_start_time; timeout_end = pulse_end_time + 0.1
        while GPIO.input(echo_pin) == 1:
            pulse_end_time = time.time()
            if pulse_end_time > timeout_end: return None
        pulse_duration = pulse_end_time - pulse_start_time
        distance = (pulse_duration * 34300) / 2
        return round(distance, 2) if distance > 0 else None
    except Exception: return None