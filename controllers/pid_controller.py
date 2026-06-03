"""
pid_controller.py

Simple PID controller for longitudinal speed control.
"""


class PIDSpeedController:
    def __init__(self, kp=0.45, ki=0.03, kd=0.10, dt=0.05):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.dt = dt

        self.integral = 0.0
        self.previous_error = 0.0

    def reset(self):
        self.integral = 0.0
        self.previous_error = 0.0

    def run_step(self, target_speed_kmh, current_speed_kmh):
        error = target_speed_kmh - current_speed_kmh

        self.integral += error * self.dt
        derivative = (error - self.previous_error) / self.dt
        self.previous_error = error

        control_value = (
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        if control_value >= 0.0:
            throttle = min(control_value / 100.0, 0.65)
            brake = 0.0
        else:
            throttle = 0.0
            brake = min(abs(control_value) / 100.0, 0.6)

        return throttle, brake
