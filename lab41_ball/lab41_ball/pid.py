class PID:
    def __init__(self, kp, ki, kd, limit):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.limit = limit
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.last_error = None

    def update(self, desired, actual, dt):
        error = desired - actual
        if dt <= 0:
            self.last_error = error
            return 0.0
        self.integral += error * dt
        derivative = 0.0 if self.last_error is None else (error - self.last_error) / dt
        self.last_error = error
        control = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(-self.limit, min(self.limit, control))
