class PID:
    def __init__(self, kp, ki, kd, out_min=-1.0, out_max=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.integral = 0.0
        self.prev_error = 0.0

    def update(self, setpoint, measurement, dt):
        error = setpoint - measurement
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        self.prev_error = error

        new_integral = self.integral + error * dt
        out = self.kp * error + self.ki * new_integral + self.kd * derivative
        sat = max(self.out_min, min(self.out_max, out))

        # anti-windup: stop integrasi saat jenuh dan error masih mendorong ke arah jenuh
        if sat == out or (out > self.out_max and error < 0) or (out < self.out_min and error > 0):
            self.integral = new_integral
        return sat
