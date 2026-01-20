class PID:
    def __init__(self, kp, ki, kd, integral_limit=None, output_limit=None):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_limit = integral_limit
        self.output_limit = output_limit
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_error = None

    def step(self, error, dt):
        if dt <= 0:
            dt = 1e-6

        self.integral += error * dt

        if self.integral_limit is not None:
            lim = float(self.integral_limit)
            if self.integral > lim:
                self.integral = lim
            if self.integral < -lim:
                self.integral = -lim

        if self.prev_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.prev_error) / dt

        self.prev_error = error

        u = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)

        if self.output_limit is not None:
            lim = float(self.output_limit)
            if u > lim:
                u = lim
            if u < -lim:
                u = -lim

        return u
