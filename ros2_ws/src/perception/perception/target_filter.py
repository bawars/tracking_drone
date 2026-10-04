import numpy as np
from perception.perception_constants import (SIGMA_A, SIGMA_M, SIGMA_V)

class KalmanFilter:

    def __init__(self, sigma_m: float = SIGMA_M, sigma_a: float = SIGMA_A, sigma_v: float = SIGMA_V):
        """sigma_m  measurement noise
            *_a,*_v acceleration and velocity uncertainty """

        self.sigma_m = sigma_m
        self.sigma_a = sigma_a
        self.sigma_v = sigma_v

        self.x: np.ndarray | None = None    # current 4_state guess; None means not started
        self.P: np.ndarray | None = None
        self.last_time: float | None = None  # last measurement time stamp


    def initialize(self, 
        *,
        x0: float, 
        y0: float, 
        t: float,
    ) -> None:

        self.x = np.array([x0, y0, 0.0, 0.0], dtype=float)
        self.P = np.diag([
            self.sigma_m**2,
            self.sigma_m**2,
            self.sigma_v**2,
            self.sigma_v**2,
        ])

        self.last_time = t


    def predict(self, *, t: float) -> bool:
        """predict current state from current guess, predict uncertainty evolution"""

        dt = t - self.last_time
        
        if dt<=0:
            return False


        F = np.array([
            [1.0, 0.0, dt, 0.0],
            [0.0, 1.0, 0.0, dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=float)


        Q = (self.sigma_a**2) * np.array([
            [0.25*(dt**4), 0.0, 0.5*(dt**3), 0.0],
            [0.0, 0.25*(dt**4), 0.0, 0.5*(dt**3)],
            [0.5*(dt**3), 0.0, dt**2, 0.0],
            [0.0, 0.5*(dt**3), 0.0, dt**2],
        ], dtype=float)


        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

        self.last_time = t

        return True

    def correct(self, *, mx: float, my: float) -> None:
        """pull the predicted guess toward a measured position (mx, my)"""

        z = np.array([mx, my], dtype=float)     # our measurement

        H = np.array([                          # picks the position out of the state
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
        ], dtype=float)

        R = (self.sigma_m**2) * np.eye(2)       # measurement noise

        y = z - H @ self.x                      # residual: measurement minus prediction
        S = H @ self.P @ H.T + R                # how big that gap is expected to be
        K = self.P @ H.T @ np.linalg.inv(S)     # gain: how much of the gap to accept (4x2)

        self.x = self.x + K @ y                 # new guess
        self.P = (np.eye(4) - K @ H) @ self.P   # new uncertainty, smaller than before
