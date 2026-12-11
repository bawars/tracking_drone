import numpy as np

class KalmanFilter:

    def __init__(self, sigma_m: float, sigma_a: float, sigma_v: float):
        """sigma_m  measurement noise
            *_a,*_v acceleration and velocity uncertainty """

        self.sigma_m = sigma_m
        self.sigma_a = sigma_a
        self.sigma_v = sigma_v

        self._x: np.ndarray | None = None    # current 4_state guess; None means not started
        self._P: np.ndarray | None = None
        self._last_time: float | None = None  # last measurement time stamp


    def reset(self) -> None:
        
        self._x = None
        self._P = None
        self._last_time = None

    
    def update(self,
        *,
        mx: float,
        my: float,
        t: float,
    ) -> bool:

        if self._x is None:
            self._initialize(x0 = mx, y0 = my, t=t)
            return True

        if not self._predict(t=t):
            return False    # skip a measurement if timestamp is same as last

        self._correct(mx = mx, my=my)
        return True
            
            
            
    def position(self) -> tuple[float, float]:
        return self._x[0], self._x[1]

    def velocity(self) -> tuple[float, float]:
        return self._x[2], self._x[3]

    def position_covariance(self) -> np.ndarray:
        return self._P[0:2, 0:2]

    def velocity_covariance(self) -> np.ndarray:
        return self._P[2:4, 2:4]

    def predicted_position(self, t: float) -> tuple[float, float] | None:
        """where the target should be at time t at constant velocity, without changing the filter.
        None before the first measurement or for a t before the last one (no predicting backward)."""

        if self._x is None or t < self._last_time:
            return None

        dt = t - self._last_time
        return float(self._x[0] + dt * self._x[2]), float(self._x[1] + dt * self._x[3])


    def _initialize(self, 
        *,
        x0: float, 
        y0: float, 
        t: float,
    ) -> bool:

        self._x = np.array([x0, y0, 0.0, 0.0], dtype=float)
        self._P = np.diag([
            self.sigma_m**2,
            self.sigma_m**2,
            self.sigma_v**2,
            self.sigma_v**2,
        ])

        self._last_time = t

        return True


    def _predict(self, *, t: float) -> bool:
        """predict current state from current guess, predict uncertainty evolution"""

        dt = t - self._last_time
        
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


        self._x = F @ self._x
        self._P = F @ self._P @ F.T + Q

        self._last_time = t

        return True

    def _correct(self, *, mx: float, my: float) -> bool:
        """pull the predicted guess toward a measured position (mx, my)"""

        z = np.array([mx, my], dtype=float)     # our measurement

        H = np.array([                          # picks the position out of the state
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
        ], dtype=float)

        R = (self.sigma_m**2) * np.eye(2)       # measurement noise

        y = z - H @ self._x                      # residual: measurement minus prediction
        S = H @ self._P @ H.T + R                # how big that gap is expected to be
        K = self._P @ H.T @ np.linalg.inv(S)     # gain: how much of the gap to accept (4x2)

        self._x = self._x + K @ y                 # new guess
        self._P = (np.eye(4) - K @ H) @ self._P   # new uncertainty, smaller than before

        return True
            


