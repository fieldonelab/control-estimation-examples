"""선형 칼만 필터(이산). 식은 Kalman 1960 / Bar-Shalom 교재의 표준형이며 코드는 새로 작성."""
from __future__ import annotations
import numpy as np
from scipy.linalg import solve_discrete_are


class KalmanFilter:
    def __init__(self, F, H, Q, R, x0, P0):
        self.F, self.H, self.Q, self.R = map(np.atleast_2d, (F, H, Q, R))
        self.x = np.asarray(x0, float).reshape(-1, 1)
        self.P = np.atleast_2d(P0).astype(float)
        self.nis = None

    def predict(self):
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q
        return self.x

    def update(self, z):
        z = np.asarray(z, float).reshape(-1, 1)
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        nu = z - self.H @ self.x
        self.x = self.x + K @ nu
        I = np.eye(self.P.shape[0])
        A = I - K @ self.H
        self.P = A @ self.P @ A.T + K @ self.R @ K.T          # Joseph 형(대칭·양정 유지)
        self.nis = float((nu.T @ np.linalg.inv(S) @ nu).item())         # 정규화 혁신 제곱
        return self.x

    def steady_state_covariance(self):
        """예측 공분산의 정상 상태 값(이산 대수 리카티 방정식)."""
        return solve_discrete_are(self.F.T, self.H.T, self.Q, self.R)


def constant_velocity_model(dt: float, accel_std: float, meas_std: float):
    """위치·속도 상태, 위치만 측정. 가속도를 백색 잡음(표준편차 accel_std)으로 본 이산 모델."""
    F = np.array([[1.0, dt], [0.0, 1.0]])
    H = np.array([[1.0, 0.0]])
    G = np.array([[0.5 * dt**2], [dt]])
    Q = (accel_std**2) * (G @ G.T)
    R = np.array([[meas_std**2]])
    return F, H, Q, R
