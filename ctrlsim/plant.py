"""공정(plant) 모델. 연속 모델을 영차 유지(ZOH)로 이산화해 한 걸음씩 나아간다."""
from __future__ import annotations
from collections import deque
import numpy as np
from scipy.signal import cont2discrete


class FOPDT:
    """1차 + 지연 시간: G(s) = K e^{-θs} / (τ s + 1).  튜닝 규칙의 표준 모델."""

    def __init__(self, K: float, tau: float, theta: float, dt: float):
        if tau <= 0 or theta < 0 or dt <= 0:
            raise ValueError("tau>0, theta>=0, dt>0 이어야 합니다")
        self.K, self.tau, self.theta, self.dt = K, tau, theta, dt
        self.a = float(np.exp(-dt / tau))
        self.b = K * (1.0 - self.a)
        self.delay = int(round(theta / dt))
        self.reset()

    def reset(self, y0: float = 0.0):
        self.y = y0
        self._buf = deque([0.0] * self.delay, maxlen=self.delay or None) if self.delay else None

    def step(self, u: float, d: float = 0.0) -> float:
        """입력 u(지연 시간을 지나 들어감), 외란 d(입력 쪽에 더해져 지연 없이 작용)."""
        if self.delay:
            u_eff = self._buf[0]
            self._buf.append(u)
        else:
            u_eff = u
        self.y = self.a * self.y + self.b * (u_eff + d)
        return self.y


class SecondOrder:
    """2차계: G(s) = K wn² / (s² + 2ζ wn s + wn²)."""

    def __init__(self, K: float, wn: float, zeta: float, dt: float):
        A = np.array([[0.0, 1.0], [-wn**2, -2 * zeta * wn]])
        B = np.array([[0.0], [K * wn**2]])
        C = np.array([[1.0, 0.0]])
        Ad, Bd, *_ = cont2discrete((A, B, C, np.zeros((1, 1))), dt, method="zoh")
        self.Ad, self.Bd, self.dt = Ad, Bd, dt
        self.reset()

    def reset(self, y0: float = 0.0):
        self.x = np.array([[y0], [0.0]])

    @property
    def y(self) -> float:
        return float(self.x[0, 0])

    def step(self, u: float, d: float = 0.0) -> float:
        self.x = self.Ad @ self.x + self.Bd * (u + d)
        return self.y
