"""이산 PID. 병렬(ISA) 형태: u = Kp (b r − y) + (Kp/Ti)∫e dt − Kp Td dy/dt(필터).

- 미분은 **측정값**에만 걸어 설정값 계단에서 미분 킥이 없다.
- 미분 필터 시간상수 Tf = Td / n (후진 오일러).
- 출력 한계 + 역계산(back-calculation) 와인드업 방지.
"""
from __future__ import annotations
import math


class PID:
    def __init__(self, kp: float, ti: float = math.inf, td: float = 0.0, dt: float = 0.1,
                 n: float = 10.0, b: float = 1.0, umin: float = -math.inf, umax: float = math.inf,
                 anti_windup: bool = True, tt: float | None = None):
        if dt <= 0 or ti <= 0 or td < 0 or n <= 0:
            raise ValueError("dt>0, ti>0, td>=0, n>0 이어야 합니다")
        self.kp, self.ti, self.td, self.dt, self.n, self.b = kp, ti, td, dt, n, b
        self.umin, self.umax, self.anti_windup = umin, umax, anti_windup
        self.tt = tt if tt is not None else (ti if td == 0 else math.sqrt(ti * td))
        self.reset()

    def reset(self):
        self.i = 0.0
        self.d = 0.0
        self._y_prev: float | None = None

    def step(self, r: float, y: float) -> float:
        e = r - y
        p = self.kp * (self.b * r - y)
        if self._y_prev is None:
            self._y_prev = y
        if self.td > 0:
            tf = self.td / self.n
            self.d = (tf * self.d - self.kp * self.td * (y - self._y_prev)) / (tf + self.dt)
        self._y_prev = y
        v = p + self.i + self.d
        u = min(max(v, self.umin), self.umax)
        if math.isfinite(self.ti):
            back = (u - v) / self.tt if self.anti_windup else 0.0
            self.i += self.dt * (self.kp / self.ti * e + back)
        return u
