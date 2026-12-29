"""닫힌 고리 시뮬레이션."""
from __future__ import annotations
import numpy as np


def simulate_loop(plant, pid, r, T: float, dist=None, dist_at: float | None = None,
                  meas_noise_std: float = 0.0, seed: int = 0):
    """설정값 r(상수 또는 함수 t→r)을 T 초 동안 따라가게 한다.

    dist: 입력 쪽에 더해지는 외란 크기, dist_at 초부터 작용. 반환: dict(t, r, y, u).
    """
    rng = np.random.default_rng(seed)
    dt = plant.dt
    n = int(round(T / dt))
    plant.reset(); pid.reset()
    t = np.arange(n) * dt
    rr = np.array([r(x) if callable(r) else r for x in t], float)
    y = np.zeros(n); u = np.zeros(n)
    ym = plant.y
    for k in range(n):
        u[k] = pid.step(rr[k], ym)
        d = dist if (dist is not None and dist_at is not None and t[k] >= dist_at) else 0.0
        y[k] = plant.step(u[k], d)
        ym = y[k] + (rng.normal(0.0, meas_noise_std) if meas_noise_std else 0.0)
    return {"t": t, "r": rr, "y": y, "u": u}
