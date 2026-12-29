"""계단 응답 지표."""
from __future__ import annotations
import numpy as np


def step_metrics(t, y, r_final: float, r_start: float = 0.0, band: float = 0.02) -> dict:
    t = np.asarray(t, float); y = np.asarray(y, float)
    span = r_final - r_start
    z = (y - r_start) / span                       # 0 → 1 로 정규화
    peak = float(z.max())
    overshoot = max(0.0, peak - 1.0) * 100.0
    def first(level):
        idx = np.nonzero(z >= level)[0]
        return float(t[idx[0]]) if len(idx) else float("nan")
    rise = first(0.9) - first(0.1)
    outside = np.nonzero(np.abs(z - 1.0) > band)[0]
    if not len(outside):
        settle = float(t[0])
    elif outside[-1] == len(t) - 1:
        settle = float("nan")                      # 구간 끝까지 띠 안에 못 들어옴
    else:
        settle = float(t[outside[-1] + 1])
    e = (r_final - y)
    dt = np.diff(t, prepend=t[0])
    iae = float(np.sum(np.abs(e) * dt))
    itae = float(np.sum(t * np.abs(e) * dt))
    return {"overshoot_pct": overshoot, "rise_time": rise, "settling_time": settle,
            "iae": iae, "itae": itae, "final_error": float(r_final - y[-1])}
