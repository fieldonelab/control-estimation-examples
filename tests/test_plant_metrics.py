import math
import numpy as np
from ctrlsim import FOPDT, SecondOrder, step_metrics


def test_fopdt_step_matches_closed_form():
    p = FOPDT(K=2.0, tau=5.0, theta=1.0, dt=0.01)
    y = np.array([p.step(1.0) for _ in range(1000)])
    t = (np.arange(1000) + 1) * 0.01
    exact = np.where(t > 1.0, 2.0 * (1 - np.exp(-(t - 1.0) / 5.0)), 0.0)
    assert np.max(np.abs(y - exact)) < 0.02          # 지연이 한 걸음 단위라 작은 어긋남


def test_second_order_dc_gain_and_overshoot():
    zeta = 0.3
    p = SecondOrder(K=1.5, wn=2.0, zeta=zeta, dt=0.002)
    y = np.array([p.step(1.0) for _ in range(20000)])
    assert abs(y[-1] - 1.5) < 1e-3
    mp = (y.max() / 1.5 - 1.0)
    assert abs(mp - math.exp(-math.pi * zeta / math.sqrt(1 - zeta**2))) < 5e-3


def test_first_order_metrics_closed_form():
    tau = 4.0
    t = np.arange(0, 60, 0.001)
    y = 1 - np.exp(-t / tau)
    m = step_metrics(t, y, 1.0)
    assert m["overshoot_pct"] == 0.0
    assert abs(m["rise_time"] - tau * math.log(9)) < 5e-3
    assert abs(m["settling_time"] - tau * math.log(50)) < 5e-3
    assert abs(m["iae"] - tau) < 5e-3


def test_settling_nan_when_never_settles():
    t = np.linspace(0, 10, 101)
    m = step_metrics(t, np.sin(t) * 0.5 + 0.5, 1.0)
    assert math.isnan(m["settling_time"])
