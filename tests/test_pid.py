import math
import numpy as np
from ctrlsim import PID, FOPDT, simulate_loop, step_metrics


def test_proportional_only_output():
    pid = PID(kp=2.0, dt=0.1)
    assert pid.step(r=1.0, y=0.25) == 2.0 * (1.0 - 0.25)


def test_no_derivative_kick_on_setpoint_step():
    pid = PID(kp=1.0, ti=math.inf, td=1.0, dt=0.1)
    u0 = pid.step(0.0, 0.0)
    u1 = pid.step(1.0, 0.0)          # 설정값만 변하고 측정값은 그대로
    assert u1 - u0 == 1.0            # 비례항만 변하고 미분항은 0


def test_integral_removes_steady_state_error():
    plant = FOPDT(K=2.0, tau=10.0, theta=1.0, dt=0.05)
    pid = PID(kp=0.8, ti=8.0, dt=0.05)
    out = simulate_loop(plant, pid, 1.0, T=200.0)
    assert abs(out["y"][-1] - 1.0) < 1e-3


def test_p_only_has_offset_matching_theory():
    # 정상 상태: y = K Kp/(1+K Kp) r
    plant = FOPDT(K=2.0, tau=10.0, theta=0.0, dt=0.05)
    pid = PID(kp=3.0, dt=0.05)
    out = simulate_loop(plant, pid, 1.0, T=100.0)
    assert abs(out["y"][-1] - 6.0 / 7.0) < 1e-4


def test_anti_windup_reduces_overshoot():
    def run(aw):
        plant = FOPDT(K=1.0, tau=10.0, theta=2.0, dt=0.05)
        pid = PID(kp=3.0, ti=5.0, dt=0.05, umin=-1.0, umax=1.0, anti_windup=aw)
        out = simulate_loop(plant, pid, 0.8, T=150.0)
        return step_metrics(out["t"], out["y"], 0.8)["overshoot_pct"]
    assert run(True) < run(False)


def test_output_respects_limits():
    plant = FOPDT(K=1.0, tau=10.0, theta=2.0, dt=0.05)
    pid = PID(kp=10.0, ti=2.0, dt=0.05, umin=-0.5, umax=0.5)
    out = simulate_loop(plant, pid, 5.0, T=30.0)
    assert out["u"].max() <= 0.5 and out["u"].min() >= -0.5


def test_disturbance_rejected_by_integral_action():
    plant = FOPDT(K=1.0, tau=10.0, theta=1.0, dt=0.05)
    pid = PID(kp=1.5, ti=6.0, dt=0.05)
    out = simulate_loop(plant, pid, 1.0, T=300.0, dist=0.3, dist_at=100.0)
    assert abs(out["y"][-1] - 1.0) < 1e-3


def test_invalid_args():
    import pytest
    with pytest.raises(ValueError):
        PID(kp=1.0, dt=0.0)
