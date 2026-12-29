import numpy as np
from ctrlsim import KalmanFilter, constant_velocity_model


def _run(q, r_std=2.0, n=4000, seed=1, dt=0.1, model_q=None):
    rng = np.random.default_rng(seed)
    F, H, Q, R = constant_velocity_model(dt, model_q if model_q is not None else q, r_std)
    x = np.array([[0.0], [1.0]])
    G = np.array([[0.5 * dt**2], [dt]])
    kf = KalmanFilter(F, H, Q, R, x0=[0, 0], P0=np.diag([100.0, 10.0]))
    err_kf, err_meas, nis = [], [], []
    for k in range(n):
        x = F @ x + G * rng.normal(0, q)
        z = float(x[0, 0]) + rng.normal(0, r_std)
        kf.predict(); kf.update([z])
        if k > 200:
            err_kf.append(float(kf.x[0, 0] - x[0, 0]))
            err_meas.append(z - float(x[0, 0]))
            nis.append(kf.nis)
    return np.array(err_kf), np.array(err_meas), np.array(nis), kf


def test_filter_beats_raw_measurement():
    e_kf, e_m, _, _ = _run(q=0.05)
    assert np.sqrt(np.mean(e_kf**2)) < 0.6 * np.sqrt(np.mean(e_m**2))


def test_covariance_converges_to_dare_solution():
    _, _, _, kf = _run(q=0.05, n=3000)
    kf.predict()
    P_ss = kf.steady_state_covariance()
    assert np.allclose(kf.P, P_ss, rtol=1e-6, atol=1e-9)


def test_nis_consistent_when_model_matches():
    _, _, nis, _ = _run(q=0.05, n=6000)
    # 측정이 1차원이므로 NIS 평균은 1 근처여야 한다
    assert abs(nis.mean() - 1.0) < 0.1


def test_nis_inflated_when_process_noise_underestimated():
    _, _, nis, _ = _run(q=0.5, model_q=0.005, n=6000)
    assert nis.mean() > 1.5


def test_noise_free_velocity_converges():
    F, H, Q, R = constant_velocity_model(0.1, 1e-6, 0.01)
    kf = KalmanFilter(F, H, Q, R, x0=[0, 0], P0=np.diag([10.0, 10.0]))
    pos = 0.0
    for _ in range(300):
        pos += 2.0 * 0.1
        kf.predict(); kf.update([pos])
    assert abs(kf.x[1, 0] - 2.0) < 1e-2


def test_covariance_stays_symmetric_positive():
    _, _, _, kf = _run(q=0.05, n=500)
    assert np.allclose(kf.P, kf.P.T) and np.all(np.linalg.eigvalsh(kf.P) > 0)
