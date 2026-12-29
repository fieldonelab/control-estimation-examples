import numpy as np
from ctrlsim import FOPDT, zn_open_loop, cohen_coon, simc_pi, identify_fopdt


def test_zn_known_numbers():
    g = zn_open_loop(1.0, 10.0, 2.0)
    assert (g.kp, g.ti, g.td) == (6.0, 4.0, 1.0)


def test_cohen_coon_known_numbers():
    g = cohen_coon(1.0, 10.0, 2.0)
    assert abs(g.kp - 5 * (4 / 3 + 0.05)) < 1e-12
    assert abs(g.ti - 2 * (32 + 1.2) / (13 + 1.6)) < 1e-12
    assert abs(g.td - 8 / (11 + 0.4)) < 1e-12


def test_simc_known_numbers():
    g = simc_pi(1.0, 10.0, 2.0)
    assert g.kp == 2.5 and g.ti == 10.0 and g.td == 0.0


def test_identify_fopdt_recovers_parameters():
    p = FOPDT(K=1.8, tau=12.0, theta=3.0, dt=0.02)
    t = (np.arange(int(150 / 0.02)) + 1) * 0.02
    y = np.array([p.step(1.0) for _ in t])
    K, tau, theta = identify_fopdt(t, y)
    assert abs(K - 1.8) < 0.01
    assert abs(tau - 12.0) / 12.0 < 0.02
    assert abs(theta - 3.0) < 0.15


def test_invalid_plant_rejected():
    import pytest
    with pytest.raises(ValueError):
        zn_open_loop(1.0, 10.0, 0.0)
