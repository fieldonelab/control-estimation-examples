"""PID 튜닝 규칙과 계단 응답에서 FOPDT 매개변수 찾기.

출처(식은 공개 문헌의 것을 새로 구현, 코드 복사 없음):
- Ziegler & Nichols, "Optimum settings for automatic controllers", Trans. ASME 64, 1942 (반응 곡선법).
- Cohen & Coon, "Theoretical consideration of retarded control", Trans. ASME 75, 1953.
- Skogestad, "Simple analytic rules for model reduction and PID controller tuning",
  J. Process Control 13, 2003 (SIMC 규칙, 두 점으로 FOPDT 줄이기).
"""
from __future__ import annotations
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Gains:
    kp: float
    ti: float
    td: float
    name: str = ""


def _check(K, tau, theta):
    if K == 0 or tau <= 0 or theta <= 0:
        raise ValueError("K≠0, tau>0, theta>0 이어야 합니다 (무지연이면 이 규칙을 쓰지 않음)")


def zn_open_loop(K: float, tau: float, theta: float) -> Gains:
    """지글러–니콜스 반응 곡선법 PID: Kp = 1.2 τ/(Kθ), Ti = 2θ, Td = 0.5θ."""
    _check(K, tau, theta)
    return Gains(1.2 * tau / (K * theta), 2.0 * theta, 0.5 * theta, "Ziegler–Nichols")


def cohen_coon(K: float, tau: float, theta: float) -> Gains:
    """코헨–쿤 PID."""
    _check(K, tau, theta)
    r = theta / tau
    kp = (1.0 / K) * (1.0 / r) * (4.0 / 3.0 + r / 4.0)
    ti = theta * (32.0 + 6.0 * r) / (13.0 + 8.0 * r)
    td = 4.0 * theta / (11.0 + 2.0 * r)
    return Gains(kp, ti, td, "Cohen–Coon")


def simc_pi(K: float, tau: float, theta: float, tau_c: float | None = None) -> Gains:
    """SIMC PI: Kp = τ/(K(τc+θ)), Ti = min(τ, 4(τc+θ)). τc 기본값은 θ (Skogestad 권장 출발점)."""
    _check(K, tau, theta)
    tc = theta if tau_c is None else tau_c
    return Gains(tau / (K * (tc + theta)), min(tau, 4.0 * (tc + theta)), 0.0, "SIMC PI")


def identify_fopdt(t, y, u_step: float = 1.0):
    """계단 응답(0 에서 시작, 입력 크기 u_step)에서 FOPDT 를 두 점(28.3 %·63.2 %)으로 찾는다.

    K = y_final/u_step, τ = 1.5 (t63 − t28), θ = t63 − τ.  y_final 은 끝 10 % 평균.
    잡음이 큰 자료에서는 끝 평균이 흔들리므로 부정확하다.
    """
    t = np.asarray(t, float); y = np.asarray(y, float)
    yf = float(np.mean(y[int(0.9 * len(y)):]))
    K = yf / u_step
    def cross(frac):
        idx = np.nonzero(y >= frac * yf)[0]
        if len(idx) == 0 or idx[0] == 0:
            raise ValueError("응답이 기준 비율에 도달하지 않았습니다")
        i = idx[0]
        return float(np.interp(frac * yf, [y[i - 1], y[i]], [t[i - 1], t[i]]))
    t28, t63 = cross(0.283), cross(0.632)
    tau = 1.5 * (t63 - t28)
    theta = max(t63 - tau, 0.0)
    return K, tau, theta
