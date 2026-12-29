"""그림·리포트 생성: python scripts/make_figures.py → figures/*.png, docs/tuning_report.md (고정 난수 씨앗)"""
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from ctrlsim import (FOPDT, PID, KalmanFilter, constant_velocity_model, identify_fopdt,
                     simulate_loop, step_metrics, zn_open_loop, simc_pi)
from ctrlsim.report import compare_tunings, markdown

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "figures"; OUT.mkdir(exist_ok=True)
plt.rcParams.update({"figure.dpi": 130, "axes.grid": True, "grid.alpha": .3, "axes.spines.top": False,
                     "axes.spines.right": False, "font.size": 10})
NAVY, AMBER, GREY, RED = "#13314D", "#E8A317", "#868C95", "#B5402F"
K, TAU, THETA, DT = 2.0, 20.0, 4.0, 0.05      # 예시 공정(임의 단위): 1차 + 지연 시간


def fig_identify():
    p = FOPDT(K, TAU, THETA, DT)
    rng = np.random.default_rng(3)
    t = (np.arange(int(150 / DT)) + 1) * DT
    y = np.array([p.step(1.0) for _ in t]) + rng.normal(0, 0.01, len(t))
    Ke, taue, thetae = identify_fopdt(t, y)
    fit = np.where(t > thetae, Ke * (1 - np.exp(-(t - thetae) / taue)), 0.0)
    fig, ax = plt.subplots(figsize=(7.5, 3.6))
    ax.plot(t, y, color=GREY, lw=.8, label="step response (noise σ=0.01)")
    ax.plot(t, fit, color=NAVY, lw=1.8, label=f"FOPDT fit: K={Ke:.2f}, τ={taue:.1f}, θ={thetae:.1f}")
    ax.set(xlabel="time [s]", ylabel="output", title=f"Identification by two points (true K={K}, τ={TAU:g}, θ={THETA:g})")
    ax.legend(); fig.tight_layout(); fig.savefig(OUT / "01_identify_fopdt.png"); plt.close(fig)
    return Ke, taue, thetae


def fig_tuning(rows):
    fig, ax = plt.subplots(2, 1, figsize=(8, 6.2), sharex=True)
    for r, c in zip(rows, (RED, AMBER, NAVY)):
        o = r["out"]
        ax[0].plot(o["t"], o["y"], color=c, label=r["gains"].name)
        ax[1].plot(o["t"], o["u"], color=c)
    ax[0].axhline(1.0, color=GREY, ls=":"); ax[0].axvline(150, color=GREY, ls=":")
    ax[0].set(ylabel="output", title="Setpoint step at 0 s, load disturbance at 150 s"); ax[0].legend()
    ax[1].set(xlabel="time [s]", ylabel="control signal")
    fig.tight_layout(); fig.savefig(OUT / "02_tuning_comparison.png"); plt.close(fig)


def fig_windup():
    fig, ax = plt.subplots(2, 1, figsize=(8, 5.6), sharex=True)
    for aw, c, lab in [(False, RED, "no anti-windup"), (True, NAVY, "back-calculation anti-windup")]:
        plant = FOPDT(1.0, 10.0, 2.0, DT)
        pid = PID(3.0, 5.0, dt=DT, umin=-1.0, umax=1.0, anti_windup=aw)
        o = simulate_loop(plant, pid, 0.8, T=80.0)
        m = step_metrics(o["t"], o["y"], 0.8)
        ax[0].plot(o["t"], o["y"], color=c, label=f"{lab} (overshoot {m['overshoot_pct']:.0f} %)")
        ax[1].plot(o["t"], o["u"], color=c)
    ax[0].axhline(0.8, color=GREY, ls=":"); ax[0].legend()
    ax[0].set(ylabel="output", title="Actuator limit ±1: integrator windup")
    ax[1].set(xlabel="time [s]", ylabel="control signal")
    fig.tight_layout(); fig.savefig(OUT / "03_anti_windup.png"); plt.close(fig)


def fig_deriv_filter():
    g = zn_open_loop(K, TAU, THETA)
    fig, ax = plt.subplots(figsize=(8, 3.8))
    for n, c in [(5, NAVY), (20, AMBER), (200, RED)]:
        plant = FOPDT(K, TAU, THETA, DT)
        pid = PID(g.kp, g.ti, g.td, dt=DT, n=n)
        o = simulate_loop(plant, pid, 1.0, T=120.0, meas_noise_std=0.01, seed=7)
        sd = float(np.std(o["u"][int(60 / DT):]))
        ax.plot(o["t"], o["u"], color=c, lw=.7, label=f"filter n={n}: control σ = {sd:.2f}")
    ax.set(xlabel="time [s]", ylabel="control signal", title="Measurement noise (σ=0.01) through the derivative term")
    ax.legend(); fig.tight_layout(); fig.savefig(OUT / "04_derivative_filter.png"); plt.close(fig)


def kf_run(q_true, q_model, n=600, seed=5, dt=0.1, r_std=2.0):
    rng = np.random.default_rng(seed)
    F, H, Q, R = constant_velocity_model(dt, q_model, r_std)
    G = np.array([[0.5 * dt**2], [dt]])
    x = np.array([[0.0], [1.0]])
    kf = KalmanFilter(F, H, Q, R, x0=[0, 0], P0=np.diag([100.0, 10.0]))
    xs, zs, est, nis = [], [], [], []
    for _ in range(n):
        x = F @ x + G * rng.normal(0, q_true)
        z = float(x[0, 0]) + rng.normal(0, r_std)
        kf.predict(); kf.update([z])
        xs.append(float(x[0, 0])); zs.append(z); est.append(float(kf.x[0, 0])); nis.append(kf.nis)
    return np.array(xs), np.array(zs), np.array(est), np.array(nis)


def fig_kalman():
    xs, zs, est, _ = kf_run(0.3, 0.3)
    t = np.arange(len(xs)) * 0.1
    fig, ax = plt.subplots(figsize=(8, 3.8))
    ax.plot(t, zs, ".", color=GREY, ms=3, label="measurement (σ=2)")
    ax.plot(t, xs, color=NAVY, lw=1.6, label="truth"); ax.plot(t, est, color=AMBER, lw=1.6, label="Kalman estimate")
    ax.set(xlabel="time [s]", ylabel="position", title="Constant-velocity Kalman filter"); ax.legend()
    fig.tight_layout(); fig.savefig(OUT / "05_kalman_tracking.png"); plt.close(fig)
    return float(np.sqrt(np.mean((zs - xs) ** 2))), float(np.sqrt(np.mean((est - xs)[100:] ** 2)))


def fig_q_sweep():
    qs = np.geomspace(0.01, 10.0, 25)
    rmse, nis = [], []
    for q in qs:
        xs, zs, est, n = kf_run(0.3, q, n=3000)
        rmse.append(np.sqrt(np.mean((est - xs)[200:] ** 2))); nis.append(n[200:].mean())
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    ax[0].semilogx(qs, rmse, color=NAVY); ax[0].axvline(0.3, color=GREY, ls=":")
    ax[0].set(xlabel="assumed process noise σ_a (true 0.3)", ylabel="position RMSE", title="Estimation error")
    ax[1].semilogx(qs, nis, color=AMBER); ax[1].axhline(1.0, color=GREY, ls=":"); ax[1].axvline(0.3, color=GREY, ls=":")
    ax[1].set(xlabel="assumed process noise σ_a (true 0.3)", ylabel="mean NIS (≈1 when consistent)", title="Filter consistency")
    fig.tight_layout(); fig.savefig(OUT / "06_kalman_q_sweep.png"); plt.close(fig)
    return qs, np.array(rmse), np.array(nis)


if __name__ == "__main__":
    ident = fig_identify()
    rows = compare_tunings(K, TAU, THETA, dt=DT)
    fig_tuning(rows); fig_windup(); fig_deriv_filter()
    raw, filt = fig_kalman()
    qs, rmse, nis = fig_q_sweep()
    i = int(np.argmin(rmse))
    (ROOT / "docs").mkdir(exist_ok=True)
    (ROOT / "docs" / "tuning_report.md").write_text(
        "# 튜닝 리포트 (자동 생성)\n\n`python scripts/make_figures.py` 가 만든 파일입니다. 임의 단위의 예시 공정이며 특정 장비의 값이 아닙니다.\n\n"
        "## 1. 계단 응답에서 공정 찾기\n\n"
        f"참값 K={K:g}, τ={TAU:g}, θ={THETA:g} → 두 점 방법 결과 K={ident[0]:.2f}, τ={ident[1]:.1f}, θ={ident[2]:.1f} (측정 잡음 σ=0.01).\n\n"
        "![식별](../figures/01_identify_fopdt.png)\n\n## 2. 튜닝 규칙 비교\n\n"
        + markdown(rows, K, TAU, THETA) + "\n![비교](../figures/02_tuning_comparison.png)\n\n"
        "## 3. 칼만 필터\n\n"
        f"위치 오차 RMS: 측정 그대로 {raw:.2f} → 필터 {filt:.2f}. 가정한 공정 잡음을 훑으면 오차 최소는 σ_a≈{qs[i]:.2f}(참값 0.3), 그때 평균 NIS {nis[i]:.2f}.\n\n"
        "![추적](../figures/05_kalman_tracking.png)\n\n![훑기](../figures/06_kalman_q_sweep.png)\n")
    print("ok", ident, raw, filt, qs[i], nis[i])
