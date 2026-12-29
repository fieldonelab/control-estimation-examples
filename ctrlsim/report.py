"""튜닝 리포트: 같은 공정에 여러 튜닝 규칙을 적용해 설정값 계단·부하 외란 응답을 비교한다."""
from __future__ import annotations
from .plant import FOPDT
from .pid import PID
from .tuning import zn_open_loop, cohen_coon, simc_pi
from .sim import simulate_loop
from .metrics import step_metrics


def compare_tunings(K, tau, theta, dt=0.05, T=300.0, dist=0.2, dist_at=150.0, umin=-float("inf"), umax=float("inf")):
    rows = []
    for g in (zn_open_loop(K, tau, theta), cohen_coon(K, tau, theta), simc_pi(K, tau, theta)):
        plant = FOPDT(K, tau, theta, dt)
        pid = PID(g.kp, g.ti, g.td, dt=dt, umin=umin, umax=umax)
        out = simulate_loop(plant, pid, 1.0, T=T, dist=dist, dist_at=dist_at)
        k = int(round(dist_at / dt))
        m = step_metrics(out["t"][:k], out["y"][:k], 1.0)
        dev = float(abs(out["y"][k:] - 1.0).max())            # 부하 외란 뒤 최대 편차
        rows.append({"gains": g, "metrics": m, "dist_peak": dev, "out": out})
    return rows


def markdown(rows, K, tau, theta, dist=0.2, dist_at=150.0) -> str:
    L = [f"공정 FOPDT: K={K:g}, τ={tau:g}, θ={theta:g} (θ/τ={theta/tau:.2f}). 설정값 계단 1, {dist_at:g} 초에 입력 쪽 외란 {dist:g}.", "",
         "| 규칙 | Kp | Ti | Td | 오버슈트 % | 상승 시간 | 정착 시간(2 %) | IAE | 외란 최대 편차 |", "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        g, m = r["gains"], r["metrics"]
        f = lambda v: "—" if v != v else f"{v:.2f}"
        L.append(f"| {g.name} | {g.kp:.3f} | {g.ti:.2f} | {g.td:.2f} | {m['overshoot_pct']:.1f} | {f(m['rise_time'])} | {f(m['settling_time'])} | {m['iae']:.2f} | {r['dist_peak']:.3f} |")
    return "\n".join(L) + "\n"
