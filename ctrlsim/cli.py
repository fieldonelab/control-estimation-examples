import argparse
from .report import compare_tunings, markdown


def main(argv=None):
    ap = argparse.ArgumentParser(prog="ctrlsim", description="FOPDT 공정의 PID 튜닝 비교 리포트")
    sub = ap.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("tune", help="튜닝 규칙 3 가지를 비교한 표를 낸다")
    t.add_argument("--K", type=float, required=True)
    t.add_argument("--tau", type=float, required=True)
    t.add_argument("--theta", type=float, required=True)
    a = ap.parse_args(argv)
    dist_at = max(150.0, 15 * a.tau)
    rows = compare_tunings(a.K, a.tau, a.theta, T=max(300.0, 30 * a.tau), dist_at=dist_at)
    print(markdown(rows, a.K, a.tau, a.theta, dist_at=dist_at))


if __name__ == "__main__":
    main()
