# 벤치마킹 (2026-12-29)

라이선스는 GitHub API(`gh api repos/…`)로 확인했다. **코드는 복사하지 않았고**, 공개 문헌의 식을 보고 새로 작성했다.

| 대상 | 라이선스 | 이 저장소와의 관계 |
|---|---|---|
| python-control (`python-control/python-control`) | BSD-3-Clause | 전달함수·시간 응답 도구 비교. 의존하지 않음(이 예제는 scipy 만 사용) |
| FilterPy (`rlabbe/filterpy`) | MIT | 칼만 필터의 API 형태(predict/update)를 비교만 함 |
| simple-pid (`m-lundberg/simple-pid`) | MIT | 이산 PID 의 기능 범위(출력 한계·미분을 측정값에) 확인만 함 |

## 쓴 공개 문헌

- Ziegler & Nichols, 「Optimum settings for automatic controllers」, Trans. ASME 64, 1942 — 반응 곡선법.
- Cohen & Coon, 「Theoretical consideration of retarded control」, Trans. ASME 75, 1953.
- Skogestad, 「Simple analytic rules for model reduction and PID controller tuning」, J. Process Control 13, 2003 — SIMC 규칙, 두 점 FOPDT 식별.
- Åström & Hägglund, *Advanced PID Control*, ISA, 2006 — 역계산 와인드업 방지, 측정값 미분과 필터.
- Kalman, 「A new approach to linear filtering and prediction problems」, J. Basic Eng. 82, 1960. Bar-Shalom 외, *Estimation with Applications to Tracking and Navigation*, Wiley, 2001 — NIS 일관성 검사.

> 이 목록의 쪽·식 번호는 확인하지 않았다. 식 자체는 `tests/test_tuning.py` 에서 손으로 계산한 숫자와 맞춰 보았다.
