# control-estimation-examples (`ctrlsim`)

[![test](https://github.com/fieldonelab/control-estimation-examples/actions/workflows/test.yml/badge.svg)](https://github.com/fieldonelab/control-estimation-examples/actions/workflows/test.yml)
[![license: MIT](https://img.shields.io/badge/code-MIT-blue.svg)](LICENSE)

**PID 제어**와 **칼만 필터**를 Python(numpy·scipy·matplotlib)으로 시뮬레이션하고, 같은 공정에 여러 튜닝 규칙을 적용해 비교하는 **튜닝 리포트**를 만드는 예제입니다. 시험(pytest) 23개와 CI 가 있습니다.

> 필드원랩이 직접 만든 **견본**입니다. 공정은 임의 단위의 예시 모델이며 특정 장비·고객과 무관합니다.

**3줄로 재현**

```sh
pip install -e ".[dev]"
pytest -q --cov=ctrlsim   # 시험 + 커버리지
python scripts/make_figures.py   # 그림·튜닝 리포트
```

![튜닝 비교](figures/02_tuning_comparison.png)

## 무엇이 들어 있나

| 모듈 | 내용 |
|---|---|
| `plant.py` | 1차 + 지연 시간(FOPDT), 2차계. 영차 유지로 이산화 |
| `pid.py` | 이산 PID: 미분은 측정값에만(설정값 킥 없음), 미분 필터, 출력 한계, 역계산 와인드업 방지, 설정값 가중 |
| `tuning.py` | Ziegler–Nichols(반응 곡선)·Cohen–Coon·SIMC PI, 계단 응답에서 FOPDT 찾기(두 점) |
| `kalman.py` | 선형 칼만 필터(Joseph 형 공분산), 정상 상태 공분산(리카티), NIS 일관성 지표 |
| `metrics.py` | 오버슈트·상승·정착 시간·IAE·ITAE |
| `report.py` | 튜닝 규칙 비교표 |

## 써 보기

```sh
python3 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev]"
pytest -q                            # 23개
python scripts/make_figures.py       # figures/*.png 와 docs/tuning_report.md 다시 만들기(난수 씨앗 고정)
ctrlsim tune --K 2 --tau 20 --theta 4   # 표만 바로 보기
```

```python
from ctrlsim import FOPDT, PID, simc_pi, simulate_loop, step_metrics
plant = FOPDT(K=2, tau=20, theta=4, dt=0.05)
g = simc_pi(2, 20, 4)                                   # Kp=1.25, Ti=20
out = simulate_loop(plant, PID(g.kp, g.ti, dt=0.05), 1.0, T=200)
step_metrics(out["t"], out["y"], 1.0)["overshoot_pct"]  # 약 4 %
```

## 결과 (예시 공정 K=2, τ=20, θ=4)

[docs/tuning_report.md](docs/tuning_report.md) 에 전체가 있습니다.

| 규칙 | 오버슈트 | 정착 시간(2 %) | 외란 최대 편차 |
|---|---|---|---|
| Ziegler–Nichols PID | 65 % | 39.6 | 0.077 |
| Cohen–Coon PID | 86 % | 49.2 | 0.078 |
| SIMC PI | 4 % | 24.4 | 0.117 |

- 반응 곡선법(ZN·CC)은 외란에는 강하지만 설정값 계단에서 오버슈트가 큽니다. SIMC PI 는 느리게 가는 대신 오버슈트가 작고 정착이 빠릅니다. **절충**이며 어느 쪽이 좋다는 뜻이 아닙니다(설정값 가중·2자유도 구조로 줄일 수 있으나 여기서는 다루지 않음).
- 잡음 0.01 이 섞인 계단 응답에서 두 점 방법이 K=2.00, τ=19.4(참 20), θ=4.0(참 4)을 찾았습니다.
- 출력 한계 ±1 에서 와인드업 방지가 없으면 오버슈트 24 %, 있으면 6 %(`figures/03_anti_windup.png`).
- 칼만 필터(등속 모델): 측정 오차 RMS 1.99 → 추정 0.39. 가정한 공정 잡음을 훑으면 오차 최소가 참값 근처(0.24, 참 0.3)에 나타납니다. NIS 는 공정 잡음을 **과소**로 가정할 때(참값의 1/10 이하에서 1.2 이상, 1/30 에서 약 2) 1 을 넘어 경고하지만, **과대**로 가정하면 1 근처에 머물러 알려 주지 못합니다(`figures/06_kalman_q_sweep.png`).

| | |
|---|---|
| ![식별](figures/01_identify_fopdt.png) | ![와인드업](figures/03_anti_windup.png) |
| ![미분 필터](figures/04_derivative_filter.png) | ![칼만 추적](figures/05_kalman_tracking.png) |

## 시험으로 확인한 것

- ZN·CC·SIMC 식: 손으로 계산한 숫자와 일치. 두 점 식별이 참값을 되찾음.
- P 제어의 정상 상태 편차 = K·Kp/(1+K·Kp) 의 이론값, 적분 작용이 편차·부하 외란을 0 으로.
- 2차계 오버슈트 = exp(−πζ/√(1−ζ²)), 1차계 상승·정착 시간의 닫힌 식.
- 칼만: 예측 공분산이 이산 리카티 해로 수렴, 모델이 맞을 때 NIS 평균 ≈ 1, 공정 잡음을 낮게 가정하면 NIS 가 부풀음, 공분산의 대칭·양정.

## 한계

- 선형 단일 입출력 공정 모델이며, 실제 장비의 비선형·변동은 없습니다. 튜닝 규칙은 FOPDT 로 줄일 수 있을 때의 출발점입니다.
- 이산화와 지연 시간은 샘플 주기의 정수배로 처리합니다. 외란은 입력 쪽 계단만 다룹니다.
- 칼만 필터는 선형·가우시안 가정입니다(확장·무향 필터 없음). 잡음 크기를 아는 가상 시험이라 실측에서는 Q·R 을 정하는 일이 더 어렵습니다.
- 안정 여유(게인·위상 여유)와 강인성 분석은 다루지 않습니다.

## 벤치마킹과 라이선스

[docs/benchmark.md](docs/benchmark.md). 코드 [MIT](LICENSE), 그림·문서 [CC BY 4.0](LICENSE-CC-BY-4.0.md)(출처 「필드원랩 (Field One Lab)」).
문의: contact@fieldonelab.com · https://fieldonelab.com
