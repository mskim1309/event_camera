# 최종 원고의 실험 기록

`data/`에는 최종 논문·가로 A1 포스터의 근거 파일 74개, 약 16.3 MiB를 보존했습니다. 원본과 바이트가 같으며 [manifest.json](data/manifest.json)에 실제 포함한 파일·용량·SHA-256을 기록했습니다.

| 원고 | 보존한 근거 |
|---|---|
| V장 | 조건 3종의 GT·PnP·필터 출력 CSV와 요약 |
| VI장 | 포즈·시점·LED 대응점 CSV 4개와 런타임 요약 |
| VII장 | 실험 정의, 배치 4종, 실제 관측 입력, 조건·배치·실행별 집계 |
| VIII장 | 고정 설정, 48회 평가와 56조건 교란 검사의 정의·집계, 실측 상대 정렬, 설정 선택 기록 |

일부 기록에는 최종 원고에서 생략한 실험용 필터 후보가 포함됩니다. 주요 동적 비교는 `R0`, `R1_default`, `CV_lowlag`입니다. 대량 trace, 재생성 가능한 입력 묶음, 센서 RAW와 중복 초안은 제외했습니다. 과거 spec·해시 목록의 절대경로와 제외한 파일의 해시는 당시 실행의 기록이며, 현재 스냅샷 파일 목록은 `manifest.json`을 기준으로 합니다.

## 검증·입력 복원

저장소 루트에서 실행합니다. Python 표준 라이브러리만 사용합니다.

```bash
python3 experiments/final_20261202/restore_inputs.py --check-only
python3 experiments/final_20261202/restore_inputs.py
```

복원 명령은 실제 관측 CSV 4개와 고정 후보 설정 1개만 프로젝트의 원래 위치로 복사합니다. 같은 파일은 건너뛰고, 다른 파일은 덮어쓰지 않고 중지합니다. 과거 집계와 spec은 런타임 폴더에 복원하지 않습니다.

[논문 그림 생성기](../../docs/thesis_final/README.md)는 동결 `data/`를 직접 읽습니다. RAW 디코딩 없이 그림 1~6을 다시 만들 수 있습니다. IV장 표 2의 수치는 제공된 원고의 집계값을 유지했으며 원래 seed·생성 기록은 확인하지 못했습니다. 해당 그래프의 재생성과 원 실험의 완전 동일 재실행을 구분합니다.

## 새 실험 실행

다음은 C++ 빌드와 입력 복원을 끝낸 **새 checkout**의 예입니다. Python 패키지는 [requirements.txt](requirements.txt)를 참고하십시오. 명령은 `event_mocap_unified/`에서 실행합니다.

### V장 시간 필터 비교

```bash
python3 scripts/run_thesis_experiments.py \
  --output-dir /tmp/thesis-pixel-new --trajectory circular --duration-s 10 --rate-hz 100 \
  --pixel-noise-px 0.5 --timestamp-jitter-us 0 \
  --correlated-noise-px 0 --outlier-probability 0 --seed 42 \
  --process-accel-std-mm-s2 10000 --measurement-std-mm 15
```

지터 조건은 픽셀 노이즈 0과 지터 1000 µs를 사용합니다. 복합 조건은 픽셀 노이즈 1.0 px, 지터 1000 µs, AR(1) 표준편차 0.35 px·상관계수 0.85, 이상치 확률 0.02·표준편차 8 px입니다. 출력 폴더는 실행마다 따로 지정합니다.

### VII장 배치·부분 가림

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/run_occlusion_experiments.py \
  --profile smoke --output-dir /tmp/occlusion-smoke-new
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/run_occlusion_experiments.py \
  --output-dir /tmp/occlusion-full-new
```

전체 실행은 시뮬레이션 792회와 같은 녹화의 좌표 제거 실험 22회를 처리합니다. 물리적 가림 촬영이나 검출·ID 재획득 실험은 아닙니다.

### VIII장 별도 48회 평가

```bash
mkdir -p thesis_results/adaptive_delay_20261118/inputs
mkdir -p thesis_results/adaptive_delay_20261118/traces
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/prepare_adaptive_holdout.py --run-pnp
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/evaluate_adaptive_holdout.py all
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/run_filter_stress_checks.py all
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 scripts/analyze_adaptive_real.py
```

저장한 summary만으로 `analyze`를 실행하는 대신 PnP 입력과 trace부터 새로 만듭니다. 준비 단계는 이미 `heldout_spec.json`이 있으면 중지합니다. 기존 결과가 있는 작업 폴더를 보존하려면 새 checkout에서 실행하십시오. 동결 원본은 `data/`에 있으므로 새 런타임 결과와 구분됩니다.

위상 지연은 운동을 늦게 따라가는 정도이며 전체 처리 시간이 아닙니다. 실제 녹화의 정렬값은 잡음이 있는 PnP와 필터 사이의 상대 시간 차이입니다. 외부 GT 대비 정확도·지연을 입증하지 않습니다.
