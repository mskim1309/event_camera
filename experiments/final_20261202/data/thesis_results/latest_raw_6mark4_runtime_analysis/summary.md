# Runtime RAW R0/R1 분석

- R0 raw pose: `result/pose_6mark4_auto_raw.csv`
- R1 temporal diagnostics: `result/pose_6mark4_auto_temporal.csv`

## R0/R1 pairing

- R0 raw pose 12,895개와 R1 raw measurement 12,895개를 timestamp별로 대조했다.
- numerical mismatch: 0, missing/extra: 0/0.

## Continuity

| callback | raw measurement | output pose | prediction | no output |
|---:|---:|---:|---:|---:|
| 14,266 | 12,895 | 14,148 | 1,253 | 118 |

prediction은 raw PnP measurement가 아니라 bounded causal model output이므로 jitter/accuracy 표에서 제외한다.

## Dynamic high-frequency variation

동일 timestamp의 raw-measurement/filtered-measurement 쌍에서만, 가운데 pose와 timestamp 보간 endpoint 사이의 거리를 계산했다.

| method | position RMS (mm) | position P95 (mm) | rotation RMS (deg) | rotation P95 (deg) |
|---|---:|---:|---:|---:|
| raw PnP | 16.3938 | 31.3263 | 1.0272 | 1.9786 |
| filtered | 0.7346 | 1.5036 | 0.2431 | 0.4709 |

## Static-like interval

선정 구간: `1520977–2768560 us`, 599 paired samples, 1.248 s.
선정은 raw PnP 측정만으로 한 사전 규칙 기반 screen이며, 외부 기준으로 정지 상태를 증명한 것은 아니다.

| method | position radial RMS (mm) | position radial P95 (mm) | SO(3) RMS (deg) | SO(3) P95 (deg) |
|---|---:|---:|---:|---:|
| raw PnP | 13.5517 | 23.0901 | 0.9897 | 1.6905 |
| filtered | 10.8144 | 21.8760 | 0.8704 | 1.4870 |

## 해석 한계

외부 6-DoF ground truth가 없으므로 이 보고서는 absolute position/orientation accuracy, latency, 또는 물리적 노이즈 원인을 주장하지 않는다.
