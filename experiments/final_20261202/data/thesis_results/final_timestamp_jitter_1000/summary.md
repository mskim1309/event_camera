# 시간적 포즈 필터 실험 요약

이 결과는 알려진 ground truth가 있는 합성 2D 투영 실험의 정확도 평가이다.
실데이터의 절대 정확도 주장에는 사용하지 않는다.

| 방법 | 위치 RMSE (mm) | 회전 RMSE (deg) | 위치 이상치율 (%) |
|---|---:|---:|---:|
| production_warmstart_pnp | 7.529 | 0.778 | 0.00 |
| robust_temporal_filter | 4.616 | 0.473 | 0.00 |

필터 설정은 `summary.json`에 함께 기록되어 재현 가능하다.
