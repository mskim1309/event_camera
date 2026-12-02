# 이벤트 카메라와 능동 LED 마커를 이용한 포즈 추정

능동 LED 기반 이벤트 카메라 포즈 추정의 오차 원인과 시간 필터의 효과를 분석한 졸업논문 프로젝트입니다. 픽셀 노이즈·타임스탬프 지터, 부분 가림, 빠른 운동에서의 흔들림·위치 오차·추적 지연을 비교합니다.

## 최종 논문과 발표 포스터

| 산출물 | 수정용 원본 | 확인·인쇄용 |
|---|---|---|
| 졸업논문 | [TeX](docs/thesis_final/졸업논문_최종본.tex) | [PDF](docs/thesis_final/졸업논문_최종본.pdf) |
| A1 가로 포스터, 841 × 594 mm | [PowerPoint](docs/poster_a1_landscape/논문발표포스터_A1_가로_수정가능.pptx) | [PDF](docs/poster_a1_landscape/논문발표포스터_A1_가로_인쇄용.pdf) · [미리보기](docs/poster_a1_landscape/논문발표포스터_A1_가로_미리보기.png) |

- [논문 컴파일·그림 재생성](docs/thesis_final/README.md)
- [포스터 편집·재생성](docs/poster_a1_landscape/README.md)
- [동결 실험 기록과 재현 절차](experiments/final_20261202/README.md)

## 구성

- `event_mocap_unified/`: 현재 시스템, 기본 시간 필터, 실험용 재생 도구와 분석 스크립트
- `experiments/final_20261202/data/`: 최종 수치 확인에 필요한 동결 기록과 관측 입력
- `docs/`: 최종 원고·발표 자료와 생성 스크립트
- `event_mocap/`: 이전의 개별 추적·PnP·시각화 실험

동결 기록은 [manifest.json](experiments/final_20261202/data/manifest.json)의 SHA-256으로 검증합니다. 센서 `.raw` 녹화, SDK·외부 라이브러리, 빌드 결과, 대량 trace와 초안·렌더링 중간 파일은 제외합니다. 실제 녹화에서 추출한 포즈·LED 관측 CSV는 RAW 디코딩 없이 결과를 확인할 수 있도록 별도로 보존했습니다.

## 빠른 시작

```bash
python3 experiments/final_20261202/restore_inputs.py
cmake -S event_mocap_unified -B event_mocap_unified/build-occlusion \
  -DCMAKE_DISABLE_FIND_PACKAGE_MetavisionSDK=TRUE \
  -DCMAKE_DISABLE_FIND_PACKAGE_rerun_sdk=TRUE
cmake --build event_mocap_unified/build-occlusion \
  --target occlusion_replay temporal_filter_replay adaptive_position_replay -j2
```

C++ 의존성과 라이브 실행 방법은 [프로젝트 README](event_mocap_unified/README.md)를 참고하십시오. 실제 녹화에는 외부 GT가 없고, 가림은 LED 검출 후 좌표 제거로 재현했습니다. 위치 위상 지연은 전체 처리 시간과 다릅니다. 저지연 설정은 기존 필터의 파라미터 변경이며 기본 런타임 설정은 유지했습니다.
