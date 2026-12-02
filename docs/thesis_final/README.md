# 졸업논문 최종본

2026년 12월 2일 최종 원고와 제출용 PDF를 보존한 폴더입니다.

- `졸업논문_최종본.tex`: 본문 소스
- `졸업논문_최종본.pdf`: 검토를 마친 11쪽 PDF
- `figs/`: 본문이 사용하는 그림 1–6의 벡터 PDF
- `scripts/`: 보존된 실험 결과로 그림을 다시 만드는 Python 스크립트
- `컴파일_및_수정내역.txt`: 원고의 컴파일 및 문체 수정 기록

## 본문 컴파일

XeLaTeX 또는 Tectonic을 사용합니다. Noto Serif CJK KR, Noto Sans CJK KR, TeX Gyre Termes 글꼴이 필요합니다. 일반적인 TeX 배포판에서는 `kotex`, `fontspec`, `geometry`, `amsmath`, `amssymb`, `graphicx`, `booktabs`, `array`, `enumitem`, `caption`, `titlesec`, `stfloats`, `float`, `hyperref` 패키지를 설치하십시오. ko.TeX이 없는 경우를 위한 대체 설정도 원고에 있습니다.

저장소 루트에서 다음과 같이 실행합니다. 결과는 `build/`에 저장되어 보존된 제출용 PDF를 덮어쓰지 않습니다.

```bash
cd docs/thesis_final
mkdir -p build
xelatex -interaction=nonstopmode -halt-on-error -output-directory=build 졸업논문_최종본.tex
xelatex -interaction=nonstopmode -halt-on-error -output-directory=build 졸업논문_최종본.tex
```

Tectonic을 사용하는 경우에는 같은 폴더에서 `tectonic --outdir build 졸업논문_최종본.tex`를 실행합니다. 처음 실행할 때 TeX 번들을 내려받거나 이미 보유한 캐시가 필요할 수 있습니다. 보존된 PDF는 Tectonic으로 컴파일했습니다.

## 그림 재생성

Python 의존성은 `requirements.txt`에 있습니다. 글꼴 변환에는 `/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc`와 `NotoSansCJK-Bold.ttc`를 사용합니다. Ubuntu에서는 `fonts-noto-cjk` 패키지가 이 글꼴을 제공합니다. 다른 환경에서는 스크립트의 글꼴 경로를 조정하십시오.

아래 명령은 저장소 루트에서 실행합니다. 입력은 [`experiments/final_20261202/data`](../../experiments/final_20261202/data/)의 보존된 결과이며, 생성한 그림은 이 폴더의 `figs/`에 저장됩니다. 그림 재생성은 기존 그림 파일을 덮어씁니다. 보조 검사 기록은 무시되는 `build/`에 저장합니다.

```bash
python3 -m pip install -r docs/thesis_final/requirements.txt
python3 docs/thesis_final/scripts/make_pipeline_figure.py
python3 docs/thesis_final/scripts/make_final_figures.py
matlab -batch "addpath('docs/thesis_final/scripts'); make_3d_trajectory_figure"
python3 docs/thesis_final/scripts/make_occlusion_figure.py
python3 docs/thesis_final/scripts/make_delay_figure.py
```

| 스크립트 | 생성하는 그림 | 입력 |
| --- | --- | --- |
| `make_pipeline_figure.py` | 그림 1 처리 흐름 | 스크립트에 정의한 도식 |
| `make_final_figures.py` | 그림 2 단일 요인 위치 오차, 그림 3 필터 전후 오차, 그림 4 실제 출력 안정성 | 표 2의 보존값, 합성 실험 요약 3개, 실제 포즈 CSV |
| `make_3d_trajectory_figure.m` | 실제 데이터의 필터 전후 3D 위치 궤적 | 실제 포즈 CSV |
| `make_occlusion_figure.py` | 그림 5 부분 가림과 공간 배치 | 가림 실험 집계 CSV 2개 |
| `make_delay_figure.py` | 그림 6 위치 위상 지연과 위치 오차 | 별도 평가 시드의 동적 실험 요약 |

그림을 바꾼 뒤에는 본문을 다시 컴파일하고 배치를 확인하십시오. PDF 렌더링 및 검수에는 Poppler의 `pdftoppm`, `pdftotext`, `pdfinfo`, `pdffonts`를 사용할 수 있습니다.

## 재현 범위

이 스크립트들은 보존된 결과로 그림을 재생성하며 실험 자체를 다시 실행하지 않습니다. IV장 표 2와 그림 2의 단일 요인 값은 제출 원고에 명시된 수치입니다. 당시의 전체 실행 로그와 실행 환경이 모두 보존된 것은 아니므로, 이 자료만으로 표 2의 모든 실험을 같은 조건에서 완전히 재실행할 수 있다고 주장하지 않습니다. 그림 2를 다시 만드는 작업은 이 수치를 다시 그리는 작업입니다.

실제 녹화에는 외부 정답 포즈가 없으며, 위치 흔들림의 감소와 실제 위치 정확도의 향상을 구분합니다. 위치 위상 지연은 센서 입력부터 포즈 출력까지의 전체 처리 시간과 다릅니다. 이 구분과 실험별 평가 범위는 최종 원고에 기재되어 있습니다.
