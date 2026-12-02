# A1 가로형 논문 발표 포스터

크기는 **841 × 594 mm**입니다. 검토를 마친 출력물을 원본 그대로 보존했습니다.

- `논문발표포스터_A1_가로_수정가능.pptx`: 텍스트, 흐름도, 차트 5개, 표 2개를 개별 편집할 수 있는 PowerPoint 파일
- `논문발표포스터_A1_가로_인쇄용.pdf`: A1 가로형 인쇄용 PDF
- `논문발표포스터_A1_가로_미리보기.png`: 확인용 이미지
- `수정_및_인쇄_안내.txt`: 사용자용 편집 및 인쇄 안내
- `make_poster.py`: 네이티브 Office Open XML 생성 스크립트
- `poster_data.json`: 최종 논문과 보존된 실험 결과에서 정리한 데이터

학과, 지도교수, 연락처는 사용자의 요청에 따라 빈칸으로 유지했습니다. 인쇄할 때는 PDF를 실제 크기 또는 100%로 출력하십시오.

## 편집과 글꼴

PPTX의 차트에는 편집용 Excel 통합문서를 포함했습니다. 포스터 전체를 한 장의 이미지로 넣은 파일이 아닙니다. 글꼴은 Noto Sans CJK KR을 사용하며, 편집할 컴퓨터에도 설치해야 동일한 배치를 유지할 수 있습니다. 인쇄용 PDF에는 글꼴이 포함되어 있습니다.

## PPTX 재생성

저장소 루트에서 다음 명령을 실행합니다.

```bash
python3 -m pip install -r docs/poster_a1_landscape/requirements.txt
python3 docs/poster_a1_landscape/make_poster.py
```

생성에는 Python과 Pillow, `poster_data.json`이 필요합니다. 스크립트는 `/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc`와 `NotoSansCJK-Bold.ttc`로 글자 폭을 계산합니다. Ubuntu에서는 `fonts-noto-cjk` 패키지를 설치하고, 다른 환경에서는 스크립트의 글꼴 경로를 조정하십시오. `python-pptx`나 별도의 프레젠테이션 라이브러리는 사용하지 않습니다.

생성 결과는 무시되는 `build/`에 저장합니다.

- `build/poster_draft.pptx`
- `build/poster_layout.json`
- `build/chart_data_manifest.json`

원본 제출용 PPTX·PDF·PNG는 이 명령으로 덮어쓰지 않습니다. `poster_data.json`의 출처 경로는 저장소 루트를 기준으로 적었으며, 원본 자료의 SHA-256은 보존했습니다. 포스터를 만들 때는 이 JSON에 담긴 값을 사용하므로 원래 실험 폴더를 다시 읽지 않습니다. [최종 논문](../thesis_final/)과 [보존된 실험 자료](../../experiments/final_20261202/)에서 평가 범위와 지표 정의를 확인할 수 있습니다.

## PDF와 미리보기 생성

PDF 변환에는 LibreOffice를 사용할 수 있습니다. 보존된 인쇄용 PDF는 LibreOffice 24.2.7.2 headless로 생성했습니다. 저장소 루트에서 다음과 같이 실행합니다.

```bash
mkdir -p docs/poster_a1_landscape/build/render
libreoffice -env:UserInstallation=file:///tmp/event-mocap-poster-lo --headless --convert-to pdf --outdir docs/poster_a1_landscape/build/render docs/poster_a1_landscape/build/poster_draft.pptx
pdfinfo docs/poster_a1_landscape/build/render/poster_draft.pdf
pdftoppm -png -singlefile -r 90 docs/poster_a1_landscape/build/render/poster_draft.pdf docs/poster_a1_landscape/build/poster_preview
```

`pdfinfo`와 `pdftoppm`은 Poppler 도구입니다. 편집 후에는 PDF의 크기가 841 × 594 mm인지 확인하고, 미리보기에서 글자·차트 라벨·표의 배치를 검토한 뒤 인쇄하십시오.
