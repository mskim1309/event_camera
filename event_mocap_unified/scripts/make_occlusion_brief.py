#!/usr/bin/env python3
"""Create a concise Korean results brief and paper-ready text from a completed run."""
from __future__ import annotations
import argparse
import csv
import hashlib
import html
import json
import os
from pathlib import Path
import unicodedata


def refresh_performance_figure(out, data):
    """Use comparable colour scales and readable annotation contrast."""
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/mskim-matplotlib")
    import base64
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    layouts = ["original", "compact_xy", "shallow_z", "staggered"]
    labels = ["Original", "XY span x0.5", "Z span x0.25", "Staggered 3D"]
    views = ["front_1500", "oblique_1500", "front_2500"]
    rows = [r for r in data["grouped"] if r["source"] == "simulation"]
    maximum_rmse = max(r["output_position_rmse_mm"] for r in rows)
    fig, axes = plt.subplots(2, 3, figsize=(13, 7))
    for col, view in enumerate(views):
        for row, field in enumerate(("output_percent", "output_position_rmse_mm")):
            ax = axes[row, col]
            values = np.array([[next(r[field] for r in rows if r["layout"] == layout and
                                     r["view"] == view and r["hidden_count"] == count)
                                for count in range(3)] for layout in layouts])
            plotted = ax.imshow(values, aspect="auto", cmap="viridis" if row == 0 else "magma",
                                vmin=0, vmax=100 if row == 0 else maximum_rmse)
            for (a, b), value in np.ndenumerate(values):
                red, green, blue, _ = plotted.cmap(plotted.norm(value))
                luminance = .2126*red+.7152*green+.0722*blue
                ax.text(b, a, f"{value:.1f}", ha="center", va="center", fontsize=9,
                        color="black" if luminance > .55 else "white")
            ax.set_xticks(range(3), ["0 hidden", "1 hidden", "2 hidden"])
            ax.set_yticks(range(4), labels if col == 0 else [""]*4)
            ax.set_title(view+(" / output %" if row == 0 else " / output RMSE mm"))
            fig.colorbar(plotted, ax=ax, shrink=.75)
    fig.tight_layout(rect=[0, .04, 1, 1])
    fig.text(.5, .015, "Output includes bounded predictions. RMSE uses available outputs only. Common colour scales across views.",
             ha="center", fontsize=9)
    fig.savefig(out/"figures/layout_performance.png", dpi=180)
    plt.close(fig)
    report = (out/"report.html").read_text(encoding="utf-8")
    for path in (out/"figures").glob("*.png"):
        report = report.replace(f'src="figures/{path.name}"',
                  'src="data:image/png;base64,'+base64.b64encode(path.read_bytes()).decode()+'"')
    standalone = out/"LED_배치_부분가림_실험결과.html"
    standalone.write_text(report, encoding="utf-8")
    complete = json.loads((out/"COMPLETE.json").read_text())
    complete["report_sha256"] = hashlib.sha256(standalone.read_bytes()).hexdigest()
    complete["presentation_postprocessor"] = "make_occlusion_brief.py"
    (out/"COMPLETE.json").write_text(json.dumps(complete,ensure_ascii=False,indent=2),encoding="utf-8")


def write_pdf(out, sim, real, paragraphs, interpretation, recovery_text, parity_text):
    """Write a portable Korean PDF without an office/browser dependency."""
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/mskim-matplotlib")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    from matplotlib.font_manager import FontProperties
    font_path = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    font = FontProperties(fname=str(font_path)) if font_path.exists() else FontProperties()
    def width(s):
        return sum(2 if unicodedata.east_asian_width(c) in "WF" else 1 for c in s)
    def wrap(text, limit=98):
        lines, line = [], ""
        for word in text.split():
            trial = (line+" "+word).strip()
            if line and width(trial) > limit:
                lines.append(line); line = word
            else:
                line = trial
        if line:
            lines.append(line)
        return lines
    with PdfPages(out/"LED_가림_추가실험_요약.pdf") as pdf:
        fig = None
        y = 0.
        page = 0
        def new_page():
            nonlocal fig, y, page
            if fig is not None:
                pdf.savefig(fig); plt.close(fig)
            page += 1
            fig = plt.figure(figsize=(8.27, 11.69), facecolor="white")
            fig.text(.92, .035, str(page), ha="right", fontsize=8, fontproperties=font)
            y = .94
        def text_block(text, size=9.5, heading=False):
            nonlocal y
            lines = wrap(text, 98 if size <= 10 else 78)
            dy = .019 if size <= 10 else .026
            if y-len(lines)*dy < .07:
                new_page()
            for line in lines:
                fig.text(.07, y, line, va="top", fontsize=size, fontproperties=font,
                         color="#193149" if heading else "#202936")
                y -= dy
            y -= .012
        def metric_table(rows, synthetic):
            nonlocal y
            labels = ["가림 수", "PnP\n산출 %", "최종\n출력 %", "예측\n출력 %p"]
            keys = ["hidden_count", "pnp_percent", "output_percent", "prediction_percent"]
            if synthetic:
                labels += ["위치 RMSE\nmm", "회전 RMSE\n°", "50mm·5°\n이내 %"]
                keys += ["output_position_rmse_mm", "output_rotation_rmse_deg", "output_good_percent_all_callbacks"]
            height = .13
            if y-height < .07:
                new_page()
            ax = fig.add_axes([.07, y-height, .86, height]); ax.axis("off")
            cells = [[str(r[k]) if k == "hidden_count" else n(r[k]) for k in keys] for r in rows]
            tab = ax.table(cellText=cells, colLabels=labels, cellLoc="center", bbox=[0, 0, 1, 1])
            tab.auto_set_font_size(False)
            for (row, col), cell in tab.get_celld().items():
                cell.get_text().set_fontproperties(font)
                cell.get_text().set_fontsize(7.5)
                cell.set_edgecolor("#becbd8")
                if row == 0:
                    cell.set_facecolor("#eaf0f7")
            y -= height+.025
        new_page()
        text_block("LED 배치·부분 가림 추가 실험", 19, True)
        text_block("2026-11-18 | 최종 제출본 7.1절 및 표 5 피드백 반영")
        text_block("실제 관측 로그의 LED 제거 재현 22회 + GT 시뮬레이션 792회 완료. 실물 LED를 새로 가린 촬영 결과는 포함하지 않는다.")
        text_block("GT 시뮬레이션: 가림 구간 성능", 12, True)
        metric_table(sim, True)
        text_block("4개 배치 × 3개 관측 위치 × 3개 시드를 합친 값이다. 1개 가림 6종·2개 가림 15종을 모두 시험했다. RMSE는 출력 존재 시점만의 값이며, 마지막 열은 결측도 실패로 포함한다. 예측은 측정 없이 최대 250 ms 유지한 출력이다.")
        text_block("배치·관측 위치에 따른 차이", 12, True)
        text_block(interpretation)
        text_block("기존 실물 관측 재현: 출력 연속성", 12, True)
        metric_table(real, False)
        text_block("6mark4 전체 녹화 중 [5,20) s에 관측 제거를 적용했다. 원래부터 LED 관측이 누락된 시점도 포함했다. 외부 GT가 없어 실물 결과의 RMSE를 계산하지 않았다.")
        text_block("가림 해제 후 첫 PnP 산출", 12, True)
        text_block(recovery_text)
        new_page()
        text_block("논문에 반영할 결과 문장", 15, True)
        for paragraph in paragraphs:
            text_block(paragraph)
        text_block("재현 점검 및 해석 범위", 12, True)
        text_block(parity_text)
        text_block("무잡음 GT 위치 복원 오차 약 0.0002 mm, 4점 미만 시 PnP 중단, 250 ms 예측 한계를 검증했다. 모든 본 실험 출력에서 대응점 수·재투영 오차 한계·결측 처리·시간 일관성을 검사했다.")
        text_block("표 5의 물리적 가림 촬영과 가림 시작·해제 시각 기록, 검출·ID 재획득 시간, 실제 배치 변경 및 외부 GT 정확도 검증은 후속 과제다. 시뮬레이션은 LED 발광 방향과 자가 가림을 모델링하지 않았다.")
        text_block("세부 조합·그림: LED_배치_부분가림_실험결과.html / 원시 지표: metrics_by_run_phase.csv / 전체 조건·해시: experiment_spec.json")
        if fig is not None:
            pdf.savefig(fig); plt.close(fig)


def read_csv(path):
    with path.open(encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def n(value, places=2):
    return f"{float(value):.{places}f}" if value is not None else "—"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_dir", type=Path)
    args = parser.parse_args()
    out = args.result_dir.resolve()
    assert (out/"COMPLETE.json").exists(), "Only completed experiments may be summarized"
    data = json.loads((out/"summary.json").read_text())
    spec = json.loads((out/"experiment_spec.json").read_text())
    assert spec["profile"] == "full"
    refresh_performance_figure(out, data)
    overall = data["overall"]
    sim = sorted([r for r in overall if r["source"] == "simulation"], key=lambda r:r["hidden_count"])
    real = sorted([r for r in overall if r["source"] != "simulation"], key=lambda r:r["hidden_count"])
    sim_groups = [r for r in data["grouped"] if r["source"] == "simulation" and r["hidden_count"] == 2]
    best = max(sim_groups, key=lambda r:r["output_good_percent_all_callbacks"])
    worst = min(sim_groups, key=lambda r:r["output_good_percent_all_callbacks"])
    mask_rows = [r for r in read_csv(out/"summary_by_mask.csv") if r["source"] == "simulation" and int(r["hidden_count"]) == 2]
    best_mask = max(mask_rows, key=lambda r:float(r["output_good_percent_all_callbacks"]))
    worst_mask = min(mask_rows, key=lambda r:float(r["output_good_percent_all_callbacks"]))
    rec_sim = next(r for r in data["recovery"] if r["source"] == "simulation")
    rec_real = next(r for r in data["recovery"] if r["source"] != "simulation")
    labels = {"original":"기존 배치", "compact_xy":"XY 폭 절반", "shallow_z":"높이 폭 1/4", "staggered":"비대칭 3D 배치"}
    views = {"front_1500":"정면 1.5 m", "oblique_1500":"사선 1.5 m", "front_2500":"정면 2.5 m"}
    summary_paragraph = (
        f"LED 배치 및 부분 가림 영향을 확인하기 위해 4개 6-LED 배치, 3개 카메라 관측 위치, "
        f"무가림·1개 가림 6종·2개 가림 15종과 난수 시드 3개를 조합한 792회의 GT 시뮬레이션을 수행하였다. "
        f"시뮬레이션은 100 Hz, 6 s이며 [2,4) s에 가림을 적용하고, 픽셀 잡음 σ=0.5 px와 "
        f"LED별 관측 시각 지터 U(−1,+1) ms를 주입하였다. "
        f"실제 구현과 같은 PnP·Ceres(window=5)와 기본 시간 필터를 사용하였다. "
        f"가림 구간에서 0·1·2개 가림의 PnP 산출 비율은 각각 "
        f"{n(sim[0]['pnp_percent'])}%, {n(sim[1]['pnp_percent'])}%, {n(sim[2]['pnp_percent'])}%였으며, "
        f"최종 출력 비율은 {n(sim[0]['output_percent'])}%, {n(sim[1]['output_percent'])}%, {n(sim[2]['output_percent'])}%였다. "
        f"2개 가림의 최종 출력 중 전체 처리 시점 대비 {n(sim[2]['prediction_percent'])}%p는 "
        f"PnP 측정 없이 유지한 예측이었다. "
        f"출력 존재 시점의 필터 위치 RMSE는 각각 {n(sim[0]['output_position_rmse_mm'])}, "
        f"{n(sim[1]['output_position_rmse_mm'])}, {n(sim[2]['output_position_rmse_mm'])} mm였다. "
        f"결측을 실패로 포함한 50 mm·5° 동시 만족 출력 비율은 2개 가림에서 "
        f"{n(sim[2]['output_good_percent_all_callbacks'])}%였다. "
        f"따라서 출력 연속성과 정확도를 구분하여 해석해야 한다."
    )
    real_paragraph = (
        f"실제 녹화 6mark4에서 저장한 14,266개 처리 시점의 LED 2D 관측을 이용하여, "
        f"첫 처리 시점 기준 [5,20) s에 동일한 LED 관측 제거 조건 22종을 적용하였다. "
        f"가림 구간의 0·1·2개 관측 제거에서 PnP 산출 비율은 각각 {n(real[0]['pnp_percent'])}%, "
        f"{n(real[1]['pnp_percent'])}%, {n(real[2]['pnp_percent'])}%, 최종 출력 비율은 각각 "
        f"{n(real[0]['output_percent'])}%, {n(real[1]['output_percent'])}%, {n(real[2]['output_percent'])}%였다. "
        f"2개 제거 시 예측 출력은 전체 처리 시점의 {n(real[2]['prediction_percent'])}%였다. "
        f"이 실험은 검출·ID 추적 이후의 관측 제거 재현이므로 물리적 가림 촬영이나 RAW 이벤트 재디코딩 결과가 아니다. "
        f"외부 GT가 없어 실제 데이터에서 절대 정확도 향상을 주장하지 않으며, "
        f"관측 해제 후 첫 PnP까지의 시간은 검출기의 ID 재획득 시간이 아니다."
    )
    interpretation = (
        f"2개 가림의 15가지 위치 조합과 3개 시드를 합친 50 mm·5° 이내 출력 비율은 "
        f"{labels[best['layout']]}·{views[best['view']]}에서 {n(best['output_good_percent_all_callbacks'])}%였고, "
        f"{labels[worst['layout']]}·{views[worst['view']]}에서 {n(worst['output_good_percent_all_callbacks'])}%였다. "
        f"같은 개수의 LED가 남아도 공간 배치와 관측 위치에 따라 성능이 달라졌다. "
        f"이는 배치와 시점을 바꿔 확인한 합성 조건의 결과이며 실물 배치 변경을 검증한 것은 아니다."
    )
    text = "LED 배치·부분 가림 추가 실험: 논문 삽입용 초안\n\n"+summary_paragraph+"\n\n"+interpretation+"\n\n"+real_paragraph
    text += ("\n\n기존 최종본 7.1절의 ‘실험 설계 단계’ 문장은 위와 같은 수행 결과로 보완할 수 있다. "
             "다만 ‘실제 가림 촬영을 완료했다’고 수정하면 안 된다. 물리적 가림과 검출기 재획득 실험은 여전히 후속 과제다.\n")
    (out/"논문삽입문_추가실험.txt").write_text(text, encoding="utf-8")
    def table(rows, columns):
        s = '<table><tr>'+''.join('<th>'+html.escape(label)+'</th>' for key,label in columns)+'</tr>'
        for row in rows:
            s += '<tr>'+''.join('<td>'+html.escape(n(row[key]) if isinstance(row[key],float) else str(row[key]))+'</td>' for key,label in columns)+'</tr>'
        return s+'</table>'
    columns = [("hidden_count","가림 수"),("pnp_percent","PnP %"),("output_percent","최종 출력 %"),
               ("prediction_percent","예측 %p"),("output_position_rmse_mm","필터 위치 RMSE mm"),
               ("output_rotation_rmse_deg","필터 회전 RMSE °"),("output_good_percent_all_callbacks","50mm·5° 이내 %")]
    report = '''<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>LED 배치·부분 가림 추가 실험 요약</title>
<style>@page{size:A4;margin:16mm}body{font-family:"Noto Sans CJK KR",sans-serif;font-size:10pt;line-height:1.55;color:#172536}h1{font-size:20pt}h2{font-size:13pt;margin-top:20px}table{border-collapse:collapse;width:100%;font-size:8pt;margin:12px 0}th,td{border:1px solid #bfc9d5;padding:6px;text-align:right}th{background:#edf2f7}p{margin:8px 0}.note{background:#fff4d9;padding:10px}.page{page-break-before:always}</style></head><body>
<h1>LED 배치·부분 가림 추가 실험</h1><p>2026-11-18 · 최종 제출본 7.1절 및 표 5의 피드백 반영</p>
<p class="note">기존 실제 관측의 LED 제거 재현 22회 + GT 시뮬레이션 792회 완료.<br>실물 LED를 새로 가린 촬영 결과는 포함하지 않는다.</p>'''
    report += '<h2>GT 시뮬레이션: 가림 중 성능</h2>'+table(sim, columns)
    report += '<p>4개 배치 × 3개 관측 위치 × 시드 3개를 합친 값이다. 0·1·2개 가림마다 1·6·15가지 LED 조합을 모두 시험했다. 위치·회전 RMSE는 출력이 존재하는 시점만의 조건부 값이다. 마지막 열은 결측을 실패로 포함한다. 예측은 PnP 없이 유지한 출력이며 최대 250 ms로 제한했다.</p>'
    report += '<h2>같은 2개 가림이어도 배치·관측 위치에 따라 달라짐</h2><p>'+html.escape(interpretation)+'</p>'
    report += '<p>가장 낮은 정확 출력 비율의 개별 조합: '+html.escape(labels[worst_mask['layout']]+" / "+views[worst_mask['view']]+" / 가린 ID "+worst_mask['hidden_ids'])+f". 3개 시드 합산 정확 출력 비율 {float(worst_mask['output_good_percent_all_callbacks']):.2f}%.</p>"
    report += '<h2>기존 실물 관측 재현: 가림 중 출력 연속성</h2>'+table(real, columns[:4])
    report += '<p>6mark4 전체 녹화에서 [5,20) s에 관측 제거를 적용했다. 원래부터 관측이 누락된 시점도 포함하며, 각 조건은 이번에 재계산한 무가림 기준과 비교한다. 외부 GT가 없어 실물 데이터의 RMSE는 계산하지 않았다.</p>'
    report += '<h2>가림 해제 후 첫 PnP 산출</h2>'
    report += f"<p>시뮬레이션: 중앙값 {n(rec_sim['median_ms'],3)} ms, 최대 {n(rec_sim['max_ms'],3)} ms. "
    report += f"실물 관측 재현: 중앙값 {n(rec_real['median_ms'],3)} ms, 최대 {n(rec_real['max_ms'],3)} ms. "
    report += f"관측 종료까지 PnP가 나오지 않은 실행은 각각 {rec_sim['censored']}회, {rec_real['censored']}회다. "
    report += '이 값에는 가림 중에도 PnP가 유지된 조건이 포함되며, 검출·ID 재획득 시간은 아니다.</p>'
    report += '<div class="page"></div><h2>논문에 반영할 결과 문장</h2><p>'+html.escape(summary_paragraph)+'</p><p>'+html.escape(interpretation)+'</p><p>'+html.escape(real_paragraph)+'</p>'
    parity = data['historical_baseline']
    report += f"<h2>재현 점검</h2><p>원래 처리 시점 {parity['callbacks']:,}개를 모두 보존했다. 기존 로그의 PnP {parity['original_pnp_count']:,}개, 이번 무가림 재현 {parity['replay_pnp_count']:,}개이며 성공 여부가 다른 시점은 {parity['availability_disagreements']}개였다. "
    report += f"공통 시점의 위치 차이 중앙값 {n(parity['common_position_difference_median_mm'],4)} mm, P95 {n(parity['common_position_difference_p95_mm'],4)} mm였다. 저장된 UV 좌표 반올림과 재실행 환경 차이가 있어 과거 결과와의 완전 동일성을 전제로 삼지 않았다. 모든 가림 조건은 이번에 재계산한 무가림 기준과 비교했다.</p>"
    report += '<p>기본 검증: 무잡음 GT 위치 복원 오차 약 0.0002 mm, 4점 미만 시 PnP 중단, 250 ms 예측 한계 확인. 본 실험의 모든 출력에서 대응점 수·재투영 오차 한계·결측 처리·타임스탬프 일관성을 검사했다.</p>'
    report += '<h2>남은 실물 검증</h2><p>표 5의 물리적 가림 촬영, 가림 시작·해제 시각 기록, ID 추적 재획득 시간 측정은 추가 촬영이 필요하다. 실제 배치 변경과 외부 GT 정확도 검증도 아직 수행하지 않았다. 시뮬레이션의 발광 방향·자가 가림·노이즈 모델 한계를 명시한다.</p>'
    report += '<p>세부 조합·그래프: LED_배치_부분가림_실험결과.html<br>전체 수치: summary_by_mask.csv 및 metrics_by_run_phase.csv<br>재현 조건·해시: experiment_spec.json</p></body></html>'
    (out/"실험결과_요약.html").write_text(report, encoding="utf-8")
    recovery_text = (f"시뮬레이션 중앙값 {n(rec_sim['median_ms'],3)} ms, 최대 {n(rec_sim['max_ms'],3)} ms. "
                     f"실물 관측 재현 중앙값 {n(rec_real['median_ms'],3)} ms, 최대 {n(rec_real['max_ms'],3)} ms. "
                     f"종료까지 미산출은 각각 {rec_sim['censored']}회·{rec_real['censored']}회다. "
                     "가림 중에도 PnP가 유지된 조건을 포함하며, 검출·ID 재획득 시간은 아니다.")
    parity_text = (f"기존 PnP {parity['original_pnp_count']:,}개, 재현 {parity['replay_pnp_count']:,}개. "
                   f"산출 여부가 다른 시점 {parity['availability_disagreements']}개. 공통 시점 위치 차이 중앙값 "
                   f"{n(parity['common_position_difference_median_mm'],4)} mm, P95 "
                   f"{n(parity['common_position_difference_p95_mm'],4)} mm. 저장 UV 좌표 반올림과 재실행 환경 차이 때문에 과거 결과와 완전 동일성을 전제하지 않고, 이번에 재계산한 무가림 기준과 비교했다.")
    write_pdf(out, sim, real, [summary_paragraph, interpretation, real_paragraph],
              interpretation, recovery_text, parity_text)
    (out/"brief_source_sha256.txt").write_text(hashlib.sha256(Path(__file__).read_bytes()).hexdigest()+"  "+str(Path(__file__).resolve())+"\n")
    print(text)


if __name__ == "__main__":
    main()
