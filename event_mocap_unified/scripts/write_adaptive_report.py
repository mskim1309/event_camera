#!/usr/bin/env python3
"""Prepare the position-filter remedy report and an evidence-preserving paper."""
from pathlib import Path
import csv
import json
import shutil

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'thesis_results/adaptive_delay_20261118'
PAPER=OUT/'manuscript_v4'
LABELS={'R0':'원시 PnP','R1_default':'기존 필터','CV_lowlag':'저지연 설정',
        'OneEuro_3D':'속도 적응 평활','Residual_blend':'잔차 기반 혼합'}


def get(fs,kind,method,f=0):
    return next(r for r in DATA if r['fs']==fs and r['kind']==kind and r['method']==method and r['frequency_hz']==f)


def fmt(v,d=2):return f'{v:.{d}f}'


def section():
    table=[]
    for fs in [100,500]:
        for m,label in LABELS.items():
            r=get(fs,'sine',m,4);s=get(fs,'static',m);b=get(fs,'burst',m)
            table.append(f"{fs} & {label} & {fmt(r['position_phase_delay_ms'])} & {fmt(r['position_rmse_mm'])} & "
                f"{fmt(r['position_amplitude_ratio'],3)} & {fmt(s['static_centered_std_mm'])} & {fmt(b['position_rmse_mm'])}"+r' \\')
        if fs==100:table.append(r'\midrule')
    a=get(100,'sine','R1_default',4);b=get(100,'sine','CV_lowlag',4);r=get(100,'sine','R0',4)
    s0=get(100,'static','R1_default');s1=get(100,'static','CV_lowlag');sr=get(100,'static','R0')
    a5=get(500,'sine','R1_default',4);b5=get(500,'sine','CV_lowlag',4)
    e=get(100,'sine','OneEuro_3D',4);e5=get(500,'sine','OneEuro_3D',4)
    t=r'''\subsection{저지연 위치 출력의 보완 실험}
\label{sec:adaptive_remedy}

앞선 결과에서 확인한 동적 오차가 특정 시간 필터 설정에 의한 것인지 평가하기 위해, 위치 출력에 한정한 저지연 후보 세 가지를 추가 비교하였다. 기존 결과에서 확인한 한계를 유지한 상태에서 후보를 비교하였으며, 회전 및 관측 누락 중 예측 성능까지 개선되었다고 가정하지 않았다.

\textbf{후보와 설정.} 첫째, 기존 등속도 칼만 필터에서 과정 가속도 표준편차만 10,000에서 160,000\,mm/s$^2$로 높인 저지연 설정을 비교하였다. 측정 표준편차 15\,mm와 게이트는 유지하여 현재 측정을 더 빠르게 반영하도록 하였다. 이 값은 필터의 조정 파라미터이며 실측 가속도 표준편차를 뜻하지 않는다. 둘째, 속도가 증가하면 차단 주파수를 높이는 1\,Euro 필터~\cite{casiez2012}의 원리를 3차원 위치에 적용하였다. 원시 위치의 후방 차분 속도 벡터를 3\,Hz로 평활한 뒤 그 크기로 공통 차단 주파수 $f_c=1+0.3\|\hat v\|$를 정하고, $\alpha=2\pi f_c\Delta t/(1+2\pi f_c\Delta t)$로 위치를 갱신하였다. 위치 단위는 mm, 속도 단위는 mm/s이다. 이 방법은 미리 주어진 운동 종류나 GT 속도를 사용하지 않는다.

셋째, 원시 위치 $z_k$와 기존 필터 위치 $\hat C_k$의 잔차 $e_k=\hat C_k-z_k$를 시정수 40\,ms로 인과적으로 평활하여 $m_k$를 구하고, 다음과 같이 출력에 반영하였다.
\begin{equation}
 w_k=\frac{1}{1+(\|m_k\|/(4\,\mathrm{mm}))^4},\qquad
 C_k=z_k+w_ke_k.
\end{equation}
잔차 평균이 지속적으로 커지면 원시 위치의 비중이 증가하고, 잔차 평균이 작으면 기존 필터 출력에 가까워진다. 모든 후보는 현재와 과거의 PnP 측정만 사용하였다. 100\,Hz와 500\,Hz에서 동일한 파라미터를 사용했으며, 평가 조건별로 방법이나 파라미터를 바꾸지 않았다.

\textbf{별도 평가 조건.} 기존 데이터에서 후보 설정을 정한 뒤 파라미터를 고정하고, 설정 탐색에 사용하지 않은 시드 101--103으로 48회를 추가 실행하였다. 100\,Hz와 500\,Hz에서 1, 4\,Hz 운동을 다시 생성하고, 새로운 0.75, 3, 6\,Hz 운동과 정지, 정지·반전, 비주기적 운동 전환을 포함하였다. 비주기 조건은 정지, 1.5\,Hz 운동, 3\,Hz 운동, 정지, 1--5\,Hz 주파수 증가 운동, 정지의 순서이며 경계의 위치와 속도가 연속이 되도록 0.2\,s 포락선을 적용하였다. 카메라, LED 배치, 운동 진폭, 0.5\px{} 잡음과 $\pm1$\,ms 관측 시각 차이는 앞선 실험과 같으며, 각 실행의 초기 4\,s를 제외하였다. 총 345,600개 처리 시점 중 PnP가 존재한 시점은 345,599개였다. 후보는 동일한 PnP 측정을 입력받았으며, 정확도와 위상은 모든 방법에 공통인 측정 시점에서 평가하였다. 아래 수치는 새 난수 시드의 결과이므로 앞선 표의 수치와 소폭 다르다.

\begin{figure*}[t]
\centering
\includegraphics[width=\textwidth]{figs/adaptive_delay_performance.pdf}
\caption{별도 평가 조건에서 저지연 위치 출력 후보의 지연·오차·정지 변동 비교. 위치 위상 지연은 GT의 $x$ 성분 대비 값이며 RMSE는 동일 시점의 3차원 위치 오차이다. 정지 변동은 평균 제거 위치 잔차의 벡터 RMS이다. 파라미터는 새 평가 입력 생성 전에 고정하였다. 점·막대는 시드 3개의 평균, 오차막대는 최소--최대 범위이다. 측정 누락 중 예측과 회전은 이 그림의 평가 대상이 아니다.}
\label{fig:adaptive_performance}
\end{figure*}

\begin{table*}[t]
\centering\small
\caption{새 평가 시드에서의 위치 출력 비교. 지연·동적 RMSE·진폭비는 4\,Hz 운동, 정지 변동은 정지 조건, 전환 RMSE는 비주기 조건의 결과이다. 각 값은 시드 3개의 지표 평균이다.}
\label{tab:adaptive_remedy}
\begin{tabular}{rlrrrrr}
\toprule
\shortstack{처리 빈도\\(Hz)} & 방법 & \shortstack{위상 지연\\(ms)} & \shortstack{동적 RMSE\\(mm)} & 진폭비 & \shortstack{정지 변동\\(mm)} & \shortstack{전환 RMSE\\(mm)} \\
\midrule
@TABLE@
\bottomrule
\end{tabular}
\end{table*}

\textbf{지연과 정확도의 개선.} 그림~\ref{fig:adaptive_performance}와 표~\ref{tab:adaptive_remedy}에서 100\,Hz 처리의 4\,Hz 운동에 대한 기존 필터의 위치 지연 @A_LAG@\,ms와 RMSE @A_RMSE@\,mm는 저지연 설정에서 각각 @B_LAG@\,ms와 @B_RMSE@\,mm로 감소하였다. 원시 PnP의 위치 RMSE @RAW_RMSE@\,mm보다도 작았다. 500\,Hz 처리에서는 기존 @A5_LAG@\,ms와 @A5_RMSE@\,mm가 각각 @B5_LAG@\,ms와 @B5_RMSE@\,mm로 감소하였다. 다만 500\,Hz 처리의 6\,Hz 운동에서는 저지연 설정의 지연이 @B6_LAG@\,ms였으므로 모든 운동에서 1\,ms 미만이라고 일반화할 수는 없다.

속도 적응 평활의 4\,Hz 위치 지연은 100\,Hz 처리에서 @E_LAG@\,ms, 500\,Hz 처리에서 @E5_LAG@\,ms였고, 위치 RMSE는 각각 @E_RMSE@, @E5_RMSE@\,mm였다. 잔차 기반 혼합도 빠른 운동의 위상 지연과 진폭 증폭을 크게 줄였지만, 빠른 운동에서는 원시 PnP와 비슷한 RMSE를 보였다. 따라서 출력이 원시 위치에 가까워져 지연이 작아지는 효과와 실제 GT 오차 감소를 구분해야 한다.

\textbf{정지 변동 및 강건성과의 절충.} 100\,Hz 정지 조건에서 기존 필터의 위치 변동 @S0@\,mm는 저지연 설정에서 @S1@\,mm로 증가하였다. 원시 PnP의 @SR@\,mm보다는 작지만 기존 필터만큼 강한 평활은 제공하지 않는다. 잔차 기반 혼합은 정지 변동을 100\,Hz에서 @BS100@\,mm, 500\,Hz에서 @BS500@\,mm로 유지했으나, 원시 측정에 섞인 큰 이상치에 취약하였다.

이를 분리하기 위해 영상 투영 이후의 포즈에 인위적으로 100\,mm 위치 이상치와 10--300\,ms 측정 누락을 넣은 민감도 검사 56조건을 추가하였다. 정지·100\,Hz·축별 잡음 5\,mm 조건에서 한 프레임 이상치가 출력에 더한 최대 변화는 기존 필터 18.92\,mm, 저지연 설정 76.07\,mm, 속도 적응 평활 95.96\,mm, 잔차 기반 혼합 99.71\,mm였다. 이 검사는 실제 이상치 발생률을 뜻하지 않지만, 지연 감소만으로 강건성이 개선되었다고 볼 수 없음을 보여 준다. 또한 4\,Hz 운동에서 50\,ms 동안 측정이 누락되었을 때 기존 필터와 저지연 설정의 예측 RMSE는 각각 39.32, 65.12\,mm였다. 속도 적응 평활과 잔차 혼합은 이 시험에서 측정 누락 중 출력을 생성하지 않았으므로 예측 오차가 작은 방법으로 해석하지 않았다. 앞선 가림 실험의 예측 결과를 새 후보에 그대로 적용할 수 없다.

\textbf{실측 상대 지연과 적용 범위.} 기존 실측의 동일한 원시 측정으로 다시 재생하고, 앞선 실측 분석과 같은 고정 공통 표본·0.5\,ms 탐색 간격을 사용한 결과 위치 상대 지연은 기존 필터 4.5\,ms, 저지연 설정 1.0\,ms, 속도 적응 평활 0.5\,ms, 잔차 기반 혼합 0.0\,ms였다. 실측에는 외부 GT가 없으며, 원시 위치를 그대로 출력해도 상대 지연은 정의상 0이다. 따라서 이 정렬값만으로 절대 정확도나 종단 지연을 주장하지 않았다. 특히 약 2\,ms인 표본 간격보다 작은 탐색 결과는 물리적 시간 정확도를 입증하지 않는다.

이 결과는 약 20\,ms의 동적 지연이 모든 시간 필터에 필연적으로 발생하는 값이 아니라, 시험한 운동과 기존 설정의 조합에서 나타난 한계임을 보여 준다. 현재 검증 범위에서는 저지연 설정이 비교적 간단한 보완안이며, 속도 적응형 출력도 대안이 될 수 있다. 실제 적용 전에는 측정의 기하학적 신뢰도와 이상치 처리, 관측 누락 중의 출력 정책을 함께 검증해야 한다. 이번 보완은 위치 측정이 존재하는 시점의 비교이며, 회전 지연이나 전체 시스템의 종단 지연을 해결한 결과로 확대하지 않았다.
'''
    values={'TABLE':'\n'.join(table),'A_LAG':fmt(a['position_phase_delay_ms']),'A_RMSE':fmt(a['position_rmse_mm']),
        'B_LAG':fmt(b['position_phase_delay_ms']),'B_RMSE':fmt(b['position_rmse_mm']),'RAW_RMSE':fmt(r['position_rmse_mm']),
        'A5_LAG':fmt(a5['position_phase_delay_ms']),'A5_RMSE':fmt(a5['position_rmse_mm']),
        'B5_LAG':fmt(b5['position_phase_delay_ms']),'B5_RMSE':fmt(b5['position_rmse_mm']),
        'B6_LAG':fmt(get(500,'sine','CV_lowlag',6)['position_phase_delay_ms']),
        'E_LAG':fmt(e['position_phase_delay_ms']),'E5_LAG':fmt(e5['position_phase_delay_ms']),
        'E_RMSE':fmt(e['position_rmse_mm']),'E5_RMSE':fmt(e5['position_rmse_mm']),
        'S0':fmt(s0['static_centered_std_mm']),'S1':fmt(s1['static_centered_std_mm']),'SR':fmt(sr['static_centered_std_mm']),
        'BS100':fmt(get(100,'static','Residual_blend')['static_centered_std_mm']),
        'BS500':fmt(get(500,'static','Residual_blend')['static_centered_std_mm'])}
    for key,value in values.items():t=t.replace('@'+key+'@',value)
    t=t.replace('영상 투영 이후의 포즈에 인위적으로',
        '영상·PnP 단계와 분리한 포즈 수준에서 기준 위치에 합성 잡음을 더하고, 인위적으로')
    t=t.replace('또한 4\\,Hz 운동에서 50\\,ms 동안',
        '또한 100\\,Hz 처리·축별 잡음 5\\,mm의 4\\,Hz 운동에서 50\\,ms 동안')
    assert '@' not in t
    return t


def main():
    addition=section()
    (OUT/'논문삽입문_저지연보완.tex').write_text(addition,encoding='utf-8')
    original=(PAPER/'v4_before_adaptive.tex').read_text()
    source=original
    anchor=r'\section{논의 및 한계}'
    assert source.count(anchor)==1
    source=source.replace(anchor,addition+'\n% =====================================================\n'+anchor)
    old='운동 주파수와 처리 주기에 따라 잡음, 지연, 진폭 및 과도 응답을 함께 확인해야 한다.'
    assert source.count(old)==1
    source=source.replace(old,old+' 별도 시드와 새로운 운동 조건으로 수행한 48회의 위치 보완 실험에서는 과정 잡음을 늘린 설정과 속도 적응 평활이 빠른 운동의 지연 및 GT 오차를 줄였다. 다만 정지 평활 성능과 큰 이상치 억제는 약해졌으므로, 저지연 위치 출력과 강건한 누락 예측을 구분해 평가해야 한다.')
    old='향후 과제는 다음과 같다.'
    assert source.count(old)==1
    source=source.replace(old,'위치 출력의 보완 실험에서는 저지연 설정으로 100\\,Hz 처리의 4\\,Hz 운동 지연을 약 0.43\\,ms로 줄였으나 정지 평활과 이상치 억제의 절충이 남았다. 향후 과제는 다음과 같다.')
    future=r'\item \textbf{지연·동적 응답의 일반화:}'
    start=source.index(future);end=source.index('\n',start)
    source=source[:start]+r'''\item \textbf{실측 종단 지연 및 통합 출력 정책 검증:} 센서 입력부터 결과 출력까지 단계별 시각을 기록하여 실제 종단 지연을 측정한다. 저지연 위치 출력, 회전 필터, 측정의 기하학적 신뢰도 판정, 관측 누락 시 예측·출력 중단 정책을 함께 구성하고, 급가속과 이상치·관측 누락이 동시에 발생하는 여러 실측 녹화에서 검증한다.'''+source[end:]
    old='실측의 원시 포즈와 필터 출력 사이 위치 상대 지연은 약 4.5\\,ms였다.'
    assert source.count(old)==1
    source=source.replace(old,old+' 추가로 새로운 시드 및 운동 조건 48회에서 위치 저지연 후보를 비교하여, 100\\,Hz 처리의 4\\,Hz 운동에서 위치 지연을 20.67에서 0.43\\,ms로, 위치 RMSE를 36.23에서 7.25\\,mm로 낮췄다. 이 보완은 정지 평활과 이상치 억제의 절충을 동반하였다.')
    bib=r"\bibitem{casiez2012} G. Casiez, N. Roussel, and D. Vogel, ``1 Euro filter: A simple speed-based low-pass filter for noisy input in interactive systems,'' in \textit{Proc. ACM CHI}, 2012, pp.~2527--2530."
    source=source.replace(r'\end{thebibliography}',bib+'\n'+r'\end{thebibliography}')
    source=source.replace(r'\begin{thebibliography}{8}',r'\begin{thebibliography}{9}')
    source=source.replace('\\small\n\\begin{thebibliography}{9}\\setlength{\\itemsep}{1pt}',
        '\\footnotesize\n\\begin{thebibliography}{9}\\setlength{\\itemsep}{0pt}')
    (PAPER/'v4.tex').write_text(source,encoding='utf-8')
    shutil.copy2(OUT/'figures/adaptive_delay_performance.pdf',PAPER/'figs/adaptive_delay_performance.pdf')
    preamble=original.split(r'\begin{document}')[0].replace('[10pt,a4paper,twocolumn]','[10pt,a4paper]')
    report=preamble+r'''\begin{document}
\begin{center}
{\Large\bfseries 저지연 위치 필터 보완 실험}\\[5pt]
{\normalsize 기존 설정 조정과 운동 적응형 출력의 별도 검증}\\[3pt]
{\small 2026년 11월 18일}
\end{center}
'''+addition.replace(r'\subsection{저지연 위치 출력의 보완 실험}',r'\section{저지연 위치 출력의 보완 실험}').replace('figs/adaptive_delay_performance.pdf','figures/adaptive_delay_performance.pdf').replace(r'\begin{figure*}[t]',r'\begin{figure}[htbp]').replace(r'\end{figure*}',r'\end{figure}').replace(r'\begin{table*}[t]',r'\begin{table}[htbp]').replace(r'\end{table*}',r'\end{table}')+r'''
\begin{thebibliography}{1}
'''+bib+r'''
\end{thebibliography}
\end{document}
'''
    (OUT/'저지연_위치필터_보완실험_요약.tex').write_text(report,encoding='utf-8')
    print(PAPER/'v4.tex')


if __name__=='__main__':
    DATA=json.loads((OUT/'summary.json').read_text());main()
