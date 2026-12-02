#!/usr/bin/env python3
"""Write the delay addendum and revise the supplied paper from saved results."""
from pathlib import Path
import json
import shutil

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'thesis_results/delay_quantification_20261118'
PAPER=OUT/'manuscript_v4'


def result(kind,fs,method,f=0.):
    return next(r for r in DATA if r['kind']==kind and r['fs']==fs and r['method']==method and r['frequency_hz']==f)


def n(value,digits=2):
    return f'{value:.{digits}f}'


def build_section():
    table='\n'.join(f"{fs} & {f:g} & {n(result('sine',fs,'R1_default',f)['position_phase_delay_ms'])} & "
        f"{n(result('sine',fs,'R1_default',f)['rotation_phase_delay_ms'])} & "+' & '.join(
            n(result('sine',fs,m,f)['position_rmse_mm']) for m in ['R0','R1_default','EMA_matched_1hz'])+r' \\'
        for fs,freq in [(100,[.25,.5,1.,2.,4.]),(500,[1.,2.,4.])] for f in freq)
    labels={'R0':'R0 (원시 PnP)','R1_default':'R1 (기본 시간 필터)','EMA_matched_1hz':'1 Hz에서 지연을 맞춘 EMA'}
    static='\n'.join(labels[m]+' & '+' & '.join(n(result('static',fs,m)[key],3) for fs in [100,500]
        for key in ['static_position_centered_std_mm','static_rotation_centered_std_deg'])+r' \\'
        for m in labels)
    section=r'''\section{시간 필터의 추종 지연과 동적 오차}
\label{sec:delay}

\subsection{실험 조건과 비교 방법}

시간 필터의 안정화 효과가 빠른 운동에서도 유지되는지 확인하기 위해, GT를 아는 주기 운동과 정지·방향 전환 운동을 추가하였다. 기존 6-LED 배치와 카메라 보정값을 사용하고 관측 거리를 약 1.5\,m로 설정하였다. 이 실험에서는 LED를 가리지 않았다. 정현파 운동은 세계 좌표계의 카메라 위치 진폭을 $x,y,z$축에서 각각 80, 30, 20\,mm로 하고, $y$축 회전 진폭을 $3^\circ$로 설정하였다. $y,z$ 위치의 위상은 각각 0.6, 1.0\,rad로 두었다. 운동 주파수는 100\,Hz 처리에서 0.25, 0.5, 1, 2, 4\,Hz, 500\,Hz 처리에서 1, 2, 4\,Hz로 정하였다. $x$축 최대 속도는 약 0.126--2.011\,m/s, 최대 회전 속도는 약 4.71--75.40$^\circ$/s 범위이다. 실제 녹화의 처리 간격 중앙값이 약 2.019\,ms였으므로 500\,Hz 조건을 함께 평가하였다.

정지 조건과 정지·방향 전환 조건도 두 처리 주기에서 각각 평가하였다. 후자는 $x=+80$\,mm에서 0.25\,s 정지한 뒤 0.5\,s 동안 반주기 코사인으로 $-80$\,mm까지 이동하고, 다시 0.25\,s 정지한 뒤 0.5\,s 동안 복귀하는 1.5\,s 주기 운동이다. 회전각은 $x$ 위치에 비례하도록 하였다. 총 12개 운동·처리 주기 조건을 난수 시드 3개로 반복하여 36회, 230,400개 처리 시점을 생성하였다. 각 실행은 24\,s이며 초기 4\,s를 제외한 $[4,24)$\,s 구간을 평가하였다. LED 영상 좌표에는 표준편차 0.5\px{}의 독립 가우시안 잡음과 LED별 $\pm1$\,ms 균등 관측 시각 차이를 가정하였다. 이 분포는 센서에서 실측한 분포가 아닌 합성 입력 조건이다.

현재 C++ 구현의 PnP와 길이 5의 최적화 창을 그대로 사용하였다. 각 실행에서 얻은 동일한 원시 PnP 포즈를 기본 시간 필터(R1), 두 가지 필터 설정, 지수평활(EMA)에 재생하여 방법별 입력을 일치시켰다. 필터만의 응답을 분리하기 위해 잡음 없는 GT 포즈를 직접 입력한 대조 실험도 수행하였다. GT는 PnP나 필터 갱신에 전달하지 않았다. 기본 필터와 새 재생 도구의 출력은 위치 성분 기준 최대 $1.14\times10^{-12}$\,mm 차이로 일치하였다. 잡음 없는 투영 좌표 600개로 검사한 위치 복원 RMSE는 약 $1.78\times10^{-4}$\,mm였다.

\subsection{위상 기반 지연, 진폭 및 오차 지표}

정현파 운동의 위치 $x$와 $y$축 회전 성분에 각각 다음 모형을 최소제곱으로 적합하였다.
\begin{equation}
 s(t)=c+a\sin(2\pi f t)+b\cos(2\pi f t),\quad
 \phi=\operatorname{atan2}(b,a).
\end{equation}
GT 대비 위상 기반 추종 지연은
\begin{equation}
 \tau_f=\frac{\operatorname{wrap}(\phi_{\rm GT}-\phi_{\rm out})}{2\pi f}
\end{equation}
로 정의하였다. 양수는 출력의 지연, 음수는 위상 선행을 뜻한다. 회전 위상은 이 실험에서 작게 변화시킨 $y$축 Rodrigues 성분으로 계산하고, 회전 정확도는 전체 SO(3) 측지각으로 평가하였다. 위상 지연은 한 주기 범위에서 정의되는 신호 지표이며, 센서 입력부터 결과 표시까지의 종단 지연이나 실행 시간을 의미하지 않는다. 또한 출력 진폭과 GT 진폭의 비를 함께 계산하여 진폭 왜곡을 확인하였다. 알려진 $+20$\,ms와 $-10$\,ms 이동을 진폭·상수항 변화와 함께 주입한 신호에서 지연의 부호와 크기가 정확히 복원됨을 검증하였다.

위치 RMSE와 회전 RMSE는 시간을 이동해 보정하지 않고 동일 시점의 GT와 비교하였다. 방법 간 정확도 비교는 공통 PnP 측정 시점에 한정하였으며 예측만 있는 시점은 포함하지 않았다. 이번 합성 입력에서는 평가 구간의 모든 시점에 PnP가 생성되었고, 기본 필터의 측정 거부와 재초기화는 없었다. 따라서 여기서의 동적 오차 증가는 출력 누락에 의한 현상이 아니다.

EMA는 위치의 지수평활과 SO(3)의 최단 상대 회전에 대한 평활로 구현하고 $\alpha(\Delta t)=1-\exp(-\Delta t/T)$를 사용하였다. 별도의 잡음 없는 1\,Hz GT 포즈 입력에서 기본 필터의 위치·회전 위상 지연과 각각 일치하도록 시정수 $T$를 결정한 뒤, 모든 시험 주파수와 잡음 시드에서 고정하였다. 100\,Hz에서 위치·회전 시정수는 각각 6.322, 13.269\,ms이고, 500\,Hz에서는 각각 3.873, 0.681\,ms이다. 이때 100\,Hz의 기준 위치·회전 지연은 2.585, 8.861\,ms, 500\,Hz에서는 2.958, 0.112\,ms로 일치하였다. 이 비교는 \emph{1\,Hz에서 지연을 맞춘 비교}이며 다른 주파수에서도 지연이 같다고 가정하지 않는다.

\begin{figure*}[t]
\centering
\includegraphics[width=\textwidth]{figs/delay_performance.pdf}
\caption{운동 주파수에 따른 위상 기반 추종 지연과 동일 시점 GT 대비 RMSE. 위쪽은 위치 $x$와 $y$축 회전 성분의 위상 지연, 아래쪽은 전체 3차원 위치와 SO(3) 회전 RMSE이다. EMA의 시정수는 별도의 잡음 없는 1\,Hz 입력에서 기본 시간 필터의 위치·회전 지연과 각각 맞춘 뒤 고정하였다. 점선은 500\,Hz 처리의 기본 필터이며, 나머지는 100\,Hz 처리 결과이다. 점은 시드 3개의 평균, 오차막대는 최소--최대 범위이다.}
\label{fig:delay_performance}
\end{figure*}

\subsection{주파수와 처리 주기에 따른 결과}

\begin{table*}[t]
\centering\small
\caption{기본 필터의 위상 지연과 방법별 위치 RMSE. 시드 3개에서 얻은 지표의 평균이다. EMA는 각 처리 주기의 1\,Hz 기준으로 시정수를 고정하였다.}
\label{tab:delay_frequency}
\begin{tabular}{rrrrrrr}
\toprule
\shortstack{처리 주기\\(Hz)} & \shortstack{운동 주파수\\(Hz)} & \shortstack{R1 위치 지연\\(ms)} & \shortstack{R1 회전 지연\\(ms)} & \shortstack{R0 위치 RMSE\\(mm)} & \shortstack{R1 위치 RMSE\\(mm)} & \shortstack{EMA 위치 RMSE\\(mm)} \\
\midrule
@FREQUENCY_TABLE@
\bottomrule
\end{tabular}
\end{table*}

그림~\ref{fig:delay_performance}와 표~\ref{tab:delay_frequency}에서 기본 필터는 느린 운동의 위치 오차를 줄였으나, 빠른 운동에서는 추종 오차가 커졌다. 100\,Hz 처리의 1\,Hz 운동에서 R1의 위치 지연은 2.40\,ms이고 위치 RMSE는 R0의 7.76\,mm에서 4.88\,mm로 감소하였다. 반면 4\,Hz 운동에서는 위치·회전 지연이 각각 20.71, 18.30\,ms로 증가하고, 위치 RMSE는 R0의 8.66\,mm보다 큰 36.37\,mm였다. 같은 조건의 EMA 위치 RMSE는 8.09\,mm였다. 기본 필터의 4\,Hz 위치 진폭비는 1.171이므로, 이 오차에는 지연뿐 아니라 약 17.1\%의 진폭 증폭도 포함된다. 기본 필터의 정현파 적합 $R^2$는 위치·회전 모두 최소 0.9977 이상이었으나, 높은 적합도 자체가 진폭 왜곡이나 GT 오차가 작음을 뜻하지는 않는다.

500\,Hz 처리에서도 4\,Hz 위치 지연은 23.05\,ms, 위치 RMSE는 41.57\,mm, 위치 진폭비는 1.223이었다. 반면 같은 조건의 회전 지연은 1.26\,ms이고 회전 RMSE는 $0.199^\circ$로, 100\,Hz의 18.30\,ms와 $0.967^\circ$보다 작았다. 회전의 $\alpha,\beta$가 갱신 횟수마다 적용되므로 처리 주기를 바꾸면 응답 특성도 달라진다. 따라서 위치·회전을 하나의 지연값으로 요약하거나 100\,Hz의 결과를 실제 녹화의 약 500\,Hz 조건에 그대로 적용할 수 없다.

\begin{table*}[t]
\centering\small
\caption{정지 조건의 평균 제거 잔차 RMS. 위치는 3축 위치 잔차의 평균을 제거한 벡터 RMS, 회전은 GT 기준 상대 회전의 접공간 잔차 평균을 제거한 벡터 RMS이다. 편향과 운동 지연을 제외한 정지 출력 변동을 나타내며, 각 값은 시드 3개의 평균이다.}
\label{tab:delay_static}
\begin{tabular}{lrrrr}
\toprule
& \multicolumn{2}{c}{100\,Hz 처리} & \multicolumn{2}{c}{500\,Hz 처리} \\
\cmidrule(lr){2-3}\cmidrule(lr){4-5}
방법 & 위치 (mm) & 회전 ($^\circ$) & 위치 (mm) & 회전 ($^\circ$) \\
\midrule
@STATIC_TABLE@
\bottomrule
\end{tabular}
\end{table*}

표~\ref{tab:delay_static}는 정지 조건에서 기본 필터가 1\,Hz 지연을 맞춘 EMA보다 작은 출력 변동을 보였음을 나타낸다. 100\,Hz에서 위치 변동은 EMA의 6.225\,mm에서 R1의 3.798\,mm로, 회전 변동은 $0.175^\circ$에서 $0.142^\circ$로 감소하였다. 그러나 이 정지 조건의 이점이 고주파 운동의 작은 GT 오차를 보장하지는 않는다. 특히 이동 중의 RMSE는 잡음, 지연, 진폭 왜곡을 모두 포함하므로 이를 잡음 억제량만으로 해석하지 않았다.

\subsection{필터 설정과 정지·방향 전환의 영향}

기본 설정 $(\sigma_a,\alpha_R,\beta_R)=(10000,0.35,0.025)$에 대해, 평활을 강화한 설정 $(2500,0.20,0.010)$과 응답을 빠르게 한 설정 $(40000,0.55,0.080)$을 비교하였다. $\sigma_a$의 단위는 mm/s$^2$이며 측정 표준편차 15\,mm와 게이트는 고정하였다. 이들은 민감도 비교용 설정이며 시험 결과로 최적화한 값은 아니다.

100\,Hz 처리의 4\,Hz 운동에서 응답을 빠르게 한 설정은 위치 지연과 RMSE를 각각 3.92\,ms와 11.54\,mm로 낮췄다. 그러나 이 경우에도 원시 PnP 및 EMA보다 위치 RMSE가 컸다. 정지 위치 변동은 기본 설정의 3.798\,mm에서 5.037\,mm로 증가하였다. 평활을 강화한 설정은 정지 위치 변동을 2.753\,mm로 낮췄지만, 4\,Hz 위치 지연은 47.94\,ms, 위치 RMSE는 59.23\,mm로 커졌다. 또한 500\,Hz 처리의 4\,Hz 운동에서는 강화 설정이 각 시드에서 평가 구간 중 80회 재초기화되었다. 이 조건의 위상 적합은 위치 $R^2\approx0.886$--0.889로 낮아졌으므로, 단순히 일정한 시간만큼 늦는 응답으로 볼 수 없다.

정지·방향 전환 조건에서 기본 필터의 위치 RMSE는 100\,Hz 처리에서 R0의 7.70\,mm보다 작은 4.32\,mm였고, 500\,Hz에서는 7.65\,mm에서 3.09\,mm로 감소하였다. 잡음 없는 GT 포즈 직접 입력 대조군에서도 정지 직후 150\,ms 동안 위치가 목표를 지나치는 현상은 남았다. 100\,Hz에서 정지점 26개의 최대 초과량 중 최댓값은 기본 설정 3.70\,mm, 빠른 응답 설정 0.81\,mm, 강화 평활 설정 13.16\,mm였다. 이는 측정 잡음이 없어도 필터 내부 속도 예측으로 과도 응답이 생길 수 있음을 보여 준다.

\subsection{실제 녹화에서의 상대 지연}

외부 GT가 없는 기존 실측 녹화에서는 원시 포즈 R0와 기록된 필터 출력 R1 사이의 상대 신호 지연만 분석하였다. 예측만 있는 행을 제외한 12,895개 공통 측정 행으로부터 위치는 선형 보간, 회전은 최단 경로 quaternion 보간을 수행하였다. 10\,ms를 넘는 측정 공백은 보간하지 않았다. 위치는 $\|C_{R0}(t)-C_{R1}(t+\tau)\|^2$, 회전은 두 회전의 측지각 제곱의 평균을 최소화하였다. $\tau$는 $[-100,200]$\,ms에서 0.5\,ms 간격으로 탐색하였다. 모든 후보 지연에서 동일한 11,311개 목표 시점을 사용하여 시간 이동마다 평가 표본이 달라지는 영향을 배제하였다.

위치의 상대 지연은 4.5\,ms였으며, 서로 겹치지 않는 5\,s 구간 5개에서는 2.5--7.0\,ms였다. 동일한 고정 표본에서 두 출력의 위치 차이 RMS는 시간 이동 전 10.66\,mm, 이동 후 10.38\,mm였다. 이는 원래 측정 행 전체에서 얻은 13.3\,mm와 표본·보간 조건이 다른 값이다. 차이가 대부분 남았으므로 R0--R1 차이를 전부 지연으로 설명할 수 없다. 회전의 상대 지연 최솟값은 0.5\,ms였으나, 이는 약 2\,ms인 원래 표본 간격보다 작으므로 물리적 시간 정확도나 GT 대비 지연으로 해석하지 않았다. 이러한 상대 정렬값에는 잡음 억제, 게이팅, 진폭 변화의 영향이 섞이며, 센서·추적·PnP·통신의 종단 지연과 구분해야 한다.
'''
    section=section.replace('처리 주기','처리 빈도')
    section=section.replace('GT는 PnP나 필터 갱신에 전달하지 않았다.',
        '영상 좌표를 입력한 주 실험에서는 GT를 PnP나 필터 갱신에 전달하지 않았다.')
    section=section.replace('잡음 없는 투영 좌표 600개로 검사한', '잡음 없는 투영 입력 600시점으로 검사한')
    section=section.replace('회전의 상대 지연 최솟값은', '회전의 상대 지연 추정값은')
    section=section.replace('실제 녹화의 처리 간격 중앙값이',
        '4\\,Hz 조건의 $x$축 최대 가속도는 약 50.53\\,m/s$^2$로, 빠른 가속에 대한 스트레스 조건을 포함한다. 실제 녹화의 처리 간격 중앙값이')
    section=section.replace('응답 특성도 달라진다.',
        '응답 특성도 달라진다. 위치 필터의 과정 공분산도 시간 간격의 거듭제곱에 따라 구성된다. 이 결과는 동일 파라미터를 사용하는 현재 이산 구현의 응답 비교이며, 처리 빈도 증가의 효과만 분리한 실험은 아니다.')
    return section.replace('@FREQUENCY_TABLE@',table).replace('@STATIC_TABLE@',static)


def revise():
    section=build_section()
    (OUT/'논문삽입문_지연분석.tex').write_text(section,encoding='utf-8')
    original=(PAPER/'v4_before_delay.tex').read_text()
    source=original
    anchor=r'\section{논의 및 한계}'
    assert source.count(anchor)==1
    source=source.replace(anchor,section+'\n% =====================================================\n'+anchor)
    old='특히 시간 필터에 의한 평활화는 동적 추종 지연을 유발할 수 있다.'
    start=source.index(old);end=source.index('\n\n',start)
    source=source[:start]+r'''VIII장의 추가 실험에서는 시간 필터의 정지 잡음 억제와 빠른 운동 추종 사이의 절충을 정량화하였다. 기본 필터는 정지 변동을 줄였지만, 100\,Hz 처리의 4\,Hz 운동에서는 약 20.7\,ms의 위치 위상 지연과 17.1\%의 진폭 증폭이 나타나 위치 RMSE가 원시 PnP보다 커졌다. 따라서 기존 조건의 RMSE 감소율을 모든 운동 속도에 일반화할 수 없다. 실측 녹화의 R0--R1 위치 상대 지연은 약 4.5\,ms였지만, 외부 GT가 없으므로 이를 절대 추종 지연이나 정확도 개선의 증거로 해석하지 않았다. 운동 주파수와 처리 주기에 따라 잡음, 지연, 진폭 및 과도 응답을 함께 확인해야 한다.'''+source[end:]
    old=r'\item \textbf{지연 정량화:}'
    start=source.index(old);end=source.index('\n',start)
    source=source[:start]+r'''\item \textbf{지연·동적 응답의 일반화:} 추가한 위상 기반 지연 평가를 비주기적 급가속 및 다양한 실측 녹화로 확장하고, 센서 입력부터 출력까지 단계별 시각을 기록하여 실제 종단 지연을 측정한다. 운동 대역과 처리 간격에 맞춘 필터 설정 또는 적응형 갱신을 별도 데이터에서 평가하고, 고주파 진폭 증폭과 정지 후 초과 응답을 줄인다.'''+source[end:]
    old='향후 과제는 다음과 같다.'
    assert source.count(old)==1
    source=source.replace(old,'추가 지연 평가에서는 정지 출력 변동이 줄어도 빠른 운동의 추종 오차가 증가할 수 있음을 확인하였다. 실측 녹화에서 원시 포즈 대비 위치 상대 지연은 약 4.5\\,ms였으며, 이를 GT 대비 지연과 구분하였다. 향후 과제는 다음과 같다.')
    old='추가로 실제 관측에서 일부 LED 좌표를 제거한 재현 실험 22회와,'
    assert source.count(old)==1
    # Keep the earlier abstract numbers tied to their original experiment and
    # add the new limitation rather than silently replacing their scope.
    endtext='오차 기준을 만족한 출력 비율이 크게 달라졌다.'
    assert source.count(endtext)==1
    source=source.replace(endtext,endtext+' 또한 36회의 추가 동적 실험에서 지연과 진폭 변화를 평가한 결과, 기본 시간 필터는 정지 변동을 줄였으나 고주파 운동에서 원시 PnP보다 큰 위치 오차를 보였다. 실측의 원시 포즈와 필터 출력 사이 위치 상대 지연은 약 4.5\\,ms였다.')
    (PAPER/'v4.tex').write_text(source,encoding='utf-8')
    shutil.copy2(OUT/'figures/delay_performance.pdf',PAPER/'figs/delay_performance.pdf')
    # Standalone addendum uses the same academic typography as the supplied TeX.
    preamble=original.split(r'\begin{document}')[0].replace('[10pt,a4paper,twocolumn]','[10pt,a4paper]')
    report=preamble+r'''\begin{document}
\begin{center}
{\Large\bfseries 시간 필터의 추종 지연 및 동적 응답 추가 분석}\\[5pt]
{\normalsize GT 시뮬레이션, 지수평활 비교 및 실측 상대 지연}\\[3pt]
{\small 2026년 11월 18일}
\end{center}
'''+section.replace('figs/delay_performance.pdf','figures/delay_performance.pdf').replace(r'\begin{figure*}[t]',r'\begin{figure}[htbp]').replace(r'\end{figure*}',r'\end{figure}').replace(r'\begin{table*}[t]',r'\begin{table}[htbp]').replace(r'\end{table*}',r'\end{table}')+r'''
\section{재현 자료}
실행 조건은 \texttt{experiment\_spec.json}, 시드별 지표는 \texttt{metrics\_by\_run.csv}, 집계는 \texttt{summary.csv}에 저장하였다. 별도 잡음 없는 대조군 지표, EMA 시정수 검증, 실측 지연 탐색 결과와 기본 필터 재생 일치 검사도 함께 보관하였다. 입력 좌표, GT 및 포즈 추적 CSV를 모두 보존하였으며, 원본 필터의 알고리즘과 기본값은 변경하지 않았다.
\end{document}
'''
    (OUT/'시간필터_지연분석_요약.tex').write_text(report,encoding='utf-8')
    print(PAPER/'v4.tex')


if __name__=='__main__':
    DATA=json.loads((OUT/'summary.json').read_text())
    revise()
