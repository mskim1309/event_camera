"""Author a single-page, fully editable A1 research poster in native OOXML.

The presentation artifact runtime is unavailable in this host. This standard-
library fallback writes native text, connectors, tables, charts, and embedded
XLSX chart data; no poster content is flattened into a background image.
"""
from pathlib import Path
from xml.sax.saxutils import escape
import io
import json
import math
import textwrap
import zipfile
from PIL import ImageFont

HERE=Path(__file__).resolve().parent
BUILD=HERE/'build'
D=json.loads((HERE/'poster_data.json').read_text())
FONT='Noto Sans CJK KR'
FONTPATH='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
BOLDPATH='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
P='http://schemas.openxmlformats.org/presentationml/2006/main'
A='http://schemas.openxmlformats.org/drawingml/2006/main'
C='http://schemas.openxmlformats.org/drawingml/2006/chart'
R='http://schemas.openxmlformats.org/officeDocument/2006/relationships'
PR='http://schemas.openxmlformats.org/package/2006/relationships'
S='http://schemas.openxmlformats.org/spreadsheetml/2006/main'
XML='<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
NAVY='18344B'; TEAL='087F7D'; ORANGE='CC713B'; INK='243746'
GRAY='607786'; LIGHT='E1E8EC'; PALE='F1F6F6'; RAW='8DA5B6'
W,H=841,594
M=20
CW=255
RX=566
shapes=[]
charts=[]
layout=[]
next_id=2

def E(v):return escape(str(v),{'"':'&quot;'})
def emu(mm):return str(round(mm*36000))
def solid(color):return f'<a:solidFill><a:srgbClr val="{color}"/></a:solidFill>'
def font_xml():return f'<a:latin typeface="{FONT}"/><a:ea typeface="{FONT}"/><a:cs typeface="{FONT}"/>'
def get_id():
    global next_id
    i=next_id;next_id+=1;return i

def wrapped(text,width_mm,pt,bold=False):
    """Determine line breaks using the installed Korean font, before export."""
    f=ImageFont.truetype(BOLDPATH if bold else FONTPATH,round(pt*10),index=1)
    max_width=width_mm*72/25.4-1.5
    lines=[]
    for paragraph in text.split('\n'):
        line=''
        for char in paragraph:
            if line and f.getlength(line+char)/10>max_width:
                # Prefer a nearby word boundary; Korean syllables may wrap.
                last_space=line.rfind(' ')
                if last_space>len(line)*.70:
                    lines.append(line[:last_space])
                    line=line[last_space+1:]+char
                else:
                    lines.append(line.rstrip());line=char.lstrip()
            else:line+=char
        lines.append(line)
    return lines

def text_xml(lines,pt,color=INK,bold=False,align='l',leading=1.23):
    paras=[]
    for line in lines:
        paras.append(f'''<a:p><a:pPr algn="{align}" marL="0" marR="0" indent="0"><a:lnSpc><a:spcPct val="{round(leading*100000)}"/></a:lnSpc><a:spcBef><a:spcPts val="0"/></a:spcBef><a:spcAft><a:spcPts val="0"/></a:spcAft><a:defRPr sz="{round(pt*100)}" b="{int(bold)}">{solid(color)}{font_xml()}</a:defRPr></a:pPr><a:r><a:rPr lang="ko-KR" sz="{round(pt*100)}" b="{int(bold)}" dirty="0">{solid(color)}{font_xml()}</a:rPr><a:t xml:space="preserve">{E(line)}</a:t></a:r><a:endParaRPr lang="ko-KR" sz="{round(pt*100)}"/></a:p>''')
    return ''.join(paras)

def txt(name,text,x,y,w,h=None,pt=21.5,color=INK,bold=False,align='l',leading=1.23,wrap=True):
    i=get_id()
    lines=wrapped(text,w,pt,bold) if wrap else text.split('\n')
    need=len(lines)*pt*leading*25.4/72+.8
    if h is None:h=need
    assert need<=h+1.8,(name,'text too tall',need,h,lines)
    layout.append({'id':i,'name':name,'type':'text','text':text,'lines':lines,'font_pt':pt,'x_mm':x,'y_mm':y,'w_mm':w,'h_mm':h,'estimated_h_mm':need})
    shapes.append(f'''<p:sp><p:nvSpPr><p:cNvPr id="{i}" name="{E(name)}"/><p:cNvSpPr txBox="1"/><p:nvPr/></p:nvSpPr><p:spPr><a:xfrm><a:off x="{emu(x)}" y="{emu(y)}"/><a:ext cx="{emu(w)}" cy="{emu(h)}"/></a:xfrm><a:prstGeom prst="rect"><a:avLst/></a:prstGeom><a:noFill/><a:ln><a:noFill/></a:ln></p:spPr><p:txBody><a:bodyPr wrap="none" lIns="0" rIns="0" tIns="0" bIns="0" anchor="t"><a:noAutofit/></a:bodyPr><a:lstStyle/>{text_xml(lines,pt,color,bold,align,leading)}</p:txBody></p:sp>''')
    return y+h

def rect(name,x,y,w,h,fill=None,stroke=None,line_pt=.7):
    i=get_id()
    layout.append({'id':i,'name':name,'type':'rectangle','x_mm':x,'y_mm':y,'w_mm':w,'h_mm':h})
    shapes.append(f'''<p:sp><p:nvSpPr><p:cNvPr id="{i}" name="{E(name)}"/><p:cNvSpPr/><p:nvPr/></p:nvSpPr><p:spPr><a:xfrm><a:off x="{emu(x)}" y="{emu(y)}"/><a:ext cx="{emu(w)}" cy="{emu(h)}"/></a:xfrm><a:prstGeom prst="rect"><a:avLst/></a:prstGeom>{solid(fill) if fill else '<a:noFill/>'}<a:ln w="{round(line_pt*12700)}">{solid(stroke) if stroke else '<a:noFill/>'}</a:ln></p:spPr></p:sp>''')

def line(name,x1,y1,x2,y2,color=LIGHT,pt=.7,arrow=False,dash=False):
    i=get_id();x=min(x1,x2);y=min(y1,y2);w=abs(x2-x1);h=abs(y2-y1)
    flip=(' flipH="1"' if x2<x1 else '')+(' flipV="1"' if y2<y1 else '')
    shapes.append(f'''<p:cxnSp><p:nvCxnSpPr><p:cNvPr id="{i}" name="{E(name)}"/><p:cNvCxnSpPr/><p:nvPr/></p:nvCxnSpPr><p:spPr><a:xfrm{flip}><a:off x="{emu(x)}" y="{emu(y)}"/><a:ext cx="{emu(w)}" cy="{emu(h)}"/></a:xfrm><a:prstGeom prst="line"><a:avLst/></a:prstGeom><a:ln w="{round(pt*12700)}">{solid(color)}{'<a:prstDash val="dash"/>' if dash else ''}{'<a:tailEnd type="triangle" w="sm" len="sm"/>' if arrow else ''}</a:ln></p:spPr><p:style><a:lnRef idx="0"><a:schemeClr val="accent1"/></a:lnRef><a:fillRef idx="0"><a:schemeClr val="accent1"/></a:fillRef><a:effectRef idx="0"><a:schemeClr val="accent1"/></a:effectRef><a:fontRef idx="minor"><a:schemeClr val="tx1"/></a:fontRef></p:style></p:cxnSp>''')

def section(num,title,x,y,w=CW):
    line(title+' rule',x,y+13,w+x,y+13,color=TEAL,pt=.85)
    txt(title+' number',num,x,y,17,13,pt=25,color=TEAL,bold=True)
    txt(title,title,x+20,y,w-20,13,pt=27.5,color=NAVY,bold=True)

def rels(items):
    return XML+f'<Relationships xmlns="{PR}">'+''.join(f'<Relationship Id="{r}" Type="{R}/{typ}" Target="{E(target)}"/>' for r,typ,target in items)+'</Relationships>'

def xlsx(categories,series):
    # Literal measurements are preserved in embedded native Excel workbooks.
    strings=[['조건']+[s['name'] for s in series]]+[[category]+[s['values'][i] for s in series] for i,category in enumerate(categories)]
    rows=[]
    for r,values in enumerate(strings,1):
        cells=[]
        for col,value in enumerate(values):
            ref=chr(65+col)+str(r)
            if isinstance(value,str):cells.append(f'<c r="{ref}" t="inlineStr"><is><t xml:space="preserve">{E(value)}</t></is></c>')
            else:cells.append(f'<c r="{ref}"><v>{value:.15g}</v></c>')
        rows.append(f'<row r="{r}">'+''.join(cells)+'</row>')
    files={
    '[Content_Types].xml':XML+'''<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/><Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/><Override PartName="/xl/worksheets/sheet1.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/><Override PartName="/xl/styles.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml"/></Types>''',
    '_rels/.rels':rels([('rId1','officeDocument','xl/workbook.xml')]),
    'xl/workbook.xml':XML+f'<workbook xmlns="{S}" xmlns:r="{R}"><bookViews><workbookView/></bookViews><sheets><sheet name="Data" sheetId="1" r:id="rId1"/></sheets><calcPr calcId="191029" fullCalcOnLoad="1"/></workbook>',
    'xl/_rels/workbook.xml.rels':rels([('rId1','worksheet','worksheets/sheet1.xml'),('rId2','styles','styles.xml')]),
    'xl/styles.xml':XML+f'''<styleSheet xmlns="{S}"><fonts count="1"><font><sz val="11"/><name val="{FONT}"/><family val="2"/></font></fonts><fills count="2"><fill><patternFill patternType="none"/></fill><fill><patternFill patternType="gray125"/></fill></fills><borders count="1"><border><left/><right/><top/><bottom/><diagonal/></border></borders><cellStyleXfs count="1"><xf numFmtId="0" fontId="0" fillId="0" borderId="0"/></cellStyleXfs><cellXfs count="1"><xf numFmtId="0" fontId="0" fillId="0" borderId="0" xfId="0"/></cellXfs><cellStyles count="1"><cellStyle name="Normal" xfId="0" builtinId="0"/></cellStyles></styleSheet>''',
    'xl/worksheets/sheet1.xml':XML+f'<worksheet xmlns="{S}"><dimension ref="A1:{chr(65+len(series))}{len(categories)+1}"/><sheetViews><sheetView workbookViewId="0"/></sheetViews><sheetFormatPr defaultRowHeight="15"/><sheetData>'+''.join(rows)+'</sheetData></worksheet>'}
    out=io.BytesIO()
    with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED) as z:
        for n,v in files.items():z.writestr(n,v)
    return out.getvalue()

def chart_font(pt=18,color=GRAY):
    return f'<c:txPr><a:bodyPr/><a:lstStyle/><a:p><a:pPr><a:defRPr sz="{round(pt*100)}">{solid(color)}{font_xml()}</a:defRPr></a:pPr><a:endParaRPr lang="ko-KR"/></a:p></c:txPr>'

def chart_title(title,pt=20):
    return f'''<c:title><c:tx><c:rich><a:bodyPr/><a:lstStyle/>{text_xml([title],pt,INK,True,'ctr',1.1)}</c:rich></c:tx><c:layout/><c:overlay val="0"/></c:title>'''

def chart_xml(title,categories,series,maximum,major,fmt='0.00',axisfmt='0',horizontal=False,legend=True,pt=18):
    n=len(categories)
    serp=[]
    for j,s in enumerate(series):
        col=chr(66+j)
        color=s.get('color',TEAL)
        dpts=''
        for k,point_color in enumerate(s.get('point_colors',[])):
            dpts+=f'<c:dPt><c:idx val="{k}"/><c:spPr>{solid(point_color)}<a:ln><a:noFill/></a:ln></c:spPr></c:dPt>'
        serp.append(f'''<c:ser><c:idx val="{j}"/><c:order val="{j}"/><c:tx><c:strRef><c:f>Data!${col}$1</c:f><c:strCache><c:ptCount val="1"/><c:pt idx="0"><c:v>{E(s['name'])}</c:v></c:pt></c:strCache></c:strRef></c:tx><c:spPr>{solid(color)}<a:ln><a:noFill/></a:ln></c:spPr><c:invertIfNegative val="0"/>{dpts}<c:cat><c:strRef><c:f>Data!$A$2:$A${n+1}</c:f><c:strCache><c:ptCount val="{n}"/>'''+''.join(f'<c:pt idx="{k}"><c:v>{E(cat)}</c:v></c:pt>' for k,cat in enumerate(categories))+f'''</c:strCache></c:strRef></c:cat><c:val><c:numRef><c:f>Data!${col}$2:${col}${n+1}</c:f><c:numCache><c:formatCode>{E(fmt)}</c:formatCode><c:ptCount val="{n}"/>'''+''.join(f'<c:pt idx="{k}"><c:v>{v:.15g}</c:v></c:pt>' for k,v in enumerate(s['values']))+'''</c:numCache></c:numRef></c:val></c:ser>''')
    catpos='l' if horizontal else 'b'
    valpos='b' if horizontal else 'l'
    legendxml=f'<c:legend><c:legendPos val="b"/><c:layout/><c:overlay val="0"/>{chart_font(pt)}</c:legend>' if legend else ''
    # Each chart has its own editable axes, labels, series and workbook.
    return XML+f'''<c:chartSpace xmlns:c="{C}" xmlns:a="{A}" xmlns:r="{R}"><c:date1904 val="0"/><c:lang val="ko-KR"/><c:roundedCorners val="0"/><c:chart>{chart_title(title)}<c:autoTitleDeleted val="0"/><c:plotArea><c:layout/><c:barChart><c:barDir val="{'bar' if horizontal else 'col'}"/><c:grouping val="clustered"/><c:varyColors val="0"/>'''+''.join(serp)+f'''<c:dLbls><c:numFmt formatCode="{E(fmt)}" sourceLinked="0"/>{chart_font(pt,INK)}<c:dLblPos val="outEnd"/><c:showLegendKey val="0"/><c:showVal val="1"/><c:showCatName val="0"/><c:showSerName val="0"/><c:showPercent val="0"/><c:showBubbleSize val="0"/></c:dLbls><c:gapWidth val="{'85' if horizontal else '105'}"/><c:overlap val="0"/><c:axId val="100"/><c:axId val="200"/></c:barChart><c:catAx><c:axId val="100"/><c:scaling><c:orientation val="{'maxMin' if horizontal else 'minMax'}"/></c:scaling><c:delete val="0"/><c:axPos val="{catpos}"/><c:numFmt formatCode="General" sourceLinked="0"/><c:majorTickMark val="none"/><c:minorTickMark val="none"/><c:tickLblPos val="nextTo"/><c:spPr><a:ln w="6350">{solid(LIGHT)}</a:ln></c:spPr>{chart_font(pt)}<c:crossAx val="200"/><c:crosses val="autoZero"/><c:auto val="1"/><c:lblAlgn val="ctr"/><c:lblOffset val="100"/><c:noMultiLvlLbl val="0"/></c:catAx><c:valAx><c:axId val="200"/><c:scaling><c:orientation val="minMax"/><c:max val="{maximum}"/><c:min val="0"/></c:scaling><c:delete val="0"/><c:axPos val="{valpos}"/><c:majorGridlines><c:spPr><a:ln w="6350">{solid(LIGHT)}</a:ln></c:spPr></c:majorGridlines><c:numFmt formatCode="{E(axisfmt)}" sourceLinked="0"/><c:majorTickMark val="none"/><c:minorTickMark val="none"/><c:tickLblPos val="nextTo"/><c:spPr><a:ln><a:noFill/></a:ln></c:spPr>{chart_font(pt)}<c:crossAx val="100"/><c:crosses val="{'max' if horizontal else 'autoZero'}"/><c:crossBetween val="between"/><c:majorUnit val="{major}"/></c:valAx><c:spPr><a:noFill/><a:ln><a:noFill/></a:ln></c:spPr></c:plotArea>{legendxml}<c:plotVisOnly val="1"/><c:dispBlanksAs val="gap"/><c:showDLblsOverMax val="0"/></c:chart><c:spPr><a:noFill/><a:ln><a:noFill/></a:ln></c:spPr>{chart_font(pt)}<c:externalData r:id="rId1"><c:autoUpdate val="0"/></c:externalData><c:printSettings><c:headerFooter/><c:pageMargins b="0.1" l="0.1" r="0.1" t="0.1" header="0" footer="0"/><c:pageSetup/></c:printSettings></c:chartSpace>'''

def chart(name,title,categories,series,x,y,w,h,maximum,major,**kwargs):
    i=get_id();number=len(charts)+1;rid=f'rIdChart{number}'
    xml=chart_xml(title,categories,series,maximum,major,**kwargs)
    charts.append({'number':number,'rid':rid,'xml':xml,'xlsx':xlsx(categories,series),'name':name,'title':title,'categories':categories,'series':series})
    layout.append({'id':i,'name':name,'type':'native_chart','x_mm':x,'y_mm':y,'w_mm':w,'h_mm':h})
    shapes.append(f'''<p:graphicFrame><p:nvGraphicFramePr><p:cNvPr id="{i}" name="{E(name)}"/><p:cNvGraphicFramePr/><p:nvPr/></p:nvGraphicFramePr><p:xfrm><a:off x="{emu(x)}" y="{emu(y)}"/><a:ext cx="{emu(w)}" cy="{emu(h)}"/></p:xfrm><a:graphic><a:graphicData uri="{C}"><c:chart xmlns:c="{C}" xmlns:r="{R}" r:id="{rid}"/></a:graphicData></a:graphic></p:graphicFrame>''')

def blend(c1,c2,t):
    return ''.join(f'{round(int(c1[i:i+2],16)*(1-t)+int(c2[i:i+2],16)*t):02X}' for i in (0,2,4))

def table(name,rows,x,y,widths,heights,pt=18.5,heat=False):
    i=get_id();w=sum(widths);h=sum(heights)
    layout.append({'id':i,'name':name,'type':'native_table','x_mm':x,'y_mm':y,'w_mm':w,'h_mm':h})
    tr=[]
    for r,row in enumerate(rows):
        cells=[]
        for c,value in enumerate(row):
            fill='EDF3F5' if r==0 else 'FFFFFF'
            col=INK
            if heat and r>0 and c>0:
                v=float(value)
                fill=blend('FCF0E8','80C5B7',max(0,min(1,(v-20)/80)))
                if v<40:col='A8431F'
            alignment='l' if c==0 else 'ctr'
            lines=wrapped(str(value),widths[c]-5,pt,bold=r==0)
            estimated=len(lines)*pt*1.12*25.4/72
            assert estimated<heights[r]-.5,(name,r,c,estimated,heights[r],lines)
            cells.append(f'''<a:tc><a:txBody><a:bodyPr lIns="{emu(2.4)}" rIns="{emu(2.4)}" tIns="{emu(.5)}" bIns="{emu(.5)}" anchor="ctr"><a:noAutofit/></a:bodyPr><a:lstStyle/>{text_xml(lines,pt,col,r==0,alignment,1.12)}</a:txBody><a:tcPr marL="{emu(2.4)}" marR="{emu(2.4)}" marT="{emu(.5)}" marB="{emu(.5)}"><a:lnL w="6350">{solid('FFFFFF')}</a:lnL><a:lnR w="6350">{solid('FFFFFF')}</a:lnR><a:lnT w="6350">{solid('FFFFFF')}</a:lnT><a:lnB w="6350">{solid('FFFFFF')}</a:lnB>{solid(fill)}</a:tcPr></a:tc>''')
        tr.append(f'<a:tr h="{emu(heights[r])}">'+''.join(cells)+'</a:tr>')
    shapes.append(f'''<p:graphicFrame><p:nvGraphicFramePr><p:cNvPr id="{i}" name="{E(name)}"/><p:cNvGraphicFramePr/><p:nvPr/></p:nvGraphicFramePr><p:xfrm><a:off x="{emu(x)}" y="{emu(y)}"/><a:ext cx="{emu(w)}" cy="{emu(h)}"/></p:xfrm><a:graphic><a:graphicData uri="http://schemas.openxmlformats.org/drawingml/2006/table"><a:tbl><a:tblPr firstRow="1" bandRow="0"><a:tableStyleId>{{5C22544A-7EE6-4342-B048-85BDC9FD1C3A}}</a:tableStyleId></a:tblPr><a:tblGrid>'''+''.join(f'<a:gridCol w="{emu(v)}"/>' for v in widths)+'''</a:tblGrid>'''+''.join(tr)+'''</a:tbl></a:graphicData></a:graphic></p:graphicFrame>''')

# A1 landscape: three equal columns, reflowed at the original physical type size.
X1,X2,X3=20,293,566
txt('논문 제목','능동 LED 마커 기반 이벤트 카메라 포즈 추정의\n오차 분석과 시간 필터를 이용한 포즈 안정화',20,16,565,51,pt=61,color=NAVY,bold=True,leading=1.10,wrap=False)
txt('저자',D['metadata']['author'],610,18,211,13,pt=26,color=NAVY,bold=True)
txt('소속',D['metadata']['affiliation'],610,34,211,12,pt=22.5,color=GRAY)
for label,y in [('학과',53),('지도교수',68),('연락처',83)]:
    txt(label+' 항목',label,610,y,37,9,pt=17.5,color=GRAY)
    line(label+' 빈칸',649,y+7,821,y+7,color=LIGHT,pt=.6)
    txt(label+' 입력','',650,y-1,170,10,pt=18,color=INK)
txt('연구 요약','오차 원인과 시간 필터의 효과를 비교하고, 부분 가림과 빠른 운동에서 적용 한계를 확인하였다',20,84,565,18,pt=25.5,color=TEAL,bold=True)
line('상단 구분선',20,112,821,112,color=LIGHT,pt=.8)
for x in [284,557]:line('열 구분선',x,124,x,519,color=LIGHT,pt=.6)

# Column 1: purpose, actual processing pipeline and controlled comparison.
section('01','연구 목적과 시스템',X1,124)
txt('연구 목적','LED 영상 좌표의 노이즈와 관측 시각 차이로\n추정 위치·자세가 흔들리거나 출력이 끊길 수 있다.\n같은 PnP 결과로 시간 필터의 효과와 한계를 비교하였다.\n단독 요인 실험에서는 픽셀 노이즈의 영향이 더 컸다.',X1,145,CW,41,pt=20.5)
txt('시스템 적용 범위','실제 데이터의 처리 과정',X1,195,CW,9,pt=18.5,color=GRAY)
nodes=[('이벤트\n입력',39),('LED\n추적',40),('PnP·포즈 검사\n결과 R0',50),('시간\n필터',54),('최종\n포즈 R1',48)]
x=X1
for k,(label,w) in enumerate(nodes):
    rect(f'처리 단계 {k+1}',x,209,w,24,fill='FFFFFF',stroke=TEAL if k>=3 else '9AAEBB',line_pt=.8)
    txt(f'처리 단계 {k+1} 설명',label,x+1,211,w-2,21,pt=19.0,bold=True,color=TEAL if k>=3 else NAVY,align='ctr',leading=1.16)
    if k<len(nodes)-1:line(f'단계 연결 {k+1}',x+w+.5,221,x+w+5.5,221,color=GRAY,pt=1.05,arrow=True)
    x+=w+6
line('측정 없음 분기 세로',136,233,136,241,color=ORANGE,pt=.8,dash=True)
line('측정 없음 분기 가로',136,241,194,241,color=ORANGE,pt=.8,dash=True)
line('측정 없음 분기 예측',194,241,194,233,color=ORANGE,pt=.8,arrow=True,dash=True)
txt('예측 출력 제한','PnP 측정 없음: 마지막 측정 후 250 ms까지 예측',X1,246,CW,9,pt=18.0,color=ORANGE)
txt('필터 구성 설명','위치에는 등속도 칼만 필터, 회전에는 SO(3)\n시간 필터를 적용하였다. 필터 출력은 다음\nPnP 계산에 사용하지 않았다.',X1,262,CW,28,pt=20.0)

section('02','시뮬레이션: 시간 필터의 효과',X1,305)
txt('합성 실험 설정','4-LED 마커·카메라 원형 운동, 100 Hz, 10 s\n같은 PnP 입력으로 정답 위치·자세(GT)와 비교',X1,325,CW,22,pt=20.0,color=GRAY)
conds=D['simulation_filter']['conditions']
chart('시간 필터 전후 위치 오차','위치 RMSE (mm)',['픽셀 노이즈\n0.5 px','타임스탬프 지터\n±1 ms','복합\n노이즈'],[
    {'name':'필터 적용 전','values':[c['raw_position_rmse_mm'] for c in conds],'color':RAW},
    {'name':'필터 적용 후','values':[c['filtered_position_rmse_mm'] for c in conds],'color':TEAL}],X1,351,CW,101,maximum=55,major=10,pt=18.5)
txt('시뮬레이션 주요 결과','위치 RMSE 38.7~61.1% 감소\n회전 RMSE 39.3~49.1% 감소',X1,462,CW,26,pt=24,color=TEAL,bold=True,leading=1.18)
txt('합성 실험의 범위','시간 필터만의 효과를 비교한 별도 시뮬레이션',X1,497,CW,9,pt=17.5,color=GRAY)

# Column 2: real recording and partial-occlusion output availability.
section('03','실제 데이터의 출력 안정성',X2,124)
txt('실제 데이터 개요','6-LED 마커의 실제 이벤트 녹화 약 29 s',X2,145,CW,10,pt=20.5,color=GRAY)
real=D['real_data']
chart('실제 데이터 포즈 출력 비율','포즈 출력 비율',['필터 적용 전','필터 적용 후'],[
    {'name':'출력 비율','values':[real['raw_output_percent']/100,real['filtered_output_percent']/100], 'point_colors':[RAW,TEAL]}],X2,161,CW,77,maximum=1,major=.25,fmt='0.00%',axisfmt='0%',horizontal=True,legend=False,pt=18.5)
txt('실측 흔들림 감소','단시간 위치 흔들림 지표 95.5% 감소',X2,247,CW,13,pt=24.0,color=TEAL,bold=True)
txt('실측 잔차 수치','위치 잔차 RMS: 16.39 mm에서 0.73 mm로 감소',X2,264,CW,9,pt=18.0,color=INK)
txt('실제 데이터 한계','외부 GT가 없어 실제 위치·자세의 정확도는 평가하지 않았다.',X2,279,CW,17,pt=17.5,color=GRAY)

section('04','부분 가림: 출력 유지',X2,310)
txt('가림 실험 설정','배치 4종·관측 위치 3종의 시뮬레이션 792회와\n같은 녹화의 LED 좌표 제거 실험 22회를 비교하였다.',X2,330,CW,25,pt=20.0)
occ=D['occlusion']['simulation']
chart('가림 구간의 출력과 정확도','시뮬레이션: 가림 구간의 출력 비율',['LED를 가리지\n않았을 때','LED 1개를\n가렸을 때','LED 2개를\n가렸을 때'],[
    {'name':'최종 출력','values':[r['final_output_percent']/100 for r in occ],'color':RAW},
    {'name':'오차 기준 충족','values':[r['within_threshold_output_percent']/100 for r in occ],'color':TEAL}],X2,363,CW,106,maximum=1.1,major=.25,fmt='0.0%',axisfmt='0%',pt=18)
txt('실제 가림 결과','실제 좌표 제거 실험에서 LED 2개를 가렸을 때\n가림 구간의 최종 출력 비율은 90.33%였다.',X2,480,CW,23,pt=20.0,color=INK)

# Column 3: the same occlusion section continues with layout, then dynamics.
section('04','부분 가림: 배치별 정확도',X3,124)
txt('배치별 비교 제목','시뮬레이션: LED 2개를 가렸을 때\n오차 기준을 만족한 출력 비율 (%)',X3,145,CW,19,pt=19.5,bold=True,color=NAVY)
heat=D['occlusion']['heatmap']
rowlabels=['기준 배치','평면 폭 1/2','높이 차이 1/4','비대칭 3차원']
rows=[['마커 배치','정면\n1.5 m','사선\n1.5 m','정면\n2.5 m']]+[[label]+v for label,v in zip(rowlabels,heat['display_percent'])]
table('배치와 관측 위치별 정확도',rows,X3,171,[96,53,53,53],[17,14,14,14,14],pt=18.5,heat=True)
txt('오차 기준 정의','가림 구간 기준: 위치 오차 ≤50 mm, 회전 오차 ≤5°\n출력이 없는 시점도 실패로 계산하였다.',X3,250,CW,18,pt=17.5,color=GRAY)

section('05','빠른 운동과 저지연 설정',X3,282)
txt('동적 평가 조건','추가 동적 시뮬레이션 48회\n아래 결과는 100 Hz 처리·4 Hz 운동의 시드 3개 평균',X3,302,CW,23,pt=20.0)
txt('저지연 설정 설명','저지연 설정에서는 위치 필터의 파라미터를 미리 고정하여 새 측정값을 더 빠르게 반영하였다.',X3,328,CW,18,pt=18.0,color=GRAY)
dyn=D['dynamic']['main_condition']['rows']
cats=['필터 전','기본','저지연']
colors=[RAW,NAVY,ORANGE]
chart('4Hz 위치 위상 지연','위치 위상 지연 (ms)',cats,[{'name':'위치 위상 지연','values':[r['position_phase_delay_ms'] for r in dyn],'point_colors':colors}],X3,351,123,86,maximum=25,major=5,legend=False,pt=18)
chart('4Hz 위치 RMSE','위치 RMSE (mm)',cats,[{'name':'위치 RMSE','values':[r['position_rmse_mm'] for r in dyn],'point_colors':colors}],X3+132,351,123,86,maximum=45,major=10,legend=False,pt=18)
table('저지연 설정의 정지 흔들림',[
    ['정지 상태의 흔들림 (mm)','기본','저지연'],
    ['평균 제거 위치 잔차 RMS','3.67','6.22']],X3,444,[143,56,56],[12,12],pt=17.5)
txt('저지연 설정 한계','저지연 설정에서는 큰 이상치의 영향과 측정이\n끊긴 동안의 예측 오차도 커질 수 있었다.',X3,475,CW,21,pt=20.0,color=INK)
txt('위상 지연과 처리 시간 구분','위상 지연은 운동을 늦게 따라가는 정도이다.\n센서 입력부터 포즈 출력까지의 전체 시간은 미측정이다.',X3,501,CW,18,pt=17.0,color=GRAY)

# Shared conclusion and references across the landscape canvas.
line('결론 상단선',20,531,821,531,color=TEAL,pt=1.2)
txt('결론 제목','결론',20,539,37,13,pt=27.5,bold=True,color=TEAL)
txt('결론 본문','시간 필터는 출력의 흔들림과 끊김을 줄였지만, 빠른 운동에서 오차가 커질 수 있었다.\n운동과 마커 배치에 맞는 설정을 선택하고, 출력 비율·정확도·위상 지연을 함께 확인해야 한다.',66,539,755,21,pt=21.5,color=NAVY,bold=True,leading=1.15)
line('참고문헌 구분선',20,563,821,563,color=LIGHT,pt=.6)
txt('주요 참고문헌','주요 참고문헌',20,569,65,8,pt=14,bold=True,color=GRAY)
txt('참고문헌 목록','[1] Censi et al., Low-latency localization by Active LED Markers tracking using a Dynamic Vision Sensor, IROS, 2013.\n[2] Ebmer et al., Real-Time 6-DoF Pose Estimation by an Event-Based Camera Using Active LED Markers, WACV, 2024.\n[3] Kalman, A New Approach to Linear Filtering and Prediction Problems, Journal of Basic Engineering, 1960.',87,567,734,21,pt=15.0,color=GRAY,leading=1.10)

# Package-level components.
group='<p:nvGrpSpPr><p:cNvPr id="1" name=""/><p:cNvGrpSpPr/><p:nvPr/></p:nvGrpSpPr><p:grpSpPr><a:xfrm><a:off x="0" y="0"/><a:ext cx="0" cy="0"/><a:chOff x="0" y="0"/><a:chExt cx="0" cy="0"/></a:xfrm></p:grpSpPr>'
files={}
files['ppt/slides/slide1.xml']=XML+f'<p:sld xmlns:p="{P}" xmlns:a="{A}" xmlns:r="{R}"><p:cSld name="A1 논문발표 포스터"><p:bg><p:bgPr>{solid("FFFFFF")}<a:effectLst/></p:bgPr></p:bg><p:spTree>{group}'+''.join(shapes)+'</p:spTree></p:cSld><p:clrMapOvr><a:masterClrMapping/></p:clrMapOvr></p:sld>'
files['ppt/slides/_rels/slide1.xml.rels']=rels([('rIdLayout','slideLayout','../slideLayouts/slideLayout1.xml'),('rIdNotes','notesSlide','../notesSlides/notesSlide1.xml')]+[(c['rid'],'chart',f"../charts/chart{c['number']}.xml") for c in charts])
for c in charts:
    number=c['number']
    files[f'ppt/charts/chart{number}.xml']=c['xml']
    files[f'ppt/charts/_rels/chart{number}.xml.rels']=rels([('rId1','package',f'../embeddings/chart{number}.xlsx')])
    files[f'ppt/embeddings/chart{number}.xlsx']=c['xlsx']
color_map='<p:clrMap bg1="lt1" tx1="dk1" bg2="lt2" tx2="dk2" accent1="accent1" accent2="accent2" accent3="accent3" accent4="accent4" accent5="accent5" accent6="accent6" hlink="hlink" folHlink="folHlink"/>'
files['ppt/slideMasters/slideMaster1.xml']=XML+f'<p:sldMaster xmlns:p="{P}" xmlns:a="{A}" xmlns:r="{R}"><p:cSld><p:spTree>{group}</p:spTree></p:cSld>{color_map}<p:sldLayoutIdLst><p:sldLayoutId id="2147483649" r:id="rId1"/></p:sldLayoutIdLst><p:txStyles><p:titleStyle/><p:bodyStyle/><p:otherStyle/></p:txStyles></p:sldMaster>'
files['ppt/slideMasters/_rels/slideMaster1.xml.rels']=rels([('rId1','slideLayout','../slideLayouts/slideLayout1.xml'),('rId2','theme','../theme/theme1.xml')])
files['ppt/slideLayouts/slideLayout1.xml']=XML+f'<p:sldLayout xmlns:p="{P}" xmlns:a="{A}" xmlns:r="{R}" type="blank" preserve="1"><p:cSld name="Blank"><p:spTree>{group}</p:spTree></p:cSld><p:clrMapOvr><a:masterClrMapping/></p:clrMapOvr></p:sldLayout>'
files['ppt/slideLayouts/_rels/slideLayout1.xml.rels']=rels([('rId1','slideMaster','../slideMasters/slideMaster1.xml')])
colors=[('dk1',INK),('lt1','FFFFFF'),('dk2',NAVY),('lt2',PALE),('accent1',TEAL),('accent2',RAW),('accent3',ORANGE),('accent4','698C9B'),('accent5','A9C8C1'),('accent6','D7B697'),('hlink','087F7D'),('folHlink','786D89')]
theme_colors=''.join(f'<a:{k}><a:srgbClr val="{v}"/></a:{k}>' for k,v in colors)
fmtstyle='<a:fmtScheme name="Poster"><a:fillStyleLst>'+''.join('<a:solidFill><a:schemeClr val="phClr"/></a:solidFill>' for _ in range(3))+'</a:fillStyleLst><a:lnStyleLst>'+''.join('<a:ln w="12700"><a:solidFill><a:schemeClr val="phClr"/></a:solidFill><a:prstDash val="solid"/></a:ln>' for _ in range(3))+'</a:lnStyleLst><a:effectStyleLst>'+''.join('<a:effectStyle><a:effectLst/></a:effectStyle>' for _ in range(3))+'</a:effectStyleLst><a:bgFillStyleLst>'+''.join('<a:solidFill><a:schemeClr val="phClr"/></a:solidFill>' for _ in range(3))+'</a:bgFillStyleLst></a:fmtScheme>'
files['ppt/theme/theme1.xml']=XML+f'<a:theme xmlns:a="{A}" name="A1 연구 포스터"><a:themeElements><a:clrScheme name="Navy Teal">{theme_colors}</a:clrScheme><a:fontScheme name="Noto Sans CJK KR"><a:majorFont>{font_xml()}<a:font script="Hang" typeface="{FONT}"/></a:majorFont><a:minorFont>{font_xml()}<a:font script="Hang" typeface="{FONT}"/></a:minorFont></a:fontScheme>{fmtstyle}</a:themeElements><a:objectDefaults/><a:extraClrSchemeLst/></a:theme>'
files['ppt/presentation.xml']=XML+f'<p:presentation xmlns:p="{P}" xmlns:a="{A}" xmlns:r="{R}" saveSubsetFonts="1"><p:sldMasterIdLst><p:sldMasterId id="2147483648" r:id="rIdMaster"/></p:sldMasterIdLst><p:notesMasterIdLst><p:notesMasterId r:id="rIdNotesMaster"/></p:notesMasterIdLst><p:sldIdLst><p:sldId id="256" r:id="rIdSlide"/></p:sldIdLst><p:sldSz cx="{emu(W)}" cy="{emu(H)}" type="custom"/><p:notesSz cx="6858000" cy="9144000"/><p:defaultTextStyle><a:defPPr><a:defRPr sz="2150">{font_xml()}</a:defRPr></a:defPPr></p:defaultTextStyle></p:presentation>'
files['ppt/_rels/presentation.xml.rels']=rels([('rIdMaster','slideMaster','slideMasters/slideMaster1.xml'),('rIdSlide','slide','slides/slide1.xml'),('rIdNotesMaster','notesMaster','notesMasters/notesMaster1.xml'),('rIdTheme','theme','theme/theme1.xml')])
notes='''논문 원고: 졸업논문_최종본_20261202/졸업논문_최종본.tex 및 제공된 실험 기록.
표시값은 논문의 반올림값과 일치한다. 네이티브 차트에는 보존된 원래 정밀값과 편집용 XLSX 통합문서를 포함했다.
V장 시뮬레이션은 같은 warm-start PnP 측정의 시간 필터 단독 비교이며, 실제 데이터 처리의 4 px 재투영 검사/Ceres 전체 처리와 구분한다.
VI장 실제 녹화에는 외부 GT가 없으며 흔들림 지표의 감소를 실제 위치 정확도 향상으로 주장하지 않는다.
VII장 가림은 LED 검출 후 좌표 제거로 재현했다. 22조건은 같은 녹화를 재사용한다. 실제 가림 촬영이나 ID 추적 복구 실험이 아니다.
VIII장 100 Hz 처리/4 Hz 운동의 숫자는 별도 시드 3개의 평균이다. 위치 위상 지연은 전체 처리 지연과 다르다. 저지연 설정은 위치 가속도 노이즈 파라미터만 10,000에서 160,000 mm/s²로 높인 기존 필터 설정이다. 모든 운동에서 1 ms 미만을 주장하지 않는다.
디자인 참고(학술 내용의 출처가 아님):
https://undergraduates.utexas.edu/academics/undergraduate-research/research-poster-resources/poster-samples
https://designlab.wisc.edu/resources/projects/posters/
https://www.monash.edu/student-academic-success/present-confidently/build-an-impactful-poster/designing-the-poster
제목/저자/소속/알려지지 않은 개인정보 칸/본문/흐름도/그래프/표는 개별 편집할 수 있다. 학과, 지도교수, 연락처 값은 확인하지 못했으므로 빈칸으로 남겼다.
'''
notes_shape=f'<p:sp><p:nvSpPr><p:cNvPr id="2" name="발표자 노트"/><p:cNvSpPr txBox="1"/><p:nvPr><p:ph type="body" idx="1"/></p:nvPr></p:nvSpPr><p:spPr/><p:txBody><a:bodyPr/><a:lstStyle/>{text_xml(notes.splitlines(),12,INK)}</p:txBody></p:sp>'
files['ppt/notesSlides/notesSlide1.xml']=XML+f'<p:notes xmlns:p="{P}" xmlns:a="{A}" xmlns:r="{R}"><p:cSld><p:spTree>{group}{notes_shape}</p:spTree></p:cSld><p:clrMapOvr><a:masterClrMapping/></p:clrMapOvr></p:notes>'
files['ppt/notesSlides/_rels/notesSlide1.xml.rels']=rels([('rId1','notesMaster','../notesMasters/notesMaster1.xml'),('rId2','slide','../slides/slide1.xml')])
files['ppt/notesMasters/notesMaster1.xml']=XML+f'<p:notesMaster xmlns:p="{P}" xmlns:a="{A}" xmlns:r="{R}"><p:cSld><p:spTree>{group}</p:spTree></p:cSld>{color_map}<p:notesStyle/></p:notesMaster>'
files['ppt/notesMasters/_rels/notesMaster1.xml.rels']=rels([('rId1','theme','../theme/theme1.xml')])
files['_rels/.rels']=rels([('rId1','officeDocument','ppt/presentation.xml')]).replace('</Relationships>',f'<Relationship Id="rId2" Type="http://schemas.openxmlformats.org/package/2006/relationships/metadata/core-properties" Target="docProps/core.xml"/><Relationship Id="rId3" Type="{R}/extended-properties" Target="docProps/app.xml"/></Relationships>')
files['docProps/core.xml']=XML+'''<cp:coreProperties xmlns:cp="http://schemas.openxmlformats.org/package/2006/metadata/core-properties" xmlns:dc="http://purl.org/dc/elements/1.1/" xmlns:dcterms="http://purl.org/dc/terms/" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"><dc:title>능동 LED 마커 기반 이벤트 카메라 포즈 추정: A1 논문발표 포스터</dc:title><dc:creator>김민성</dc:creator><dc:subject>오차 분석과 시간 필터를 이용한 포즈 안정화</dc:subject><dc:description>841 × 594 mm, editable text, charts, tables and process diagram</dc:description></cp:coreProperties>'''
files['docProps/app.xml']=XML+'''<Properties xmlns="http://schemas.openxmlformats.org/officeDocument/2006/extended-properties" xmlns:vt="http://schemas.openxmlformats.org/officeDocument/2006/docPropsVTypes"><Application>Office Open XML</Application><PresentationFormat>A1 landscape 841 x 594 mm</PresentationFormat><Slides>1</Slides><Notes>1</Notes><HiddenSlides>0</HiddenSlides><ScaleCrop>false</ScaleCrop></Properties>'''
types={'/ppt/presentation.xml':'presentationml.presentation.main','/ppt/slideMasters/slideMaster1.xml':'presentationml.slideMaster','/ppt/slideLayouts/slideLayout1.xml':'presentationml.slideLayout','/ppt/slides/slide1.xml':'presentationml.slide','/ppt/notesSlides/notesSlide1.xml':'presentationml.notesSlide','/ppt/notesMasters/notesMaster1.xml':'presentationml.notesMaster','/ppt/theme/theme1.xml':'theme'}
for c in charts:types[f"/ppt/charts/chart{c['number']}.xml"]='drawingml.chart'
files['[Content_Types].xml']=XML+'''<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="xml" ContentType="application/xml"/><Default Extension="xlsx" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet"/>'''+''.join(f'<Override PartName="{p}" ContentType="application/vnd.openxmlformats-officedocument.{v}+xml"/>' for p,v in types.items())+'''<Override PartName="/docProps/core.xml" ContentType="application/vnd.openxmlformats-package.core-properties+xml"/><Override PartName="/docProps/app.xml" ContentType="application/vnd.openxmlformats-officedocument.extended-properties+xml"/></Types>'''

for item in layout:
    assert item['x_mm']>=0 and item['y_mm']>=0,item
    assert item['x_mm']+item['w_mm']<=W+.1,item
    assert item['y_mm']+item['h_mm']<=H+.1,item
BUILD.mkdir(parents=True,exist_ok=True)
out=BUILD/'poster_draft.pptx'
with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED) as z:
    for name,value in files.items():z.writestr(name,value)
(BUILD/'poster_layout.json').write_text(json.dumps(layout,ensure_ascii=False,indent=2)+'\n')
(BUILD/'chart_data_manifest.json').write_text(json.dumps([{k:v for k,v in c.items() if k not in ['xml','xlsx']} for c in charts],ensure_ascii=False,indent=2)+'\n')
print(out)
print('A1 mm:',W,H,'shapes:',len(shapes),'native charts:',len(charts))
print('Text boxes:',len([s for s in layout if s['type']=='text']))
