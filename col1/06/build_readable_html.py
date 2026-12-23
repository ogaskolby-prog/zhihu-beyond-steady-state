from pathlib import Path
from io import BytesIO
import base64
import json
import re
import subprocess
import html
import matplotlib
matplotlib.use('Agg')
from matplotlib.mathtext import math_to_image
from matplotlib.font_manager import FontProperties

ROOT=Path(__file__).resolve().parent
OUT=ROOT
OUT.mkdir(parents=True,exist_ok=True)
matplotlib.rcParams['mathtext.fontset']='stix'
ast=json.loads(subprocess.check_output(['pandoc',str(ROOT/'simulink_current_loop_part06.md'),'-f','markdown+tex_math_dollars','-t','json']))
count=0
cache={}

def render(tex,display):
    global count
    count+=1
    key=(tex,display)
    if key in cache:return cache[key]
    original=tex
    tex=' '.join(tex.split())
    tex=tex.replace(r'\pmod{2\pi}',r'\ (\mathrm{mod}\ 2\pi)')
    buf=BytesIO()
    depth=math_to_image('$'+tex+'$',buf,prop=FontProperties(size=16 if display else 14),format='svg',color='#17202c')
    svg=buf.getvalue()
    if b'<svg' not in svg:raise RuntimeError(original)
    encoded=base64.b64encode(svg).decode()
    tag=f'<img class="formula" alt="{html.escape(original,quote=True)}" src="data:image/svg+xml;base64,{encoded}" style="vertical-align:-{depth:.3f}pt">'
    if display:tag='<span class="equation">'+tag+'</span>'
    cache[key]=tag
    return tag

def walk(node):
    if isinstance(node,list):return [walk(v) for v in node]
    if not isinstance(node,dict):return node
    if node.get('t')=='Math':
        typ,tex=node['c']
        return {'t':'RawInline','c':['html',render(tex,typ['t']=='DisplayMath')]}
    if node.get('t')=='Image':
        attrs,caption,target=node['c']
        file=ROOT/target[0]
        target[0]='data:image/png;base64,'+base64.b64encode(file.read_bytes()).decode()
        return {'t':'Image','c':[attrs,caption,target]}
    return {k:walk(v) for k,v in node.items()}

ast=walk(ast)
body=subprocess.check_output(['pandoc','-f','json','-t','html5'],input=json.dumps(ast,ensure_ascii=False).encode()).decode()
assert not re.search(r'\\\(|\\\[|\$i\[',body)
css='''
*{box-sizing:border-box}body{margin:0;background:#f3f5f8;color:#202a36;font-family:"Noto Sans CJK SC","Microsoft YaHei","PingFang SC",Arial,sans-serif;font-size:18px;line-height:1.9}
main{max-width:980px;margin:26px auto;background:white;padding:36px 50px 60px;border-radius:8px}
h1{font-size:30px;line-height:1.45;margin:0 0 26px;font-weight:700;color:#111b28}h2{font-size:23px;line-height:1.5;margin:34px 0 18px;font-weight:700;color:#111b28;scroll-margin-top:20px}p{margin:0 0 19px}strong{font-weight:700}p:has(>strong:only-child){margin-top:32px}
.formula{max-width:100%;height:auto;display:inline-block}.equation{display:block;text-align:center;overflow-x:auto;margin:19px 0 22px;padding:3px 0}.equation .formula{max-width:100%;vertical-align:middle!important}
figure{margin:26px 0 30px;text-align:center}figure>img{display:block;width:100%;height:auto;margin:0 auto}figcaption{font-size:15px;line-height:1.6;color:#667085;margin-top:10px}
table{border-collapse:collapse;width:100%;margin:22px 0;font-size:17px}th,td{border:1px solid #d8dee8;padding:10px 12px}th{background:#eef2f6;font-weight:700}tbody tr:nth-child(even){background:#fafbfd}a{color:#2166ac;overflow-wrap:anywhere}code{font-family:Consolas,monospace;font-size:.95em}
pre{background:#f3f5f8;border:1px solid #e0e6ed;padding:15px 17px;border-radius:6px;overflow:auto;line-height:1.55;font-size:15px}pre code{font-size:inherit}table{display:block;overflow:auto} @media(max-width:700px){body{font-size:17px;background:#fff}main{margin:0;padding:22px 18px;border-radius:0}h1{font-size:26px}table{font-size:15px}th,td{padding:7px 5px}}
@media print{body{background:white;font-size:11pt}main{padding:0;margin:0;max-width:none}figure,table,.equation{break-inside:avoid}h1{font-size:20pt}p{orphans:3;widows:3}a{color:inherit;text-decoration:none}}
'''
document='<!doctype html>\n<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>同一组 PI，为什么 Simulink 电流环可能比 DSP 少等一拍？</title><style>'+css+'</style></head><body><main>'+body+'</main></body></html>'
path=OUT/'simulink_current_loop_part06_readable.html'
path.write_text(document,encoding='utf-8')
print(json.dumps({'file':str(path),'formulas':count,'unique_formula_images':len(cache),'bytes':path.stat().st_size},ensure_ascii=False))
