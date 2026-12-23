from pathlib import Path
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, Circle
ROOT=Path(__file__).resolve().parent
OUT=ROOT/'images'; OUT.mkdir(exist_ok=True)
BLUE,ORANGE,GREEN,GRAY,PURPLE='#2166AC','#C65329','#25836D','#667085','#8055A5'
font_path=os.environ.get('CJK_FONT','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if Path(font_path).exists():
    font_manager.fontManager.addfont(font_path)
    font=font_manager.FontProperties(fname=font_path).get_name()
else: font='sans-serif'
plt.rcParams.update({'font.family':font,'font.size':12,'axes.titlesize':14,'axes.labelsize':12,
 'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#8490A0','axes.labelcolor':'#233045',
 'xtick.color':'#465469','ytick.color':'#465469','text.color':'#233045','grid.color':'#DDE3EA',
 'grid.linewidth':.7,'axes.axisbelow':True,'legend.frameon':False,'savefig.facecolor':'white',
 'axes.unicode_minus':False,'mathtext.fontset':'stix'})
def save(fig,name):
    fig.savefig(OUT/name,dpi=250,bbox_inches='tight',pad_inches=.2);plt.close(fig)
def grid(ax):ax.grid(alpha=.8)
def block(ax,x,y,w,h,l1,l2,c=BLUE):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.04,rounding_size=.08',facecolor=c+'12',edgecolor=c,lw=1.4))
    ax.text(x+w/2,y+.72*h,l1,ha='center',va='center',color=c,fontsize=11)
    ax.text(x+w/2,y+.29*h,l2,ha='center',va='center',fontsize=14)
def arrow(ax,A,B,c=GRAY):
    ax.annotate('',B,A,arrowprops=dict(arrowstyle='->',color=c,lw=1.5,shrinkA=0,shrinkB=0))
def line(ax,coords,c=GRAY):ax.plot(*zip(*coords),color=c,lw=1.45)
def summation(ax,x,y):
    ax.add_patch(Circle((x,y),.24,edgecolor=GRAY,facecolor='white',lw=1.4))
    ax.text(x,y,'Σ',ha='center',va='center',fontsize=14)
def bisect(fn,lo,hi):
    flo=fn(lo);fhi=fn(hi);assert flo*fhi<=0
    for _ in range(70):
        mid=(lo+hi)/2;fm=fn(mid)
        if fm==0:return mid
        if flo*fm>0:lo=mid;flo=fm
        else:hi=mid
    return (lo+hi)/2
Ts=50e-6; fs=1/Ts; L=.002; R=.2
def plant(l,r):
    return np.exp(-r*Ts/l),-np.expm1(-r*Ts/l)/r
a,b=plant(L,R)
def design(fc,fz=None):
    z0=a if fz is None else 1/(1+2*np.pi*fz*Ts)
    z=np.exp(2j*np.pi*fc*Ts)
    S=abs((z-1)*(z-a))/(b*abs(z-z0))
    return z0,S,z0*S,(1-z0)*S/Ts
def loop(f,ctrl,ap=a,bp=b,d=1):
    z=np.exp(2j*np.pi*np.asarray(f)*Ts);q,S,_,_=ctrl
    return bp*S*(z-q)/((z-1)*(z-ap))*z**(-d)
def analyze(ctrl,l=L,r=R,d=1):
    ap,bp=plant(l,r);q,S,_,_=ctrl
    f=bisect(lambda f:abs(loop(f,ctrl,ap,bp,d))-1,.001,fs*.499999)
    Z=np.exp(2j*np.pi*f*Ts)
    pm=180+np.rad2deg(np.angle(Z-q)-np.angle(Z-1)-np.angle(Z-ap)-d*np.angle(Z))
    coef=np.r_[np.convolve([1,-1],[1,-ap]),np.zeros(d)]
    coef[-2:]+=bp*S*np.array([1,-q]);p=np.roots(coef)
    assert max(abs(p))<1
    ff=np.geomspace(.001,fs*.499999,10000)
    assert np.count_nonzero(np.diff(abs(loop(ff,ctrl,ap,bp,d))>1))==1
    return f,pm,p
t=np.arange(3001)*Ts
def simulate(ctrl,r,vd):
    _,_,kp,ki=ctrl
    y=np.zeros(len(t));x=0.;active=0.
    for k in range(len(t)-1):
        e=r-y[k];x+=ki*Ts*e;new=kp*e+x
        y[k+1]=a*y[k]+b*(active+vd);active=new
    return y
def settle(y,target,band):
    bad=np.flatnonzero(abs(y-target)>band)
    return 0. if len(bad)==0 else (bad[-1]+1)*Ts*1000
def metrics(c):
    f,pm,p=analyze(c);y=simulate(c,1,0);di=simulate(c,0,-2)
    return np.array([f,pm,100*(max(y)-1),settle(y,1,.02),max(abs(di)),settle(di,0,.01),max(abs(p))])
C0=design(800);C100=design(800,100);C700=design(700,80)
group=[design(f) for f in [800,1500,2500]]
cand=[C0,design(800,80),C100,design(800,120)]
M=np.array([metrics(c) for c in cand])
cases=[(L,R,1,'标称 L、R，1 拍'),(.0016,R,1,'电感 −20%'),(.0024,R,1,'电感 +20%'),
       (L,.05,1,'电阻降至 0.05 Ω'),(.0016,.05,1,'电感 −20%，R=0.05 Ω'),
       (L,R,2,'装载延迟 2 拍'),(.0016,.05,2,'电感 −20%，R=0.05 Ω，2 拍')]
rob=np.array([[analyze(c,l,r,d)[1] for c in [C0,C100,C700]] for l,r,d,_ in cases])
# Fig1 block diagram
fig,ax=plt.subplots(figsize=(12,4.5),layout='constrained')
ax.set(xlim=(0,12.5),ylim=(0,4.3));ax.axis('off')
summation(ax,1.4,2.35);arrow(ax,(.2,2.35),(1.16,2.35))
ax.text(.62,2.63,r'$i^*[k]$',ha='center');ax.text(1.09,2.60,'+');ax.text(1.65,2.02,'−')
arrow(ax,(1.64,2.35),(2.1,2.35));ax.text(1.87,2.61,'e',ha='center')
block(ax,2.12,1.82,2.06,1.06,'后向欧拉 PI',r'$C(z)$')
arrow(ax,(4.2,2.35),(4.96,2.35));ax.text(4.57,2.64,r'$u[k]$',ha='center')
block(ax,5.0,1.82,1.66,1.06,'装载延迟',r'$z^{-1}$',PURPLE)
arrow(ax,(6.7,2.35),(7.66,2.35));ax.text(7.16,2.61,r'$u[k-1]$',ha='center')
summation(ax,7.9,2.35);ax.text(7.59,2.61,'+')
arrow(ax,(7.9,3.68),(7.9,2.59),ORANGE);ax.text(7.9,3.86,r'$v_d[k]$ (V)',ha='center',color=ORANGE,fontsize=14)
ax.text(8.18,3.35,'直接进入对象的电压扰动',ha='left',color=ORANGE,fontsize=11);ax.text(8.12,2.66,'+',color=ORANGE)
arrow(ax,(8.14,2.35),(8.8,2.35));block(ax,8.83,1.82,2.5,1.06,'ZOH 精确 RL 对象',r'$b/(z-a)$',GREEN)
arrow(ax,(11.35,2.35),(12.28,2.35));ax.text(11.90,2.61,r'$i[k]$',ha='center')
line(ax,[(11.85,2.35),(11.85,.8),(1.4,.8)]);ax.scatter(11.85,2.35,s=18,color=GRAY);arrow(ax,(1.4,.8),(1.4,2.11))
ax.text(6.1,.47,r'$i[k+1]=a i[k]+b(u[k-1]+v_d[k])$',ha='center',fontsize=16)
fig.suptitle('两条输入路径：参考电流经控制器，电压扰动直接作用于对象',fontsize=16)
save(fig,'fig01_current_loop.png')
# Fig2 reference response and poles
fig,axs=plt.subplots(1,2,figsize=(11.2,4.7),gridspec_kw={'width_ratios':[1.45,1]},layout='constrained')
colors=[BLUE,GREEN,ORANGE]
for c,col,fc in zip(group,colors,[800,1500,2500]):
    y=simulate(c,1,0)
    axs[0].plot(t*1000,y,'o-',ms=3,lw=1.5,color=col,label=f'{fc} Hz')
    p=analyze(c)[2];p=p[np.argsort(abs(p))][:2]
    axs[1].scatter(p.real,p.imag,marker='x',s=75,lw=2,color=col,label=f'{fc} Hz')
ax=axs[0];ax.axhline(1,color=GRAY,ls='--',lw=.9,label='1 A 参考');ax.set(xlim=(0,1.5),ylim=(-.05,1.85),xlabel='时间 / ms',ylabel='电流 / A',title='1 A 参考阶跃（无执行器限幅）');grid(ax);ax.legend(loc='lower right')
ax=axs[1];ax.add_patch(Circle((0,0),1,facecolor='#DCEAF6',edgecolor=GRAY,ls='--',lw=1.1,zorder=0));ax.axvline(0,color=GRAY,lw=.8);ax.axhline(0,color=GRAY,lw=.8)
ax.scatter(a,0,s=64,facecolor='white',edgecolor=GRAY,lw=1.5,label='共同慢极点')
ax.set(xlim=(-1.2,1.2),ylim=(-1.2,1.2),aspect='equal',xticks=[-1,0,1],yticks=[-1,0,1],xlabel='Re(z)',ylabel='Im(z)',title='完整闭环极点');ax.legend(loc='upper center',bbox_to_anchor=(.5,-.18),ncol=2,fontsize=9)
fig.suptitle('零极点匹配：提高交越频率，超调明显增大',fontsize=16)
save(fig,'fig02_reference_poles.png')
# Fig3 baseline dual paths
y=simulate(C0,1,0);dy=simulate(C0,0,-2)
fig,axs=plt.subplots(1,2,figsize=(11.3,4.3),layout='constrained')
ax=axs[0];ax.axhspan(.98,1.02,color=GREEN,alpha=.13,label='±0.02 A 误差带')
ax.plot(t*1e3,y,'o-',color=BLUE,ms=3,lw=1.6,label='电流');ax.axhline(1,ls='--',color=GRAY,lw=.9)
ax.axvline(.45,ls=':',color=BLUE)
ax.annotate('0.45 ms 进入误差带',(.45,y[9]),(.72,.54),color=BLUE,arrowprops=dict(arrowstyle='-',color=BLUE),fontsize=11)
ax.set(xlim=(0,1.8),ylim=(-.05,1.12),xlabel='时间 / ms',ylabel='电流 / A',title='参考阶跃：1 A');grid(ax);ax.legend(loc='lower right',fontsize=10)
ax=axs[1];ax.axhspan(-.01,.01,color=GREEN,alpha=.13,label='±10 mA 误差带')
ax.plot(t*1e3,dy,color=ORANGE,lw=2,label='电流偏差');ax.axvline(30.1,ls=':',color=ORANGE)
ax.scatter(.45,dy[9],color=ORANGE,s=38,zorder=4)
ax.annotate('最大跌落 0.191 A',(.45,dy[9]),(5,-.207),arrowprops=dict(arrowstyle='-',color=ORANGE),color=ORANGE,fontsize=10)
ax.annotate('30.1 ms 进入误差带',(30.1,dy[602]),(16,-.087),arrowprops=dict(arrowstyle='-',color=ORANGE),color=ORANGE,fontsize=11)
ax.set(xlim=(0,45),ylim=(-.23,.025),xlabel='时间 / ms',ylabel='电流偏差 / A',title='对象输入端：−2 V 持续扰动');grid(ax);ax.legend(loc='lower right',fontsize=10)
fig.suptitle('同一套 800 Hz PI：参考跟踪 0.45 ms，扰动恢复 30.1 ms',fontsize=15)
save(fig,'fig03_disturbance_blindspot.png')
# Fig4 candidate scan
fz=[C0[3]/(2*np.pi*C0[2]),80,100,120]
labels=['15.96\n（匹配）','80','100','120']
fig,axs=plt.subplots(1,2,figsize=(10.8,4.3),layout='constrained')
x=np.arange(4)
ax=axs[0];ax.bar(x,M[:,1],width=.58,color=[BLUE,GRAY,GREEN,GRAY]);ax.axhline(60,ls='--',color=ORANGE,lw=1.2,label='60° 目标')
for k,v in enumerate(M[:,1]):ax.text(k,v+1.1,f'{v:.2f}°',ha='center',fontsize=11)
ax.set(xticks=x,xticklabels=labels,ylim=(0,80),ylabel='相位裕度 / °',xlabel='积分转折频率 / Hz',title='名义裕度降低');grid(ax);ax.legend(loc='upper right',fontsize=10)
ax=axs[1];ax.bar(x,M[:,5],width=.58,color=[BLUE,GRAY,GREEN,GRAY])
for k,v in enumerate(M[:,5]):ax.text(k,v+1,f'{v:.2f}',ha='center',fontsize=11)
ax.set(xticks=x,xticklabels=labels,ylim=(0,36),ylabel='恢复时间 / ms',xlabel='积分转折频率 / Hz',title='扰动恢复至 ±10 mA 加快');grid(ax)
fig.suptitle('固定 800 Hz 交越：独立选择积分转折频率',fontsize=16)
save(fig,'fig04_zero_tradeoff.png')
# Fig5 reference and disturbance overlay, slow poles
fig,axs=plt.subplots(1,3,figsize=(13.0,4.4),gridspec_kw={'width_ratios':[1.15,1.15,1]},layout='constrained')
for c,col,label in [(C0,BLUE,'零极点匹配'),(C100,GREEN,'100 Hz 零点')]:
    y=simulate(c,1,0);dy=simulate(c,0,-2)
    axs[0].plot(t*1e3,y,color=col,lw=2,label=label)
    axs[1].plot(t*1e3,dy,color=col,lw=2,label=label)
    p=analyze(c)[2];axs[2].scatter(p.real,p.imag,marker='x',s=78,color=col,lw=2,label=label)
ax=axs[0];ax.axhspan(.98,1.02,color=GRAY,alpha=.12);ax.axhline(1,color=GRAY,ls='--',lw=.8)
ax.set(xlim=(0,6),ylim=(-.025,1.15),xlabel='时间 / ms',ylabel='电流 / A',title='1 A 参考阶跃');grid(ax);ax.legend(loc='lower right',fontsize=10)
ax=axs[1];ax.axhspan(-.01,.01,color=GRAY,alpha=.12);ax.axvline(4.65,color=GREEN,ls=':',lw=1.2);ax.axvline(30.1,color=BLUE,ls=':',lw=1.2)
ax.text(5.6,-.052,'4.65 ms',color=GREEN,fontsize=10);ax.text(31.2,-.052,'30.1 ms',color=BLUE,fontsize=10)
ax.set(xlim=(0,45),ylim=(-.205,.025),xlabel='时间 / ms',ylabel='电流偏差 / A',title='−2 V 输入扰动');grid(ax)
ax=axs[2];ax.axhline(0,color=GRAY,lw=.8);ax.axvline(1,color=GRAY,ls='--',lw=.9,label='单位圆右端')
ax.annotate('0.99501',(a,0),(.80,.075),color=BLUE,fontsize=10,arrowprops=dict(arrowstyle='-',color=BLUE))
p100=max(analyze(C100)[2].real);ax.annotate('0.96569',(p100,0),(.73,-.078),color=GREEN,fontsize=10,arrowprops=dict(arrowstyle='-',color=GREEN))
ax.set(xlim=(.32,1.035),ylim=(-.12,.12),xlabel='Re(z)',ylabel='Im(z)',title='完整极点（右侧局部）');grid(ax);ax.legend(loc='upper left',fontsize=9)
fig.suptitle('同一交越频率：抗扰更快，但参考超调与相位裕度需要权衡',fontsize=16)
save(fig,'fig05_compare_designs.png')
# Fig6 matched BW and crossover
f=np.geomspace(10,fs/2,1200);ol=loop(f,C0);cl=ol/(1+ol)
bw=bisect(lambda f:abs(loop(f,C0)/(1+loop(f,C0)))-1/np.sqrt(2),1,fs/2)
fig,axs=plt.subplots(1,2,figsize=(10.8,4.3),layout='constrained')
for ax,resp,c,mark,v,ttl in [(axs[0],ol,BLUE,800,0,'开环：0 dB 交越'),(axs[1],cl,GREEN,bw,-20*np.log10(np.sqrt(2)),'闭环：−3.0103 dB 带宽')]:
    ax.semilogx(f,20*np.log10(abs(resp)),color=c,lw=2);ax.axhline(v,color=GRAY,ls='--',lw=.9);ax.axvline(mark,color=c,ls=':',lw=1.1)
    ax.scatter(mark,v,color=c,s=42,zorder=3);ax.annotate(f'{mark:.0f} Hz',(mark,v),(mark/4,v-9),color=c,arrowprops=dict(arrowstyle='-',color=c))
    ax.set(xlim=(10,1e4),ylim=(-22,45 if v==0 else 3.5),xlabel='频率 / Hz',ylabel='增益 / dB',title=ttl);grid(ax)
fig.suptitle('800 Hz 零极点匹配：交越频率不等于闭环带宽',fontsize=16)
save(fig,'fig06_bandwidth.png')
# Fig7 grouped dot comparison
fig,ax=plt.subplots(figsize=(10.6,5.3),layout='constrained');row=np.arange(len(cases))
ax.axvline(60,color=GRAY,ls='--',lw=1.1,label='60° 目标')
for j,(c,label,marker,offset) in enumerate([(BLUE,'800 Hz 匹配','o',-.18),(GREEN,'800 Hz / 100 Hz','s',0),(ORANGE,'700 Hz / 80 Hz','D',.18)]):
    ax.scatter(rob[:,j],row+offset,s=70,c=c,marker=marker,label=label,zorder=3)
ax.set(yticks=row,yticklabels=[case[-1] for case in cases],xlim=(34,76),xlabel='相位裕度 / °',title='每套 PI 系数固定，重新计算实际交越频率与裕度')
ax.invert_yaxis();ax.grid(axis='both',alpha=.7);ax.legend(loc='upper center',bbox_to_anchor=(.5,-.12),ncol=4,fontsize=10)
fig.suptitle('名义设计满足 60°，并不代表参数偏差和延迟变化后仍满足',fontsize=15)
save(fig,'fig07_robustness.png')
# Fig8 voltage to modulation dimension conversion
fig,ax=plt.subplots(figsize=(11.7,4.0),layout='constrained')
ax.set(xlim=(0,12.1),ylim=(0,4));ax.axis('off')
arrow(ax,(.2,2.1),(.9,2.1));ax.text(.55,2.37,r'$e$ (A)',ha='center')
block(ax,.93,1.56,2.32,1.08,'电压型 PI',r'$u=K_p e+x$')
arrow(ax,(3.3,2.1),(4.02,2.1));ax.text(3.66,2.34,r'$u$ (V)',ha='center')
summation(ax,4.29,2.1);ax.text(4.03,2.36,'+');arrow(ax,(4.29,3.21),(4.29,2.34),GREEN)
ax.text(4.29,3.39,r'$v_{out,ff}$ (V)',ha='center',color=GREEN,fontsize=14);ax.text(4.55,2.41,'+',color=GREEN)
arrow(ax,(4.53,2.1),(5.22,2.1));block(ax,5.25,1.56,2.20,1.08,'母线归一化',r'$1/V_{dc}$',GREEN)
arrow(ax,(7.5,2.1),(8.14,2.1));ax.text(7.82,2.40,r'$m^*$',ha='center')
block(ax,8.17,1.56,2.35,1.08,'总调制指令限幅',r'$m_{sat}$',ORANGE)
arrow(ax,(10.56,2.1),(11.89,2.1));ax.text(11.2,2.39,'有符号调制比',ha='center',fontsize=10)
ax.text(6.0,.92,r'$V_{dc}=400\ \mathrm{V}:\quad K_p=9.80\ \mathrm{V/A}\ \longrightarrow\ K_{p,m}=0.02450\ \mathrm{A}^{-1}$',ha='center',fontsize=15)
ax.text(6.0,.38,'理想平均桥电压映射：不是单个开关管的 duty 或 CMPA',ha='center',color=GRAY,fontsize=11)
fig.suptitle('量纲转换：先合成电压，再换算调制比',fontsize=16)
save(fig,'fig08_normalization.png')
# Numerical regression
assert np.allclose(M[:,0],800,atol=1e-8)
assert np.allclose(M[:,1],[68.4,63.92305445591845,62.554376062622225,61.20201866614484],atol=1e-9)
assert np.allclose(M[:,5],[30.1,5.85,4.65,3.85],atol=1e-9)
assert np.allclose(M[[0,2],2],[0,8.721030043160627],atol=1e-9)
assert np.allclose(M[[0,2],3],[.45,2.9],atol=1e-9)
assert np.allclose(M[[0,2],4],[.1910143885865236,.18187478077231437],atol=1e-9)
assert np.isclose(bw,1468.7108085587467)
assert np.all(rob[:5,2]>60) and np.all(rob[5:,:]<60)
expected=np.array([[68.4,62.55437606,65.98340623],
 [63.18724186,58.58071091,62.56454233],
 [71.78576830,64.73876176,67.83697781],
 [67.54588869,61.70139291,65.00746309],
 [62.33583590,57.72794757,61.58823652],
 [54,48.15437606,53.38340623],
 [44.30683926,39.74636620,45.85226451]])
assert np.max(abs(rob-expected))<1e-7
print('Candidate metrics [fc, PM, OS%, ref settle ms, disturbance peak A, disturbance settle ms, radius]:\n',M)
print('Controller [z0,S,Kp,Ki]:',C0,C100,C700)
print('Robust PM:\n',rob)
Z50=np.exp(2j*np.pi*50*Ts)
gd50=np.array([abs(b/(Z50-a)/(1+loop(50,c))) for c in (C0,C100)])
assert np.allclose(gd50,[.09498944581687363,.04649525600943471],atol=1e-12)
print('50 Hz disturbance gains (A/V):',gd50)
print('Bandwidth:',bw)
print('All numerical checks passed.')
