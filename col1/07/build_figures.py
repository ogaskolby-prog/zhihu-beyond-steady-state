from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch,Circle
from pr_reference import *
P=Path(__file__).resolve().parent;out=P/'images';out.mkdir(exist_ok=True)
font=font_manager.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
font_manager.fontManager.addfont(font.get_file())
blue,orange,green,purple,gray='#2166AC','#C65329','#25836D','#8055A5','#667085'
plt.rcParams.update({'font.family':font.get_name(),'font.size':11,'axes.titlesize':13,'axes.labelsize':11,'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#8490A0','axes.labelcolor':'#233045','text.color':'#233045','grid.color':'#DDE3EA','axes.axisbelow':True,'legend.frameon':True,'legend.facecolor':'white','legend.framealpha':0.93,'legend.edgecolor':'#DDE3EA','axes.unicode_minus':False,'mathtext.fontset':'stix'})
def save(fig,name):
    fig.savefig(out/name,dpi=250,bbox_inches='tight',pad_inches=.18);plt.close(fig)
def grid(ax):ax.grid(True,alpha=.8)
def block(ax,x,y,w,h,text,subtitle='',c=blue):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.035,rounding_size=.08',facecolor=c+'12',edgecolor=c,lw=1.5))
    ax.text(x+w/2,y+h*(.68 if subtitle else .5),text,ha='center',va='center',color=c)
    if subtitle:ax.text(x+w/2,y+h*.25,subtitle,ha='center',va='center',fontsize=12)
def arrow(ax,p,q,c=gray):
    ax.annotate('',q,p,arrowprops={'arrowstyle':'->','color':c,'lw':1.4,'shrinkA':0,'shrinkB':0})
def route(ax,pts,c=gray):
    ax.plot(*zip(*pts[:-1]),color=c,lw=1.4);arrow(ax,pts[-2],pts[-1],c)
def node(ax,x,y):
    ax.add_patch(Circle((x,y),.16,facecolor='white',edgecolor=gray,lw=1.3));ax.text(x,y,'Σ',ha='center',va='center')
# 1 resonant frequency 50
fig,axs=plt.subplots(1,2,figsize=(10.6,3.8),layout='constrained')
f=np.geomspace(.03,2000,6000);s=2j*np.pi*f
pi=KP+KI/s;pr=KP+2*KR*WC*s/(s*s+2*WC*s+W0*W0)
ideal=KP+2*KR*WC*s/(s*s+W0*W0)
ax=axs[0];ax.semilogx(f,20*np.log10(abs(pi)),c=blue,lw=2,label='PI');ax.semilogx(f,20*np.log10(abs(pr)),c=orange,lw=2,label='准 PR');ax.semilogx(f,20*np.log10(abs(ideal)),c=purple,lw=1.3,ls='--',label='理想 PR')
ax.axvline(50,c=gray,ls=':');ax.set(xlabel='频率 (Hz)',ylabel='控制器幅值 (dB，相对 1 A/V)',title='PI 强调直流，PR 强调 50 Hz');ax.legend();grid(ax)
ax=axs[1];f=np.linspace(44,56,1501);s=2j*np.pi*f
for wc_h,c in [(.5,blue),(1,orange),(2,green)]:
 wc=2*np.pi*wc_h; ax.plot(f,abs(2*KR*wc*s/(s*s+2*wc*s+W0*W0)),lw=2,c=c,label=f'fb = {wc_h:g} Hz')
ax.axvline(50,c=gray,ls=':');ax.axhline(KR/np.sqrt(2),c=gray,ls='--',lw=.8)
ax.set(xlabel='频率 (Hz)',ylabel='谐振支路增益 (A/V)',title='谐振增益固定，改变带宽参数 fb');grid(ax);ax.legend()
save(fig,'fig01_pi_pr_frequency.png')
# 2 real system architecture
fig,ax=plt.subplots(figsize=(12,5));ax.set(xlim=(0,12),ylim=(0,5));ax.axis('off')
ax.text(.25,4.75,'离网电压外环与电感电流内环（平均模型）',fontsize=15,weight='bold')
Y=3.2;ax.text(.13,Y+.22,r'$v_{ref}[k]$');arrow(ax,(.19,Y),(.83,Y));node(ax,.99,Y);ax.text(.78,Y-.28,'−')
block(ax,1.35,Y-.35,1.3,.7,'电压外环','PR',orange);arrow(ax,(1.15,Y),(1.35,Y))
node(ax,3.23,Y);arrow(ax,(2.65,Y),(3.07,Y));ax.text(3.23,3.67,r'$i_{load}[k]$',ha='center',color=green);arrow(ax,(3.23,3.53),(3.23,Y+.16),green)
node(ax,4.22,Y);arrow(ax,(3.39,Y),(4.06,Y));ax.text(3.72,Y+.22,r'$i^*_L$',ha='center');ax.text(4.06,Y-.28,'−')
block(ax,4.57,Y-.35,1.2,.7,'电流内环',r'$K_{pi}$');arrow(ax,(4.38,Y),(4.57,Y))
node(ax,6.35,Y);arrow(ax,(5.77,Y),(6.19,Y));ax.text(6.35,3.7,r'$v_o[k]$',ha='center',color=green);arrow(ax,(6.35,3.54),(6.35,Y+.16),green)
block(ax,6.85,Y-.35,1.38,.7,'PWM 装载',r'$z^{-1}$',purple);arrow(ax,(6.51,Y),(6.85,Y))
block(ax,8.65,Y-.35,1.22,.7,'平均电压','ZOH',purple);arrow(ax,(8.23,Y),(8.65,Y))
block(ax,10.3,Y-.35,1.35,.7,'LC + 负载','连续对象',orange);arrow(ax,(9.87,Y),(10.3,Y))
block(ax,9.8,1.55,1.85,.7,'ADC 采样',r'$i_L, v_o, i_{load}$',green);route(ax,[(10.98,Y-.35),(10.98,2.25)],green)
route(ax,[(10.25,1.55),(10.25,1.12),(4.22,1.12),(4.22,Y-.16)],green);ax.text(6.7,1.17,r'$i_L[k]$',ha='center',color=green)
route(ax,[(11.15,1.55),(11.15,.55),(.99,.55),(.99,Y-.16)],green);ax.text(6.7,.28,r'$v_o[k]$',ha='center',color=green)
ax.text(.25,4.15,'负载电流前馈和输出电压前馈均为采样值；本例将二者纳入离散模型。',fontsize=11)
save(fig,'fig02_dual_loop.png')
# 3 waveform + error
t,yp=simulate('PI');_,yr=simulate('PR');_,yi=simulate('ideal')
sel=(t>=.46-1e-12)&(t<=.5+1e-12);tt=(t[sel]-.46)*1e3
fig,axs=plt.subplots(1,2,figsize=(10.7,3.8),layout='constrained')
ax=axs[0];ax.plot(tt,yp[sel,0],c=gray,ls='--',lw=2,label='230 V RMS 参考');ax.plot(tt,yp[sel,1],c=blue,lw=1.9,label='PI');ax.plot(tt,yr[sel,1],c=orange,lw=1.7,label='准 PR');ax.set(title='两者都有正弦输出，PI 却明显滞后',xlabel='稳态时间 (ms)',ylabel='输出电压 (V)',ylim=(-375,435));grid(ax);ax.legend(loc='upper center',ncol=3)
ax=axs[1];ax.plot(tt,yp[sel,0]-yp[sel,1],c=blue,label='PI：26.27%',lw=2);ax.plot(tt,yr[sel,0]-yr[sel,1],c=orange,label='准 PR：0.873%',lw=2);ax.plot(tt,yi[sel,0]-yi[sel,1],c=purple,ls='--',label='理想 PR：数值零',lw=1.3);ax.set(title='逐点误差，而不是只看输出 RMS',xlabel='稳态时间 (ms)',ylabel='电压误差 (V)',ylim=(-96,114));grid(ax);ax.legend(loc='upper center',ncol=3)
save(fig,'fig03_tracking.png')
# 4 frequency detuning / loop margins
fig,axs=plt.subplots(1,2,figsize=(10.5,3.8),layout='constrained');A,B,H=model()
f=np.linspace(47,53,1201);P=plant(A,B,H,f)
for wh,col in [(.5,blue),(1,orange),(2,green)]:
    b,a=coeff(wc=2*np.pi*wh); S=1/(1+P*cf(b,a,f));axs[0].plot(f,100*abs(S),lw=2,c=col,label=f'fb = {wh:g} Hz')
    m=metrics(wc=2*np.pi*wh);axs[1].scatter(m['fc'][0],m['pm'][0],s=75,c=col);axs[1].annotate(f'fb = {wh:g} Hz：{m["pm"][0]:.1f}°',(m['fc'][0],m['pm'][0]),xytext=(6,5),textcoords='offset points',color=col)
axs[0].axvline(50,c=gray,ls=':');axs[0].axhline(1,c=gray,ls='--');axs[0].set(xlabel='参考频率 (Hz)',ylabel='误差 RMS / 参考 RMS (%)',title='加宽谐振带宽 fb：偏频时误差减小');axs[0].legend(loc='upper center');grid(axs[0])
axs[1].axhline(60,c=gray,ls='--',lw=1,label='60° 设计目标');axs[1].set(xlabel='交越频率 (Hz)',ylabel='相位裕度 (°)',title='代价：交越点移动、裕度下降',xlim=(179,236),ylim=(45,80));grid(axs[1]);axs[1].legend(loc='lower left')
save(fig,'fig04_design_tradeoff.png')
# 5 ideal resonator discretization and coefficient precision
fig,axs=plt.subplots(1,2,figsize=(10.7,3.8),layout='constrained');t=np.arange(4001)*Ts
for lab,z,col,ls in zip(['前向欧拉','后向欧拉','Tustin / 预畸变'],discrete_ideal_poles()[:3],[orange,green,blue],['-','-','--']):
    axs[0].plot(1e3*t,abs(z)**np.arange(len(t)),c=col,ls=ls,lw=2,label=lab)
axs[0].set(title='理想谐振器：零输入包络',xlabel='时间 (ms)',ylabel='归一化幅值');axs[0].legend();grid(axs[0])
br,a=resonator();f=np.linspace(44,60,1601)
axs[1].plot(f,abs(cf(br,a,f)),c=blue,lw=2,label='全精度系数')
axs[1].plot(f,abs(cf(br,np.round(a,4),f)),c=orange,lw=2,label='仅分母四位小数')
axs[1].axvline(50,c=gray,ls=':');axs[1].set(title='四舍五入，50 Hz 谐振峰被移走',xlabel='频率 (Hz)',ylabel='谐振支路增益 (A/V)');axs[1].legend();grid(axs[1])
save(fig,'fig05_discretization.png')
# 6 damping
fig,axs=plt.subplots(1,2,figsize=(10.7,3.8),layout='constrained')
t=np.arange(301)*Ts
for k,col in [(0,blue),(3,orange),(10,green)]:
    y=lc_decay(k);axs[0].plot(t*1e3,y[:,1],c=col,lw=1.7,label=f'Kad = {k} Ω')
axs[0].set(title='空载 LC 自然响应：电容电流反馈',xlabel='时间 (ms)',ylabel='电容电压 (V)');axs[0].legend();grid(axs[0])
ka=np.linspace(0,42,301)
for d,col in [(0,blue),(1,orange),(2,purple)]:
    rho=[max(abs(damping(k,d))) for k in ka];axs[1].plot(ka,rho,c=col,lw=2,label=f'额外延迟 {d} 拍')
axs[1].axhline(1,c=gray,ls='--');axs[1].set(title='数字有源阻尼：增益过大可能失稳',xlabel='电容电流反馈增益 (Ω)',ylabel='最大极点模长');axs[1].legend();grid(axs[1])
save(fig,'fig06_active_damping.png')
# 7 delay and parameter sensitivity
fig,axs=plt.subplots(1,2,figsize=(10.5,3.8),layout='constrained')
ds=np.arange(9);inner=[];full=[]
for d in ds:
 A,B,H=model(d=d);inner.append(max(abs(np.linalg.eigvals(A))));full.append(max(abs(np.linalg.eigvals(closed(A,B,H,*coeff())))))
axs[0].plot(ds,inner,'o-',c=blue,label='内环闭合 / 外环打开');axs[0].plot(ds,full,'s-',c=orange,label='完整双闭环');axs[0].axhline(1,c=gray,ls='--');axs[0].set(title='额外装载延迟扫描',xlabel='额外装载延迟 (拍)',ylabel='最大极点模长');axs[0].legend();grid(axs[0])
for x,rr in enumerate([np.inf,26.45,13.225,10.58]):
 for l in [L*.8,L,L*1.2]:
  for c in [C*.8,C,C*1.2]:
   for d,col in [(0,blue),(1,orange),(2,green)]:
    A,B,H=model(rr,d,1,l,c);rho=max(abs(np.linalg.eigvals(closed(A,B,H,*coeff()))))
    axs[1].scatter(x+(d-1)*.14,rho,c=col,alpha=.6,s=16,label=f'{d} 拍' if x==0 and l==L*.8 and c==C*.8 else None)
axs[1].axhline(1,c=gray,ls='--');axs[1].set_xticks(range(4),['空载','2 kW','4 kW','5 kW']);axs[1].set(title='L、C 各 ±20%：108 个线性工况',xlabel='阻性负载（230 V 标称）',ylabel='完整闭环最大极点模长',ylim=(.972,1.002));axs[1].legend();grid(axs[1])
save(fig,'fig07_stability.png')
# 8 load step at peak
fig,axs=plt.subplots(1,2,figsize=(10.5,3.8),layout='constrained')
t,y=simulate(rload=26.45,loadstep=(.405,13.225));_,ys=simulate(rload=26.45,loadstep=(.405,13.225),limit=400)
sel=(t>=.4045)&(t<=.408)
for j,lab,col in [(3,'原始指令',blue),(5,'限幅指令',orange),(6,'已生效指令',purple)]:
 axs[0].step((t[sel]-.405)*1e3,ys[sel,j],where='post',label=lab,c=col,lw=1.7)
axs[0].axhline(400,c=gray,ls='--',label='400 V 理想母线');axs[0].axvline(0,c=gray,ls=':');axs[0].set(title='电压峰值处负载突增：指令触限',xlabel='相对负载切换的时间 (ms)',ylabel='桥臂平均电压 (V)');axs[0].legend();grid(axs[0])
axs[1].plot((t[sel]-.405)*1e3,y[sel,1],c=blue,label='线性模型（不限制指令）',lw=1.8);axs[1].plot((t[sel]-.405)*1e3,ys[sel,1],c=orange,label='仅桥臂电压限幅',lw=1.8);axs[1].plot((t[sel]-.405)*1e3,ys[sel,0],c=gray,ls='--',label='参考');axs[1].axvline(0,c=gray,ls=':');axs[1].set(title='小信号稳定不等于电压指令可实现',xlabel='相对负载切换的时间 (ms)',ylabel='输出电压 (V)');axs[1].legend();grid(axs[1])
save(fig,'fig08_load_step_limit.png')
# 9 no-ff loop gain & closed-loop output impedance
fig,axs=plt.subplots(1,2,figsize=(10.8,3.95),layout='constrained')
fg=np.geomspace(2,4000,4000)
A4,B4,H4=model(Rnom,1,0);An,Bn,Hn=model(np.inf,1,0)
b15,a15=coeff('PR',KP,1.5,WC);b80,a80=coeff('PR',KP,8.0,WC)
axs[0].semilogx(fg,20*np.log10(abs(plant(A4,B4,H4,fg)*cf(b15,a15,fg))),c=blue,lw=1.9,label='4 kW 无前馈 (Kr=1.5：双交越)')
axs[0].semilogx(fg,20*np.log10(abs(plant(A4,B4,H4,fg)*cf(b80,a80,fg))),c=green,lw=1.9,label='4 kW 无前馈 (Kr=8：PM 82.0°)')
axs[0].semilogx(fg,20*np.log10(abs(plant(An,Bn,Hn,fg)*cf(b80,a80,fg))),c=orange,ls='--',lw=1.9,label='空载 无前馈 (Kr=8：PM 28.3°)')
axs[0].axhline(0,c=gray,ls='--');axs[0].set(xlim=(2,4000),ylim=(-25,60),xlabel='频率 (Hz)',ylabel='外环开环增益 (dB)',title='无负载前馈：满载双交越与空载裕度收缩');axs[0].legend(loc='upper right');grid(axs[0])
fz=np.linspace(20,400,1200)
axs[1].plot(fz,out_impedance('PR',np.inf,0,fz),c=orange,lw=2,label='准 PR（空载源，无前馈）')
axs[1].plot(fz,out_impedance('PR',Rnom,0,fz),c=green,lw=2,label='准 PR（4 kW 增量，无前馈）')
axs[1].plot(fz,out_impedance('PR',np.inf,1,fz),c=blue,lw=2,label='准 PR（空载源，有前馈）')
axs[1].plot(fz,out_impedance('PI',np.inf,1,fz),c=purple,ls='--',lw=1.6,label='PI（空载源，有前馈）')
for h in (50,150,250,350):axs[1].axvline(h,c=gray,ls=':')
axs[1].set(xlim=(20,400),ylim=(0,31),xlabel='频率 (Hz)',ylabel='闭环输出阻抗 |Zo(f)| (Ω)',title='50 Hz 低阻抗不等于 3/5/7 次谐波低阻抗');axs[1].legend(loc='upper right',ncol=2);grid(axs[1])
save(fig,'fig09_ff_and_impedance.png')
print('generated',len(list(out.glob('*.png'))),'figures')
