from pathlib import Path
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, Circle
from reference import *
ROOT=Path(__file__).resolve().parent; OUT=ROOT/'images'; OUT.mkdir(exist_ok=True)
BLUE,ORANGE,GREEN,GRAY,PURPLE='#2166AC','#C65329','#25836D','#667085','#8055A5'
fp='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
font_manager.fontManager.addfont(fp)
plt.rcParams.update({'font.family':font_manager.FontProperties(fname=fp).get_name(),'font.size':11,'axes.titlesize':13,'axes.labelsize':11,'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#8490A0','axes.labelcolor':'#233045','xtick.color':'#465469','ytick.color':'#465469','text.color':'#233045','grid.color':'#DDE3EA','grid.linewidth':.7,'axes.axisbelow':True,'legend.frameon':False,'savefig.facecolor':'white','axes.unicode_minus':False,'mathtext.fontset':'stix'})
def save(fig,n):
    fig.savefig(OUT/n,dpi=250,bbox_inches='tight',pad_inches=.18);plt.close(fig)
def box(ax,x,y,w,h,label,sub='',c=BLUE):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.035,rounding_size=.08',facecolor=c+'12',edgecolor=c,lw=1.5))
    ax.text(x+w/2,y+h*(.68 if sub else .5),label,ha='center',va='center',color=c,fontsize=11)
    if sub:ax.text(x+w/2,y+h*.25,sub,ha='center',va='center',fontsize=12)
def arrow(ax,p,q,c=GRAY):
    ax.annotate('',q,p,arrowprops=dict(arrowstyle='->',color=c,lw=1.4,shrinkA=0,shrinkB=0))
def route(ax,coords,c=GRAY): 
    ax.plot(*zip(*coords[:-1]),color=c,lw=1.4);arrow(ax,coords[-2],coords[-1],c)
def node(ax,x,y,txt='Σ'):
    ax.add_patch(Circle((x,y),.19,facecolor='white',edgecolor=GRAY,lw=1.4));ax.text(x,y,txt,ha='center',va='center',fontsize=11)
def grid(ax):ax.grid(alpha=.8)
# 1 architecture
fig,ax=plt.subplots(figsize=(12,3.4));ax.set(xlim=(0,12),ylim=(0,3.3));ax.axis('off')
ax.text(.15,3.05,'离散控制与连续电路的边界',fontsize=15,weight='bold')
ax.text(.12,2.15,r'$i_{ref}[k]$',ha='left');arrow(ax,(.79,2.2),(1.08,2.2));node(ax,1.27,2.2);ax.text(1.1,1.85,'−')
box(ax,1.65,1.82,1.33,.76,'数字 PI','限幅 / 反算');arrow(ax,(1.46,2.2),(1.65,2.2))
box(ax,3.4,1.82,1.43,.76,'装载延迟',r'$z^{-1}$',PURPLE);arrow(ax,(2.98,2.2),(3.4,2.2))
box(ax,5.25,1.82,1.25,.76,'保持指令','ZOH',PURPLE);arrow(ax,(4.83,2.2),(5.25,2.2))
node(ax,7.15,2.2);arrow(ax,(6.5,2.2),(6.96,2.2));ax.text(7.15,2.88,r'$v_d$',ha='center');arrow(ax,(7.15,2.72),(7.15,2.39))
box(ax,7.65,1.82,1.55,.76,'RL 连续对象',r'$1/(Ls+R)$',ORANGE);arrow(ax,(7.34,2.2),(7.65,2.2))
box(ax,9.95,1.82,1.5,.76,'ADC 采样','ZOH',GREEN);arrow(ax,(9.2,2.2),(9.95,2.2));ax.text(9.58,2.42,r'$i_L(t)$',ha='center')
route(ax,[(11.45,2.2),(11.78,2.2),(11.78,.72),(1.27,.72),(1.27,2.01)],GREEN)
ax.text(6.5,.45,r'$i_L[k]$：每 50 μs 更新，连续对象仍在变化',ha='center',color=GREEN)
save(fig,'fig01_model_architecture.png')
# 2 PI block
fig,ax=plt.subplots(figsize=(11.4,4.6));ax.set(xlim=(0,11.8),ylim=(0,4.5));ax.axis('off')
ax.text(.15,4.19,'把一拍 PI 的计算顺序画出来',fontsize=15,weight='bold')
ax.text(.13,2.92,r'$e[k]$');route(ax,[(.65,2.95),(.85,2.95),(.85,3.45),(1.3,3.45)]);route(ax,[(.85,2.95),(.85,2.22),(1.3,2.22)])
box(ax,1.3,3.1,1.4,.7,'比例',r'$K_p$');box(ax,1.3,1.87,1.4,.7,'积分增量',r'$K_iT_s$');node(ax,3.35,2.22);arrow(ax,(2.7,2.22),(3.16,2.22))
node(ax,4.85,3.45);arrow(ax,(2.7,3.45),(4.66,3.45));route(ax,[(3.54,2.22),(4.85,2.22),(4.85,3.26)]);ax.text(3.81,2.48,r'$x_{try}[k]$')
box(ax,5.4,3.1,1.4,.7,'限幅',r'$\pm U_{max}$',ORANGE);arrow(ax,(5.04,3.45),(5.4,3.45));arrow(ax,(6.8,3.45),(8.0,3.45));ax.text(7.4,3.67,r'$u_{sat}[k]$',ha='center');ax.text(5.08,3.68,r'$u^*$',ha='center')
node(ax,8.5,2.22);route(ax,[(7.6,3.45),(8.5,3.45),(8.5,2.41)],ORANGE);route(ax,[(5.18,3.45),(5.18,2.8),(8.95,2.8),(8.95,2.22),(8.69,2.22)],GRAY);ax.text(8.72,2.43,'−')
box(ax,6.5,1.87,1.37,.7,'反算增量',r'$K_{aw}T_s$',PURPLE);arrow(ax,(8.31,2.22),(7.87,2.22),PURPLE)
node(ax,4.85,.95);route(ax,[(3.8,2.22),(3.8,.95),(4.66,.95)]);route(ax,[(6.5,2.22),(6.18,2.22),(6.18,.95),(5.04,.95)],PURPLE)
box(ax,2.05,.6,1.4,.7,'积分记忆',r'$z^{-1}$',GREEN);arrow(ax,(4.66,.95),(3.45,.95));route(ax,[(2.05,.95),(1.75,.95),(1.75,.36),(3.35,.36),(3.35,2.03)],GREEN);ax.text(2.55,.12,r'$x_{old}[k]$',ha='center',color=GREEN)
ax.text(9.28,2.22,'残差：实际限幅值\n减去原始指令',va='center',fontsize=11)
save(fig,'fig02_pi_block.png')
# 3 timing
fig,ax=plt.subplots(figsize=(10,3.8));ax.set(xlim=(-8,155),ylim=(-.35,3.8));ax.axis('off')
for x in [0,50,100,150]:
    ax.axvline(x,ymin=.08,ymax=.82,ls='--',lw=.85,color='#b6c2cf')
    ax.text(x,-.1,f'{x} μs',ha='center')
ax.text(0,3.55,'同一采样周期，指令生效时间不同',fontsize=15,weight='bold')
rows=[(2.78,'ADC / PI',GREEN),(1.85,'直接生效',BLUE),(.90,'下一拍装载',ORANGE)]
for y,label,c in rows:
    ax.text(-4,y+.31,label,color=c,ha='left',weight='bold')
for k in range(3):
    x=50*k
    ax.plot(x,2.76,'o',c=GREEN,ms=5);ax.text(x+3,2.76,f'算 u[{k}]',va='center',fontsize=10)
    for y,lab,c in [(1.85,f'u[{k}]',BLUE),(.9,'初始 0' if k==0 else f'u[{k-1}]',ORANGE)]:
        ax.add_patch(plt.Rectangle((x,y-.12),50,.24,fc=c+'23',ec=c,lw=1.4));ax.text(x+25,y,lab,ha='center',va='center')
ax.text(75,.34,'计算结果 u[0] 到 50 μs 才装载；100 μs 采到它造成的电流变化',ha='center',fontsize=10)
save(fig,'fig03_timing.png')
# 4 first interval
kp,ki=gains(); kpe,kie=gains(fz=100)
t,A,*_=run(kp,ki,d=0,stop=.002);_,B,*_=run(kp,ki,d=1,stop=.002)
fig,axs=plt.subplots(1,2,figsize=(10.4,3.7),layout='constrained')
ax=axs[0]
for Y,c,lab in [(A,BLUE,'当拍生效'),(B,ORANGE,'下一拍生效')]:
    ax.step(t[:7]*1e6,Y[:7,2],where='post',c=c,label=lab,lw=2)
ax.set(xlabel='时间 (μs)',ylabel='实际电压指令 (V)',title='前六拍的 PWM 平均电压');ax.legend();grid(ax)
ax=axs[1]
for Y,c,lab in [(A,BLUE,'当拍生效'),(B,ORANGE,'下一拍生效')]:
    ax.plot(t*1e3,Y[:,0],'-o',c=c,label=lab,ms=2.8,lw=1.7)
ax.axhline(1,c=GRAY,ls='--',lw=.9);ax.axhspan(.98,1.02,color=GREEN,alpha=.10)
ax.set(xlabel='时间 (ms)',ylabel='采样电流 (A)',title='起步晚一拍，整定时间却不一定更长',xlim=(0,1.2));grid(ax);ax.legend(loc='lower right')
save(fig,'fig04_delay_comparison.png')
# 5 tracking disturbance
t,A,*_=run(kp,ki,stop=.04);_,B,*_=run(kpe,kie,stop=.04)
_,D,*_=run(kp,ki,ra=0,vd=-2,stop=.04);_,E,*_=run(kpe,kie,ra=0,vd=-2,stop=.04)
fig,axs=plt.subplots(1,2,figsize=(10.4,3.75),layout='constrained')
for ax,Y,Z,title,lim,band in [(axs[0],A,B,'参考阶跃：1 A',5,.02),(axs[1],D,E,'等效电压扰动：−2 V',40,.01)]:
    ax.plot(t*1e3,Y[:,0],c=BLUE,lw=2,label='相消方案');ax.plot(t*1e3,Z[:,0],c=ORANGE,lw=2,label='100 Hz 零点')
    target=1 if lim==5 else 0;ax.axhspan(target-band,target+band,color=GREEN,alpha=.1);ax.axhline(target,c=GRAY,ls='--',lw=.9)
    ax.set(xlim=(0,lim),xlabel='时间 (ms)',ylabel='采样电流 (A)',title=title);grid(ax);ax.legend(loc='best')
save(fig,'fig06_tracking_disturbance.png')
# 6 continuous vs sampled
t,Y,dt,di=run(kpe,kie,stop=.002,sub=50);_,Z,*_=run(kpe,kie,stop=.002)
assert np.max(abs(Y-Z))<1e-9
fig,axs=plt.subplots(1,2,figsize=(10.4,3.6),layout='constrained')
ax=axs[0];ax.plot(dt*1e6,di,c=BLUE,lw=2,label='RK4 连续对象');ax.plot(t*1e6,Z[:,0],'o',mfc='white',mec=ORANGE,ms=5,label='精确采样递推')
ax.set(xlim=(0,500),xlabel='时间 (μs)',ylabel='电流 (A)',title='连续波形与每拍采样值');ax.legend();grid(ax)
ax=axs[1];ax.plot(t*1e3,(Y[:,0]-Z[:,0])*1e15,c=GREEN,lw=1.4)
ax.set(xlabel='时间 (ms)',ylabel=r'差值 ($10^{-15}$ A)',title='独立 RK4 与精确递推的数值差');grid(ax)
save(fig,'fig05_continuous_discrete.png')
# 7 saturation
t,A,*_=run(1,200,kaw=0,umax=1,rb=8,ra=2,tr=.04,stop=.12);_,B,*_=run(1,200,kaw=500,umax=1,rb=8,ra=2,tr=.04,stop=.12)
fig,axs=plt.subplots(2,2,figsize=(10.7,6.6),layout='constrained')
for ax,j,title,yl in [(axs[0,0],0,'电流：参考在 40 ms 从 8 A 降到 2 A','电流 (A)'),(axs[0,1],3,'积分状态：限幅期间的积累','积分状态 (V)'),(axs[1,0],1,'限幅后的控制指令','指令 (V)')]:
    ax.plot(t*1e3,A[:,j],c=BLUE,lw=1.8,label='仅限幅');ax.plot(t*1e3,B[:,j],c=ORANGE,lw=1.8,label='反算抗饱和');ax.axvline(40,c=GRAY,ls='--',lw=.9);ax.set(xlabel='时间 (ms)',ylabel=yl,title=title);grid(ax);ax.legend()
axs[0,0].step(t*1e3,B[:,4],where='post',c=GRAY,ls='--',alpha=.75)
ax=axs[1,1];ax.step(t*1e3,B[:,1],where='post',c=ORANGE,lw=2,label='限幅后指令');ax.step(t*1e3,B[:,2],where='post',c=PURPLE,lw=1.7,ls='--',label='实际生效指令');ax.set(xlim=(39.85,40.2),xlabel='时间 (ms)',ylabel='指令 (V)',title='反算：当拍退出正限幅，下一拍生效');ax.legend(loc='lower left');grid(ax)
save(fig,'fig07_antiwindup.png')
print('Generated',len(list(OUT.glob('*.png'))),'figures')
