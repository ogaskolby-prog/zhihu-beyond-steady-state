from pathlib import Path
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle
from matplotlib.lines import Line2D

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'images'
OUT.mkdir(exist_ok=True)
BLUE,ORANGE,GREEN,PURPLE,GRAY='#2166AC','#C65329','#25836D','#8055A5','#667085'
font_path=os.environ.get('CJK_FONT','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if Path(font_path).exists():
    font_manager.fontManager.addfont(font_path)
    font=font_manager.FontProperties(fname=font_path).get_name()
else:
    font='sans-serif'
plt.rcParams.update({'font.family':font,'font.size':12,'axes.titlesize':14,'axes.labelsize':12,
    'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#8490A0','axes.labelcolor':'#233045',
    'xtick.color':'#465469','ytick.color':'#465469','text.color':'#233045','grid.color':'#DDE3EA',
    'grid.linewidth':.7,'axes.axisbelow':True,'legend.frameon':False,'savefig.facecolor':'white',
    'axes.unicode_minus':False,'mathtext.fontset':'stix'})
def save(fig,name):
    fig.savefig(OUT/name,dpi=250,bbox_inches='tight',pad_inches=.20)
    plt.close(fig)
def arrow(ax,x0,x1,y,color,label,offset=.12):
    ax.annotate('',(x1,y),(x0,y),arrowprops=dict(arrowstyle='<->',color=color,lw=1.5,shrinkA=0,shrinkB=0))
    ax.text((x0+x1)/2,y+offset,label,color=color,ha='center',va='bottom',fontsize=11)
def band(ax,x0,x1,y,height,color,label=None,alpha=.18):
    ax.add_patch(Rectangle((x0,y),x1-x0,height,facecolor=color,edgecolor=color,lw=1.1,alpha=alpha))
    if label: ax.text((x0+x1)/2,y+height/2,label,ha='center',va='center',fontsize=11,color=color)

# Fig 1: synchronous edge sampling; write shadow, activate only next update.
fig,ax=plt.subplots(figsize=(11.1,5.5),layout='constrained')
ax.set(xlim=(-9,151),ylim=(-.15,5.0),xticks=[0,8,25,50,75,100,125,150],yticks=[],xlabel='时间 / μs')
ax.spines[['left','right','top']].set_visible(False)
for t in [0,50,100,150]:
    ax.axvline(t,color=GRAY,lw=1,ls='--',alpha=.6)
# Triangular carrier normalized; period from valley to valley.
ax.plot([0,25,50,75,100,125,150],[3.91,4.52,3.91,4.52,3.91,4.52,3.91],color=GRAY,lw=1.8)
ax.text(-8,4.22,'PWM\n载波',va='center',ha='right')
for t in [0,50,100]:
    ax.scatter(t,3.45,color=BLUE,s=50,zorder=4)
    ax.text(t+2,3.47,f'采样 {t//50}',color=BLUE,va='center',fontsize=11)
    ax.scatter(t,2.89,marker='v',color=ORANGE,s=55,zorder=4)
    ax.text(t+2,2.90,'装载边界',color=ORANGE,va='center',fontsize=10)
ax.text(-8,3.45,'ADC',va='center',ha='right')
ax.text(-8,2.89,'活动装载',va='center',ha='right')
ax.text(-8,2.27,'ADC + DSP',va='center',ha='right')
for t in [0,50,100]:
    band(ax,t,t+2,2.04,.40,BLUE,alpha=.32)
    band(ax,t+2,t+8,2.04,.40,GREEN,alpha=.28)
    ax.scatter(t+8,2.24,marker='D',color=GREEN,s=30,zorder=5)
    ax.text(t+9.5,2.27,'写入影子',color=GREEN,va='center',fontsize=10)
ax.text(-8,1.40,'已生效\n指令',va='center',ha='right')
for t,txt,c in [(0,r'$u[-1]$',GRAY),(50,r'$u[0]$',BLUE),(100,r'$u[1]$',GREEN)]:
    band(ax,t,t+50,1.20,.48,c,txt,alpha=.17)
arrow(ax,0,50,.86,BLUE,'采样至装载 = 50 μs')
arrow(ax,0,75,.25,ORANGE,'含保持相位等效 = 75 μs')
ax.scatter(75,.98,s=35,color=ORANGE,marker='o',zorder=5)
ax.text(77,.98,'保持区间中心',color=ORANGE,va='center',fontsize=10)
ax.legend(handles=[Line2D([0],[0],color=BLUE,lw=6,alpha=.32,label='采样与转换 2 μs'),Line2D([0],[0],color=GREEN,lw=6,alpha=.28,label='计算并写入 6 μs')],loc='upper center',bbox_to_anchor=(.5,1.09),ncol=2,fontsize=11)
fig.suptitle(r'边界采样、下一边界装载：$T_s=T_{sw}=50$ μs',fontsize=16)
save(fig,'fig01_adc_dsp_pwm.png')

# Fig 2: discrete sequences and continuous hold.
k=np.arange(5); u=np.array([2,3,1,2.5,1.5]); delayed=np.r_[0,u[:-1]]
fig,axs=plt.subplots(3,1,figsize=(9.8,6.7),sharex=True,layout='constrained')
for ax in axs:
    ax.set(xlim=(-3,250),ylim=(-.2,3.45),ylabel='指令值')
    ax.set_xticks(np.arange(0,251,50)); ax.grid(alpha=.7)
for ax,vals,c,title in [(axs[0],u,BLUE,'原始离散序列：本拍计算的指令'),
                       (axs[1],delayed,ORANGE,'Unit Delay：上一拍的指令')]:
    ax.vlines(k*50,0,vals,color=c,lw=1.4)
    ax.scatter(k*50,vals,color=c,s=36,zorder=4)
    ax.set_title(title,loc='left')
    for j,v in enumerate(vals): ax.text(j*50+3,v+.11,f'{v:g}',fontsize=10,color=c)
ax=axs[2]
ax.stairs(u,np.arange(6)*50,color=GREEN,lw=2.0,baseline=None)
ax.scatter(k*50,u,color=GREEN,s=28,zorder=3)
ax.set_title('ZOH：从本拍起保持原始指令（不另延一拍）',loc='left')
ax.set_xlabel('时间 / μs')
fig.suptitle('单位延迟移动采样序列；零阶保持构造连续时间信号',fontsize=16)
save(fig,'fig02_unitdelay_zoh.png')

# Fig 3: rectangular normalized hold impulse and baseband response.
fig,axs=plt.subplots(1,3,figsize=(12.1,4.0),layout='constrained')
ax=axs[0]
ax.plot([-.2,0,0,1,1,1.23],[0,0,1,1,0,0],color=BLUE,lw=2)
ax.fill_between([0,1],[1,1],color=BLUE,alpha=.14)
ax.axvline(.5,color=ORANGE,lw=1.5,ls='--')
ax.text(.5,.55,'面积中心',ha='center',color=ORANGE,fontsize=11,bbox=dict(facecolor='white',edgecolor='none',pad=2))
ax.set(xlim=(-.2,1.23),ylim=(-.05,1.22),title='归一化矩形保持脉冲',xlabel=r'时间 $t/T_s$',ylabel=r'$T_s h(t)$',xticks=[0,.5,1],yticks=[0,1])
ax.grid(alpha=.7)
x=np.linspace(0,.5,501)
ax=axs[1]; ax.plot(x,np.sinc(x),color=BLUE,lw=2,label='ZOH')
ax.axhline(1,color=GRAY,ls='--',lw=1,label='纯延迟')
ax.scatter(.1,np.sinc(.1),color=ORANGE,zorder=4)
ax.annotate('0.9836',(.1,np.sinc(.1)),(.17,.952),color=ORANGE,fontsize=11,arrowprops=dict(arrowstyle='-',color=ORANGE))
ax.set(xlim=(0,.5),ylim=(.6,1.03),title='保持环节幅值',xlabel=r'$f/f_s$',ylabel='归一化幅值')
ax.legend(loc='lower left',fontsize=10); ax.grid(alpha=.7)
ax=axs[2]; ax.plot(x,-180*x,color=BLUE,lw=2,label='ZOH 与半拍纯延迟')
ax.scatter(.1,-18,color=ORANGE,zorder=3)
ax.annotate('−18°',(.1,-18),(.19,-9),color=ORANGE,fontsize=11,arrowprops=dict(arrowstyle='-',color=ORANGE))
ax.set(xlim=(0,.5),ylim=(-95,4),title='保持环节相位',xlabel=r'$f/f_s$',ylabel='相位 / °')
ax.legend(loc='lower left',fontsize=9); ax.grid(alpha=.7)
fig.suptitle('半拍是保持环节的相位等效，而不是额外的硬件等待',fontsize=16)
save(fig,'fig03_hold_frequency.png')

# Fig 4: three timing scenarios, same update windows.
fig,axs=plt.subplots(3,1,figsize=(10.8,6.1),sharex=True,layout='constrained')
cases=[(0,8,50,'边界采样',BLUE),(25,33,50,'中点采样',GREEN),(0,55,100,'错过一次装载窗口',ORANGE)]
for ax,(sample,write,load,title,c) in zip(axs,cases):
    ax.set(xlim=(-7,155),ylim=(-.3,1.51),yticks=[],xticks=np.arange(0,151,25))
    ax.spines[['left','top','right']].set_visible(False)
    for t in [0,50,100,150]: ax.axvline(t,color=GRAY,ls='--',lw=.9,alpha=.65)
    band(ax,sample,write,.64,.22,BLUE,alpha=.23)
    ax.scatter(sample,.75,color=BLUE,s=35,zorder=4)
    ax.scatter(write,.75,color=GREEN,marker='D',s=36,zorder=4)
    ax.scatter(load,.75,color=ORANGE,marker='v',s=55,zorder=4)
    band(ax,load,load+50,.64,.22,c,alpha=.18)
    ax.scatter(load+25,.75,color=c,marker='o',s=40,zorder=5)
    ax.text(sample,1.05,f'采样 {sample}',ha='left',va='bottom',fontsize=10,color=BLUE)
    ax.text(write+1,.93,f'写入 {write}',ha='left',fontsize=10,color=GREEN)
    ax.text(load,.47,f'装载 {load}',ha='center',va='center',fontsize=10,color=ORANGE)
    ax.text(load+25,1.08,f'中心 {load+25}',ha='center',fontsize=10,color=c)
    arrow(ax,sample,load+25,-.04,c,f'采样至等效中心：{load+25-sample} μs',offset=.10)
    ax.set_title(title,loc='left',fontsize=13)
axs[-1].set_xlabel('共同时间轴 / μs（虚线为装载事件）')
fig.suptitle('相同 PWM 周期，不同采样相位与装载结果',fontsize=16)
save(fig,'fig04_timing_cases.png')

# Fig 5: phase budget as an integrator + pure delay approximation.
x=np.linspace(0,.25,501)
fig,axs=plt.subplots(1,2,figsize=(11.1,4.5),layout='constrained')
for d,c in [(0.5,GRAY),(1,BLUE),(1.5,ORANGE),(2.5,PURPLE)]:
    loss=360*d*x
    axs[0].plot(x,loss,color=c,lw=2,label=f'{d:g} 拍')
    axs[1].plot(x,90-loss,color=c,lw=2,label=f'{d:g} 拍')
axs[0].scatter(.1,54,color=ORANGE,zorder=4)
axs[0].annotate(r'$f_s/10$: 54°',(.1,54),(.125,33),color=ORANGE,fontsize=11,arrowprops=dict(arrowstyle='-',color=ORANGE))
axs[0].set(xlim=(0,.25),ylim=(0,235),xlabel=r'$f/f_s$',ylabel='相位滞后量 / °',title='纯延迟造成的相位损失')
axs[0].legend(loc='upper left',fontsize=10)
axs[1].axhline(60,color=GRAY,ls='--',lw=1.1)
axs[1].axhline(0,color=GRAY,lw=.8)
axs[1].scatter([.1,1/18],[36,60],color=ORANGE,zorder=4)
axs[1].annotate('36°',(.1,36),(.128,24),color=ORANGE,fontsize=11,arrowprops=dict(arrowstyle='-',color=ORANGE))
axs[1].annotate(r'$f_s/18$: 60°',(1/18,60),(.107,87),color=ORANGE,fontsize=11,bbox=dict(facecolor='white',edgecolor='none',pad=1),arrowprops=dict(arrowstyle='-',color=ORANGE))
axs[1].set(xlim=(0,.25),ylim=(-140,100),xlabel=r'$f_c/f_s$',ylabel='近似相位裕度 / °',title='积分型对象 + 纯延迟（近似）')
axs[1].legend(loc='lower left',fontsize=10)
for ax in axs: ax.grid(alpha=.8)
fig.suptitle('相同控制周期，延迟越长，交越频率附近的相位裕度越小',fontsize=16)
save(fig,'fig05_phase_budget.png')

# Fig 6: explicit distinction of delay and plant in Z domain.
fig,ax=plt.subplots(figsize=(10.6,3.55),layout='constrained')
ax.set(xlim=(0,10.6),ylim=(0,3.4)); ax.axis('off')
def block(x,y,w,h,head,math,sub,c):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.07,rounding_size=.09',
                               edgecolor=c,facecolor=c+'13',lw=1.5))
    ax.text(x+w/2,y+h*.80,head,ha='center',va='center',fontsize=12,color=c)
    ax.text(x+w/2,y+h*.48,math,ha='center',va='center',fontsize=18)
    ax.text(x+w/2,y+h*.17,sub,ha='center',va='center',fontsize=10)
def arr(x0,x1,y):
    ax.annotate('',(x1,y),(x0,y),arrowprops=dict(arrowstyle='->',color=GRAY,lw=1.7,shrinkA=0,shrinkB=0))
block(1.5,1.28,2.65,1.35,'装载延迟',r'$z^{-1}$','上一拍指令生效',ORANGE)
block(6.0,1.28,2.8,1.35,'RL 精确离散对象',r'$\frac{b}{z-a}$','已含输入保持效应',BLUE)
arr(.25,1.42,1.96); arr(4.23,5.92,1.96); arr(8.88,10.3,1.96)
ax.text(.83,2.12,r'$u[k]$',ha='center',fontsize=12)
ax.text(5.07,2.12,r'$u_{act}[k]$',ha='center',fontsize=12)
ax.text(9.66,2.12,r'$i[k]$',ha='center',fontsize=12)
ax.text(5.3,.66,r'$i[k+1]=ai[k]+bu[k-1]$',ha='center',fontsize=16)
ax.text(5.3,.20,'不再额外串联一个“保持半拍”',ha='center',va='center',color=GRAY,fontsize=12)
fig.suptitle('同一边界采样/装载时序下：控制延迟与 ZOH 离散对象分开建模',fontsize=15)
save(fig,'fig06_discrete_model.png')

# Fig 7: exact discrete closed-loop responses and poles for identical Kp.
L=2e-3; R=.2; Ts=50e-6; fc=2500
a=np.exp(-R*Ts/L); b=-np.expm1(-R*Ts/L)/R
z_c=np.exp(1j*2*np.pi*fc*Ts)
Kp=abs(z_c-a)/b
t=np.arange(41)*Ts
i=np.zeros((len(t),3)); u=np.zeros_like(i)
poles=[]; margins=[]
for d in range(3):
    for k in range(len(t)-1):
        u[k,d]=Kp*(1-i[k,d])
        ua=u[k-d,d] if k>=d else 0
        i[k+1,d]=a*i[k,d]+b*ua
    coeff=np.zeros(d+2); coeff[:2]=[1,-a]; coeff[-1]+=b*Kp
    poles.append(np.roots(coeff))
    margins.append(180-np.rad2deg(np.angle(z_c-a))-360*fc*Ts*d)
fig,axs=plt.subplots(3,2,figsize=(10.5,9.0),gridspec_kw={'width_ratios':[1.65,1]},layout='constrained')
colors=[BLUE,GREEN,ORANGE]
for d,c in enumerate(colors):
    ax=axs[d,0]
    ax.plot(t*1000,i[:,d],'o-',color=c,lw=1.6,markersize=3)
    ax.axhline(1,color=GRAY,ls='--',lw=1)
    ax.set(xlim=(0,2),title=f'额外 {d} 拍：电流阶跃响应',xlabel='时间 / ms',ylabel='电流 / A',
           ylim=(-.1,1.15) if d==0 else (-.25,1.85) if d==1 else (-11,11))
    ax.grid(alpha=.75)
    ax=axs[d,1]
    ax.add_patch(Circle((0,0),1,facecolor='#DCEAF6',edgecolor=GRAY,ls='--',lw=1.1))
    ax.axvline(0,color=GRAY,lw=.8);ax.axhline(0,color=GRAY,lw=.8)
    ax.scatter(poles[d].real,poles[d].imag,color=c,s=52,marker='x',linewidths=2,zorder=4)
    ax.text(-1.14,-1.19,f'最大模 = {max(abs(poles[d])):.4f}',color=c,fontsize=10,
            bbox=dict(facecolor='white',edgecolor='none',pad=1))
    ax.set(xlim=(-1.28,1.28),ylim=(-1.28,1.28),aspect='equal',xticks=[-1,0,1],yticks=[-1,0,1],
           title=f'闭环极点 / PM = {margins[d]:.2f}°',xlabel='Re(z)',ylabel='Im(z)')
fig.suptitle(r'固定 RL 对象及 $K_p=30.6153$ V/A，仅改变装载延迟',fontsize=16)
save(fig,'fig07_closed_loop.png')

assert np.isclose(Kp,30.61529597413734)
assert np.allclose(margins,[67.8458057,22.8458057,-22.1541943])
assert np.allclose([max(abs(p)) for p in poles],[.2315403507,.8737689217,1.0627714023])
assert np.isclose(np.sinc(.1),.983631643083466)
print('a=',a,'b=',b,'Kp=',Kp)
print('margins=',margins,'pole radii=',[max(abs(p)) for p in poles])
print('0.1fs ZOH amplitude=',np.sinc(.1),'PM60 at',30/(360*75e-6),'Hz')
