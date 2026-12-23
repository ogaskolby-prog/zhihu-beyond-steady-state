from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Circle, Rectangle
from matplotlib.ticker import MultipleLocator
import os

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'images'
OUT.mkdir(exist_ok=True)
BLUE,ORANGE,GREEN,PURPLE,GRAY='#2166AC','#C65329','#25836D','#8055A5','#667085'
colors=[BLUE,ORANGE,GREEN,PURPLE]
names=['ZOH','前向欧拉','后向欧拉','Tustin']
styles=['-','--','-.',':']
font_path=os.environ.get('CJK_FONT','/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if Path(font_path).exists():
    font_manager.fontManager.addfont(font_path)
    font=font_manager.FontProperties(fname=font_path).get_name()
else:
    font='sans-serif'
plt.rcParams.update({'font.family':font,'font.size':12,'axes.titlesize':14,'axes.labelsize':12,
                     'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#8490A0',
                     'axes.labelcolor':'#233045','xtick.color':'#465469','ytick.color':'#465469',
                     'text.color':'#233045','grid.color':'#DDE3EA','grid.linewidth':.7,
                     'axes.axisbelow':True,'legend.frameon':False,'savefig.facecolor':'white',
                     'axes.unicode_minus':False,'mathtext.fontset':'stix'})
def save(fig,name):
    fig.savefig(OUT/name,dpi=250,bbox_inches='tight',pad_inches=.20)
    plt.close(fig)
def grid(ax):
    ax.grid(alpha=.85)
def axes(ax):
    grid(ax)
    ax.axhline(0,color=GRAY,lw=.8)
    ax.axvline(0,color=GRAY,lw=.8)
def comparison_plot(ax,x,y):
    for n,c,ls,v in zip(names,colors,styles,y.T):
        ax.plot(x,v,color=c,ls=ls,lw=1.8,label=n)

# 1: four quadrature areas for a nonlinear rate.
fig,axs=plt.subplots(1,4,figsize=(11.5,3.45),sharey=True,layout='constrained')
x=np.linspace(0,1,300); g=.65+.25*x+.80*x*x
for ax,n,c,approx in zip(axs,['真实积分','前向欧拉','后向欧拉','梯形法'],colors,
                        [g,np.full_like(x,g[0]),np.full_like(x,g[-1]),np.linspace(g[0],g[-1],len(x))]):
    ax.fill_between(x,0,approx,color=c,alpha=.17)
    ax.plot(x,g,color=GRAY,lw=1.6,label='真实变化率')
    ax.plot(x,approx,ls='--' if n!='真实积分' else '-',color=c,lw=2)
    ax.scatter([0,1],[g[0],g[-1]],s=20,color=GRAY,zorder=3)
    ax.set(xlim=(-.04,1.04),ylim=(0,1.95),title=n,xticks=[0,1],xticklabels=['0',r'$T_s$'],yticks=[])
    ax.set_xlabel('区间内相对时间')
axs[0].set_ylabel(r'变化率 $g(t)$')
fig.suptitle('在一个采样区间内，用面积表示状态变化量',fontsize=16)
save(fig,'fig01_integration.png')

# Shared system parameters and exact values.
L=2e-3; R=.2; C=20e-6; Ts=50e-6
fs=1/Ts; h=R*Ts/L
a=np.array([np.exp(-h),1-h,1/(1+h),(1-h/2)/(1+h/2)])
k=np.arange(601); t=k*Ts*1e3
i=2-a[None,:]**k[:,None]
fig,axs=plt.subplots(1,2,figsize=(10.6,4.1),layout='constrained')
comparison_plot(axs[0],t,i)
axs[0].set(title='相同恒定输入下的电感电流',xlabel='时间 / ms',ylabel='电流 / A',xlim=(0,30),ylim=(.98,2.03))
axs[0].legend(loc='lower right',fontsize=10); grid(axs[0])
comparison_plot(axs[1],t,(i-i[:,[0]])*1000)
axs[1].set(title='放大差值：相对于 ZOH 的误差',xlabel='时间 / ms',ylabel='电流误差 / mA',xlim=(0,30))
axs[1].legend(loc='upper right',fontsize=10,facecolor='white',frameon=True,framealpha=.95,edgecolor='none'); grid(axs[1])
fig.suptitle(r'RL：$L=2$ mH，$R=0.2$ Ω，$T_s=50$ μs',fontsize=15)
save(fig,'fig02_rl_response.png')

# 3: natural LC response in normalized physical coordinates.
w0=1/np.sqrt(L*C); Z0=np.sqrt(L/C); q=w0*Ts
p=np.array([np.exp(1j*q),1+1j*q,1/(1-1j*q),(1+1j*q/2)/(1-1j*q/2)])
k=np.arange(51); t=k*Ts*1e3
w=p[None,:]**k[:,None]
fig,axs=plt.subplots(2,2,figsize=(10.4,6.4),layout='constrained')
for j,(ax,n,c) in enumerate(zip(axs.flat,names,colors)):
    ax.plot(t,w[:,j].real,'o-',color=c,lw=1.5,markersize=2.7,label='电感电流')
    ax.plot(t,abs(w[:,j]),'--',color=GRAY,lw=1.0,label='状态幅值包络')
    ax.plot(t,-abs(w[:,j]),'--',color=GRAY,lw=1.0)
    ax.set(title=f'{n}：2.5 ms 时包络 {abs(w[-1,j]):.4f} A',xlabel='时间 / ms',ylabel='电流 / A',
           xlim=(0,2.5),ylim=(-5,5) if j==1 else (-1.16,1.16))
    grid(ax)
fig.suptitle(r'理想 LC 的零输入自然响应：$L=2$ mH，$C=20$ μF，$T_s=50$ μs',fontsize=15)
save(fig,'fig03_lc_response.png')

# 4: state trajectories and energy ratios.
fig,axs=plt.subplots(1,2,figsize=(10.5,4.7),layout='constrained')
ax=axs[0]; axes(ax)
for j,(name,c,ls) in enumerate(zip(names,colors,styles)):
    ax.plot(w[:,j].real,w[:,j].imag,color=c,ls=ls,lw=1.7,label=name)
    ax.scatter(w[-1,j].real,w[-1,j].imag,color=c,s=35,zorder=4)
ax.scatter(1,0,s=65,facecolors='white',edgecolors=GRAY,zorder=5)
ax.annotate('共同起点',xy=(1,0),xytext=(1.85,-1.45),fontsize=10,color=GRAY,arrowprops=dict(arrowstyle='-',color=GRAY))
ax.set(title='复状态轨迹：点标记为第 50 拍',xlabel=r'$i$ / A',ylabel=r'$v_C/Z_0$ / A',xlim=(-5,5),ylim=(-5,5))
ax.set_aspect('equal')
ax.legend(loc='upper left',fontsize=10)
ax=axs[1]; comparison_plot(ax,t,abs(w)**2)
ax.set(title='归一化储能（对数纵轴）',xlabel='时间 / ms',ylabel=r'$E[k]/E[0]$',yscale='log',xlim=(0,2.5),ylim=(.035,30))
ax.legend(loc='upper left',fontsize=10); grid(ax)
for j in [1,2]:
    ax.text(2.45,abs(w[-1,j])**2*(1.40 if j==2 else .70),f'{abs(w[-1,j])**2:.4g}',color=colors[j],fontsize=10,ha='right',va='bottom' if j==2 else 'top',bbox=dict(facecolor='white',edgecolor='none',pad=1))
fig.suptitle('离散算法对无阻尼谐振模式的影响',fontsize=15)
save(fig,'fig04_lc_energy.png')

# 5: images of the strict continuous LHP; FE is not stability region.
fig,axs=plt.subplots(2,2,figsize=(8.5,8.4),layout='constrained')
titles=['ZOH：开单位圆（除原点）','前向欧拉：Re(p) < 1','后向欧拉：小圆盘','Tustin：开单位圆']
theta=np.linspace(0,2*np.pi,800)
for j,ax in enumerate(axs.flat):
    ax.set(xlim=(-1.4,1.4),ylim=(-1.4,1.4),aspect='equal',title=titles[j],xlabel='Re(p)',ylabel='Im(p)',xticks=[-1,0,1],yticks=[-1,0,1])
    if j in (0,3):
        ax.add_patch(Circle((0,0),1,color='#DCEAF6',zorder=0))
    elif j==1:
        ax.add_patch(Rectangle((-1.4,-1.4),2.4,2.8,color='#DCEAF6',zorder=0))
        ax.axvline(1,color=BLUE,lw=1.2)
    else:
        ax.add_patch(Circle((.5,0),.5,color='#DCEAF6',zorder=0))
        ax.add_patch(Circle((.5,0),.5,fill=False,color=BLUE,lw=1.3,zorder=2))
    axes(ax)
    ax.plot(np.cos(theta),np.sin(theta),'--',color=GRAY,lw=1.3)
    # Same positive and negative continuous LC modes.
    ax.scatter([p[j].real,p[j].real],[p[j].imag,-p[j].imag],color=ORANGE,zorder=5,s=45,edgecolors='white',linewidths=.6)
    if j in (0,2):
        ax.scatter([0],[0],facecolors='white',edgecolors=BLUE,s=24,zorder=4)
    if j==3:
        ax.scatter([-1],[0],facecolors='white',edgecolors=BLUE,s=24,zorder=4)
    ax.text(-1.31,-1.29,fr'LC: $|p|={abs(p[j]):.6f}$',color=ORANGE,fontsize=11,
            bbox=dict(facecolor='white',edgecolor='none',pad=2,alpha=.8))
fig.suptitle('连续左半平面映射后的区域（浅蓝色）',fontsize=17)
save(fig,'fig05_mapping.png')

# 6: frequency warping and LC detail.
fig,axs=plt.subplots(1,2,figsize=(10.4,4.3),layout='constrained')
f=np.linspace(0,fs/2,501)
fd=fs/np.pi*np.arctan(np.pi*f/fs)
axs[0].plot(f/1000,f/1000,'--',color=GRAY,lw=1.5,label='理想一一对应')
axs[0].plot(f/1000,fd/1000,color=PURPLE,lw=2,label='普通 Tustin')
axs[0].set(title='范围：连续频率 0–10 kHz',xlabel='连续频率 / kHz',ylabel='映射后频率 / kHz',xlim=(0,10),ylim=(0,10))
axs[0].legend(loc='upper left',fontsize=10); grid(axs[0])
f0=w0/(2*np.pi); fd0=fs/np.pi*np.arctan(np.pi*f0/fs)
f=np.linspace(f0-14,f0+14,300)
fd=fs/np.pi*np.arctan(np.pi*f/fs)
fp=fs/np.pi*np.arctan(f/f0*np.tan(np.pi*f0/fs))
ax=axs[1]
ax.plot(f,f,'--',color=GRAY,lw=1.5,label='理想一一对应')
ax.plot(f,fd,color=PURPLE,lw=2,label='普通 Tustin')
ax.plot(f,fp,':',color=GREEN,lw=2.2,label='预畸变至 LC 谐振频率')
ax.scatter([f0,f0],[f0,fd0],c=[GREEN,PURPLE],s=32,zorder=4)
ax.annotate(f'{f0:.2f} Hz',xy=(f0,f0),xytext=(f0-12,f0+6),fontsize=10,color=GREEN,
            arrowprops=dict(arrowstyle='-',color=GREEN))
ax.annotate(f'{fd0:.2f} Hz',xy=(f0,fd0),xytext=(f0+2,f0-11),fontsize=10,color=PURPLE,
            arrowprops=dict(arrowstyle='-',color=PURPLE))
ax.set(title='放大：LC 谐振频率附近',xlabel='连续频率 / Hz',ylabel='映射后频率 / Hz',xlim=(f0-14,f0+14),ylim=(f0-22,f0+18))
ax.legend(loc='upper left',fontsize=9); grid(ax)
fig.suptitle(r'双线性变换的频率映射（$f_s=20$ kHz）',fontsize=15)
save(fig,'fig06_frequency_warp.png')

assert np.all(np.abs(a)<1)
assert np.isclose(abs(p[0]),1) and np.isclose(abs(p[3]),1)
assert abs(p[1])>1 and abs(p[2])<1
assert np.isclose(abs(w[-1,1]),4.55222236)
print('LC poles:',p,'\nLC 50-step amplitude:',abs(w[-1,:]),'\nLC 50-step energy:',abs(w[-1,:])**2)
print('RL maximum absolute error (mA):',np.max(abs(i-i[:,[0]]),axis=0)*1000)
