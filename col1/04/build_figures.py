from pathlib import Path
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import FancyBboxPatch, Circle, Polygon
ROOT=Path(__file__).resolve().parent
OUT=ROOT/'images'; OUT.mkdir(exist_ok=True)
BLUE,ORANGE,GREEN,PURPLE,GRAY='#2166AC','#C65329','#25836D','#8055A5','#667085'
colors=[ORANGE,BLUE,GREEN]; names=['仅输出限幅','条件积分','反算抗饱和']; styles=['-','--','-.']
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
def grid(ax): ax.grid(alpha=.8)
def block(ax,x,y,w,h,l1,l2,c=BLUE):
    ax.add_patch(FancyBboxPatch((x,y),w,h,boxstyle='round,pad=.04,rounding_size=.08',facecolor=c+'12',edgecolor=c,lw=1.4))
    ax.text(x+w/2,y+.70*h,l1,ha='center',va='center',color=c,fontsize=12)
    ax.text(x+w/2,y+.30*h,l2,ha='center',va='center',fontsize=13)
def arrow(ax,a,b,c=GRAY):
    ax.annotate('',b,a,arrowprops=dict(arrowstyle='->',color=c,lw=1.5,shrinkA=0,shrinkB=0))
def line(ax,coords,c=GRAY):
    ax.plot(*zip(*coords),color=c,lw=1.45)
def series(ax,t,y,**kwargs):
    for m,(name,c,ls) in enumerate(zip(names,colors,styles)):
        ax.plot(t,y[:,m],color=c,lw=1.65,ls=ls,label=name,**kwargs)

# 1. PI structure
fig,ax=plt.subplots(figsize=(10.8,4.6),layout='constrained')
ax.set(xlim=(0,11),ylim=(0,4.55));ax.axis('off')
ax.add_patch(Circle((1.35,2.35),.29,edgecolor=GRAY,facecolor='white',lw=1.4))
ax.text(1.35,2.35,'Σ',ha='center',va='center',fontsize=15)
arrow(ax,(.2,2.35),(1.04,2.35));ax.text(.55,2.62,r'$i^*$ / A',ha='center',fontsize=12)
arrow(ax,(1.35,.65),(1.35,2.04));ax.text(1.55,1.12,r'$i$ / A',fontsize=12)
ax.text(.91,2.53,'+',color=GRAY);ax.text(1.57,1.91,'−',color=GRAY)
line(ax,[(1.64,2.35),(2.6,2.35)]);ax.scatter(2.6,2.35,s=16,color=GRAY)
ax.text(2.11,2.58,r'$e(t)$ / A',ha='center',fontsize=12)
line(ax,[(2.6,2.35),(2.6,3.48)]);arrow(ax,(2.6,3.48),(3.15,3.48))
line(ax,[(2.6,2.35),(2.6,1.21)]);arrow(ax,(2.6,1.21),(3.15,1.21))
block(ax,3.2,2.96,2.5,1.05,'比例支路',r'$K_p e(t)$',BLUE)
block(ax,3.2,.68,2.5,1.05,'积分支路',r'$\dot{x}=K_ie$',GREEN)
ax.text(6.25,3.74,'比例输出 / V',color=BLUE,ha='center',fontsize=11)
ax.text(6.13,1.46,r'$x(t)$ / V',ha='center',color=GREEN,fontsize=12)
line(ax,[(5.73,3.48),(8.08,3.48)]);arrow(ax,(8.08,3.48),(8.08,2.66))
line(ax,[(5.73,1.21),(8.08,1.21)]);arrow(ax,(8.08,1.21),(8.08,2.04))
ax.add_patch(Circle((8.08,2.35),.29,edgecolor=GRAY,facecolor='white',lw=1.4))
ax.text(8.08,2.35,'Σ',ha='center',va='center',fontsize=15)
arrow(ax,(8.39,2.35),(10.6,2.35));ax.text(9.42,2.62,r'$u(t)$ / V',ha='center',fontsize=13)
ax.text(9.42,1.88,'控制电压指令',ha='center',fontsize=11)
ax.text(4.45,.23,'积分状态保存过去的误差信息',ha='center',color=GREEN,fontsize=11)
fig.suptitle('并联 PI：当前比例输出 + 积分状态',fontsize=16)
save(fig,'fig01_pi_structure.png')

# 2. Integration methods based on same short error sequence
Ts=50e-6; Kp=1.; Ki=200.; gi=Ki*Ts
e=np.array([1.,1.,.5,-.5,0.]); k=np.arange(len(e)); ep=np.r_[0,e[:-1]]
x=np.cumsum(np.column_stack([gi*ep,gi*e,gi*(e+ep)/2]),axis=0)
fig,axs=plt.subplots(1,2,figsize=(10.4,4.3),layout='constrained')
ax=axs[0];ax.axhline(0,color=GRAY,lw=.8)
ax.vlines(k,0,e,color=BLUE,lw=1.6);ax.scatter(k,e,s=50,color=BLUE,zorder=3)
ax.set(xlim=(-.35,4.35),ylim=(-.7,1.25),xticks=k,xlabel='采样编号 k',ylabel='误差 / A',title='输入误差序列（零历史误差）');grid(ax)
ax=axs[1]
for j,(nm,c,ls,mk) in enumerate(zip(['前向欧拉','后向欧拉','Tustin'],[GRAY,BLUE,GREEN],['--','-',':'],['s','o','^'])):
    ax.plot(k,x[:,j],color=c,marker=mk,ls=ls,lw=1.6,markersize=6,label=nm)
ax.set(xlim=(-.35,4.35),ylim=(-.002,.03),xticks=k,xlabel='采样编号 k',ylabel='积分状态 / V',title='三种积分更新结果');grid(ax)
ax.legend(loc='lower right',fontsize=10)
fig.suptitle(r'$T_s=50$ μs，$K_iT_s=0.01$ V/A，初始积分为零',fontsize=15)
save(fig,'fig02_integrator_steps.png')

# 3. Position/incremental identity over a richer error sequence
n=np.arange(501);t=n*Ts*1000
err=.55+0.8*np.sin(2*np.pi*75*n*Ts)+.35*np.sin(2*np.pi*420*n*Ts)
pos=Kp*err+np.cumsum(gi*err); inc=np.empty_like(err)
u_prev=0.;e_prev=0.
for j,v in enumerate(err):
    u_prev+=Kp*(v-e_prev)+gi*v;inc[j]=u_prev;e_prev=v
fig,axs=plt.subplots(1,2,figsize=(10.4,4.2),layout='constrained')
ax=axs[0];ax.plot(t,pos,color=BLUE,lw=2,label='位置式')
ax.plot(t,inc,'--',color=ORANGE,lw=1.35,label='增量式')
ax.set(title='相同输入：两条输出完全重合',xlabel='时间 / ms',ylabel='控制输出 / V');ax.legend();grid(ax)
ax=axs[1];ax.plot(t,(inc-pos)*1e15,color=GREEN,lw=1.5)
ax.set(title='差值：仅有双精度浮点舍入误差',xlabel='时间 / ms',ylabel=r'增量式 − 位置式 / $10^{-15}$ V');grid(ax)
fig.suptitle('固定系数、相同初始状态、不限幅：后向欧拉位置式与增量式',fontsize=15)
save(fig,'fig03_position_incremental.png')

# 4. Explicit state update paths; no implied extra delay
fig,axs=plt.subplots(3,1,figsize=(10.5,6.9),layout='constrained')
for j,ax in enumerate(axs):
    ax.set(xlim=(0,10.5),ylim=(0,1.85));ax.axis('off')
    ax.text(.08,1.65,names[j],fontsize=13,color=colors[j],weight='bold')
    block(ax,.15,.53,2.65,.83,'候选状态',r'$x_{try}=x_{old}+g_i e$',GRAY)
    if j==1:
        block(ax,3.7,.53,2.75,.83,'按候选结果选择状态',r'$u_{raw}=K_pe+x$',BLUE)
    else:
        block(ax,3.7,.53,2.75,.83,'原始输出',r'$u_{raw}=K_pe+x_{try}$',BLUE)
    block(ax,7.5,.53,2.75,.83,'输出限幅',r'$u_{sat}$',ORANGE)
    arrow(ax,(2.84,.945),(3.66,.945))
    arrow(ax,(6.49,.945),(7.46,.945))
    if j==0:
        ax.text(5.25,.16,r'直接保存 $x=x_{try}$，限幅不反馈',ha='center',color=ORANGE,fontsize=11)
    elif j==1:
        ax.text(5.25,.16,'比较候选输出与上下限：增量使饱和更严重则拒绝，否则接受',ha='center',color=BLUE,fontsize=11)
    else:
        ax.text(5.25,.16,r'保存供下一拍使用：$x=x_{try}+K_{aw}T_s(u_{sat}-u_{raw})$',ha='center',color=GREEN,fontsize=11)
        line(ax,[(9.75,.53),(9.75,.37),(2.15,.37)],GREEN);arrow(ax,(2.15,.37),(2.15,.50),GREEN)
fig.suptitle('输出限幅相同，积分状态的更新规则不同',fontsize=16)
save(fig,'fig04_antiwindup_structure.png')

# 5-6. Fixed-sample exact RL model with one extra step delay
L=.002;R=.2;a=np.exp(-R*Ts/L);b=-np.expm1(-R*Ts/L)/R; kaw=500.
N=2401; k=np.arange(N); t=k*Ts*1000; switch=800; ref=np.where(k<switch,8.,2.)
I=np.zeros((N,3));X=np.zeros_like(I);raw=np.zeros_like(I);sat=np.zeros_like(I)
for j in range(3):
    integ=0.;act=0.
    for n in range(N):
        err=ref[n]-I[n,j];di=gi*err;itry=integ+di;ur=Kp*err+itry
        if j==1 and ((ur>1 and di>0) or (ur< -1 and di<0)):
            itry=integ;ur=Kp*err+itry
        us=np.clip(ur,-1.,1.)
        integ=itry+(kaw*Ts*(us-ur) if j==2 else 0.)
        X[n,j]=integ;raw[n,j]=ur;sat[n,j]=us
        if n+1<N: I[n+1,j]=a*I[n,j]+b*act
        act=us
fig,axs=plt.subplots(2,1,figsize=(10.6,6.1),layout='constrained')
for ax in axs:
    series(ax,t,I);ax.step(t,ref,where='post',color=GRAY,ls=':',lw=1.5,label='参考电流')
    ax.axvline(40,color=GRAY,ls='--',lw=.9)
    ax.set(xlabel='时间 / ms',ylabel='电流 / A');grid(ax)
axs[0].set(xlim=(0,120),ylim=(0,8.65),title='完整过程：先不可达，后恢复为可达参考')
axs[0].legend(ncol=2,loc='upper right',fontsize=10)
axs[1].set(xlim=(39,115),ylim=(1.4,5.25),title='放大参考下降后的恢复过程')
axs[1].text(41,5.11,'参考：8 A → 2 A',color=GRAY,fontsize=10)
axs[1].axvline(90.1,color=ORANGE,ls=':',lw=1)
axs[1].text(91.3,4.75,'仅限幅：此时才退出正上限',color=ORANGE,fontsize=10)
fig.suptitle('电流闭环：相同 PI、相同限幅，只有抗饱和规则不同',fontsize=16)
save(fig,'fig05_windup_current.png')

fig,axs=plt.subplots(3,1,figsize=(10.6,7.5),sharex=True,layout='constrained')
for ax,y,ylbl,title in zip(axs,[X,raw,sat],['积分状态 / V','原始输出 / V','限幅指令 / V'],
                          ['保存的积分状态（反算含修正）','限幅前的控制指令','限幅后的控制指令（尚未经历装载延迟）']):
    series(ax,t,y)
    ax.axvline(40,color=GRAY,ls='--',lw=.9);ax.set(title=title, ylabel=ylbl);grid(ax)
axs[0].legend(ncol=3,loc='upper right',fontsize=10)
axs[0].scatter([t[switch-1]],[X[switch-1,0]],color=ORANGE,zorder=4)
axs[0].annotate('33.890 V',(t[switch-1],X[switch-1,0]),(48,34.8),color=ORANGE,
                fontsize=10,arrowprops=dict(arrowstyle='-',color=ORANGE))
axs[0].set_ylim(-4.5,39)
axs[1].scatter([40],[raw[switch,0]],color=ORANGE,zorder=4)
axs[1].annotate('30.953 V',(40,raw[switch,0]),(49,34),color=ORANGE,fontsize=10,arrowprops=dict(arrowstyle='-',color=ORANGE))
axs[1].set_ylim(-5,40)
axs[2].axhline(1,color=GRAY,ls=':',lw=1);axs[2].axhline(-1,color=GRAY,ls=':',lw=1)
axs[2].set(xlim=(0,120),ylim=(-1.25,1.25),xlabel='时间 / ms')
fig.suptitle('积分卷绕的成因：原始输出远大于实际允许的电压',fontsize=16)
save(fig,'fig06_windup_states.png')

# 7. Conditional integration flow, identical to C implementation
fig,ax=plt.subplots(figsize=(9.7,6.8),layout='constrained')
ax.set(xlim=(0,10),ylim=(0,8.1));ax.axis('off')
block(ax,3.02,6.75,3.96,.81,'读取误差与已保存状态',r'$e[k],\ x[k-1]$',GRAY)
arrow(ax,(5,6.72),(5,6.33))
block(ax,3.02,5.51,3.96,.80,'计算候选值',r'$\Delta x,\ x_{try},\ u_{try}$',BLUE)
arrow(ax,(5,5.48),(5,5.03))
diamond=Polygon([(5,5),(7.65,4.03),(5,3.06),(2.35,4.03)],closed=True,facecolor='#F8F4E8',edgecolor=ORANGE,lw=1.4)
ax.add_patch(diamond);ax.text(5,4.03,'候选输出越界，且\n积分增量使其更严重？',ha='center',va='center',fontsize=12)
line(ax,[(2.35,4.03),(1.55,4.03),(1.55,3.0)]);arrow(ax,(1.55,3.0),(1.55,2.84))
ax.text(1.95,4.24,'是',color=ORANGE,ha='center')
block(ax,.15,1.99,2.8,.8,'拒绝增量',r'$x=x[k-1]$',ORANGE)
line(ax,[(7.65,4.03),(8.45,4.03),(8.45,3.0)]);arrow(ax,(8.45,3.0),(8.45,2.84))
ax.text(8.05,4.24,'否',color=GREEN,ha='center')
block(ax,7.05,1.99,2.8,.8,'接受增量',r'$x=x_{try}$',GREEN)
line(ax,[(1.55,1.96),(1.55,1.71),(5,1.71)]);line(ax,[(8.45,1.96),(8.45,1.71),(5,1.71)])
arrow(ax,(5,1.71),(5,1.44))
block(ax,3.02,.60,3.96,.8,'保存积分并输出限幅指令',r'$u_{sat}=\mathrm{clip}(K_pe+x)$',BLUE)
ax.text(5,.16,'控制计算完成；何时装载到 PWM，仍取决于更新时序。',ha='center',fontsize=11,color=GRAY)
fig.suptitle('后向欧拉位置式 PI：条件积分的单次执行流程',fontsize=16)
save(fig,'fig07_pi_step_flow.png')

off=np.flatnonzero(sat[switch:,0]<1-1e-12)[0]*Ts*1000
assert np.allclose(x[:,1],[.01,.02,.025,.02,.02])
assert np.max(abs(pos-inc))<1e-12
assert np.allclose(I[:switch+1,0,None],I[:switch+1,:],atol=1e-13)
assert np.allclose(X[switch-1,:],[33.89048579956906,0.,-.9001346208158348],atol=1e-10)
assert np.isclose(raw[switch,0],30.953443403943204)
assert np.isclose(off,50.10)
assert np.array_equal(sat[switch,:],[1.,-1.,-1.])
print('BE integration',x[:,1]);print('unlimited max difference',max(abs(pos-inc)))
print('reference transition current',I[switch,:])
print('integrator state before transition',X[switch-1,:])
print('raw at transition',raw[switch,:],'command',sat[switch,:])
print('release from positive saturation (ms)',off)
