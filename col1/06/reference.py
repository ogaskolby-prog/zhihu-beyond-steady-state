"""Independent exact recurrence and RK4, no MATLAB dependency."""
import numpy as np
L,R,Ts=0.002,0.2,50e-6
a,b=np.exp(-R*Ts/L),-np.expm1(-R*Ts/L)/R
def gains(fc=800,fz=None):
    z0=a if fz is None else 1/(1+2*np.pi*fz*Ts)
    z=np.exp(2j*np.pi*fc*Ts)
    S=abs((z-1)*(z-a))/(b*abs(z-z0))
    return z0*S,(1-z0)*S/Ts
def run(kp,ki,d=1,kaw=0,umax=1e6,rb=0,ra=1,tr=0,vd=0,td=0,stop=.02,sub=0):
    t=np.arange(round(stop/Ts)+1)*Ts
    y=np.zeros((len(t),6)); x=0.; i=0.; prev=0.
    r=np.where(np.arange(len(t))>=round(tr/Ts),ra,rb)
    v=np.where(np.arange(len(t))>=round(td/Ts),vd,0.)
    dense_t=[]; dense_i=[]
    for k in range(len(t)):
        e=r[k]-i; xt=x+ki*Ts*e; raw=kp*e+xt; sat=np.clip(raw,-umax,umax)
        u=prev if d else sat
        y[k]=i,sat,u,x,r[k],v[k]
        if k==len(t)-1: break
        x=xt+kaw*Ts*(sat-raw);prev=sat
        if sub:
            h=Ts/sub
            def f(i):return (u+v[k]-R*i)/L
            for j in range(sub):
                dense_t.append(t[k]+j*h);dense_i.append(i)
                k1=f(i);k2=f(i+h*k1/2);k3=f(i+h*k2/2);k4=f(i+h*k3)
                i+=h*(k1+2*k2+2*k3+k4)/6
        else: i=a*i+b*(u+v[k])
    if sub:dense_t.append(t[-1]);dense_i.append(i)
    return t,y,np.array(dense_t),np.array(dense_i)
def settle(t,y,target,band,start=0):
    ids=np.flatnonzero((t>=start)&(abs(y-target)>band))
    return t[ids[-1]+1]-start if len(ids) and ids[-1]+1<len(t) else (0. if not len(ids) else np.nan)
if __name__=='__main__':
    print('a,b',a,b,'gains',gains(),gains(fz=100))
    for fz in [None,100]:
        for d in [0,1]:
            for vd in [0,-2]:
                k=gains(fz=fz); t,y,*_=run(*k,d=d,ra=1 if vd==0 else 0,vd=vd,stop=.12)
                tar=1 if vd==0 else 0
                band=.02 if vd==0 else .01 # report 5% of nominal 0.2 A disturbance scale
                print(fz,d,vd,'first4',y[:4,:3].tolist(),'min/max',y[:,0].min(),y[:,0].max(),'settle ms',settle(t,y[:,0],tar,band)*1000)
    for kaw in [0,500]:
        t,y,*_=run(1,200,kaw=kaw,umax=1,rb=8,ra=2,tr=.04,stop=.12)
        k=round(.04/Ts); ix=np.flatnonzero((np.arange(len(t))>=k)&(y[:,1]<1-1e-9))
        print('windup',kaw,'at switch',y[k],'sat exit ms',(t[ix[0]]-.04)*1e3,'peak after switch',max(y[k:,0]))
    t,y,*_=run(*gains(fz=100),stop=.02)
    tt,yy,_,_=run(*gains(fz=100),stop=.02,sub=50)
    print('RK4 max',np.max(abs(yy-y),axis=0))
    assert np.max(abs(yy-y))<1e-9
    cases = [
        dict(kp=gains()[0],ki=gains()[1],d=0),
        dict(kp=gains()[0],ki=gains()[1]),
        dict(kp=gains(fz=100)[0],ki=gains(fz=100)[1]),
        dict(kp=gains()[0],ki=gains()[1],ra=0,vd=-2),
        dict(kp=gains(fz=100)[0],ki=gains(fz=100)[1],ra=0,vd=-2),
        dict(kp=1,ki=200,kaw=0,umax=1,rb=8,ra=2,tr=.04),
        dict(kp=1,ki=200,kaw=500,umax=1,rb=8,ra=2,tr=.04),
    ]
    for j,p in enumerate(cases,1):
        t,y,*_=run(**p,stop=.12)
        _,Y,*_=run(**p,stop=.12,sub=50)
        err=np.max(abs(y-Y),axis=0)
        print(f'Case {j}: max sampled error = {max(err):.3g}')
        assert max(err)<1e-9
    print('All seven independent RK4 versus exact recurrence checks passed.')
