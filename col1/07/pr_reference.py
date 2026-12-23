"""Reproducible averaged LC inverter, exact ZOH, explicit PWM load delay."""
import numpy as np
from scipy.linalg import expm
from scipy.optimize import brentq
Ts=50e-6; fs=1/Ts; L=2e-3; R=.2; C=20e-6
F0=50.; W0=2*np.pi*F0; VPK=np.sqrt(2)*230; VDC=400.
KPI=10.; KP=.05; KI=KP*2*np.pi*20; KR=1.5; WC=2*np.pi
Rnom=230**2/4000
def zoh(rload,l=L,c=C):
    g=0 if np.isinf(rload) else 1/rload
    A=np.array([[-R/l,-1/l],[1/c,-g/c]])
    B=np.array([[1/l],[0.]])
    M=expm(np.block([[A,B],[np.zeros((1,3))]])*Ts)
    return M[:2,:2],M[:2,2:]
def model(rload=Rnom,d=1,ff=1,l=L,c=C,ki=KPI):
    """Input is voltage regulator current correction; output is sampled v."""
    Ad,Bd=zoh(rload,l,c);g=0 if np.isinf(rload) else 1/rload
    F=np.array([[-ki,1+ki*ff*g]])
    if d==0:return Ad+Bd@F,Bd*ki,np.array([[0.,1.]])
    A=np.zeros((2+d,2+d));A[:2,:2]=Ad;A[:2,2:3]=Bd
    if d>1:A[2:-1,3:]=np.eye(d-1)
    A[-1,:2]=F
    B=np.zeros((2+d,1));B[-1,0]=ki
    H=np.zeros((1,2+d));H[0,1]=1
    return A,B,H
def resonator(kr=KR,wc=WC,f0=F0,prewarp=True,gamma=None):
    w=2*np.pi*f0; alpha=w/np.tan(w*Ts/2) if prewarp else 2/Ts
    den=np.array([alpha*alpha+2*wc*alpha+w*w,2*(w*w-alpha*alpha),alpha*alpha-2*wc*alpha+w*w])
    gamma=2*kr*wc if gamma is None else gamma
    g=gamma*alpha/den[0]
    return np.array([g,0.,-g]),den/den[0]
def coeff(kind='PR',kp=KP,kr=KR,wc=WC):
    if kind=='PI':return np.array([kp+KI*Ts,-kp]),np.array([1.,-1.])
    b,a=resonator(kr,wc if kind=='PR' else 0.,gamma=2*kr*wc)
    return b+kp*a,a
def closed(A,B,H,b,a):
    # Transposed direct form II: y=b0*e+s0; s'=J*s+b_tail*e-a_tail*y.
    n=len(a)-1; J=np.eye(n,k=1); U=np.eye(n)[0:1,:];Q=b[1:]-a[1:]*b[0]
    return np.block([[A-(B*b[0])@H,B@U],[-Q[:,None]@H,J-a[1:,None]@U]])
def plant(A,B,H,f):
    z=np.exp(2j*np.pi*np.asarray(f)*Ts)
    return np.array([(H@np.linalg.solve(zz*np.eye(len(A))-A,B)).item() for zz in np.atleast_1d(z)])
def cf(b,a,f):
    q=np.exp(-2j*np.pi*np.asarray(f)*Ts)
    return np.polynomial.polynomial.polyval(q,b)/np.polynomial.polynomial.polyval(q,a)
def metrics(rload=Rnom,d=1,ff=1,l=L,c=C,kind='PR',kp=KP,kr=KR,wc=WC):
    A,B,H=model(rload,d,ff,l,c); b,a=coeff(kind,kp,kr,wc)
    f=np.geomspace(.01,fs/2*.999999,6000); loop=plant(A,B,H,f)*cf(b,a,f)
    cr=np.flatnonzero(np.diff(abs(loop)>1));cross=[];pm=[]
    for k in cr:
        fc=brentq(lambda x:abs(plant(A,B,H,x)[0]*cf(b,a,x))-1,f[k],f[k+1])
        cross.append(fc); z=plant(A,B,H,fc)[0]*cf(b,a,fc)
        # use unwrapped phase near crossing (avoid misleading PM modulo 360)
        phi=np.unwrap(np.angle(loop))
        ph=np.angle(z); ph+=2*np.pi*round((phi[k]-ph)/(2*np.pi))
        pm.append(180+np.rad2deg(ph))
    loop50=plant(A,B,H,[49.,50.,51.])*cf(b,a,np.array([49.,50.,51.]))
    er=1/(1+loop50);tr=1-er
    return dict(fc=cross,pm=pm,rho=max(abs(np.linalg.eigvals(closed(A,B,H,b,a)))),err=100*abs(er),vrms=230*abs(tr[1]),phase=np.angle(tr[1],deg=True))
def simulate(kind='PR',rload=Rnom,ff=1,d=1,stop=.5,loadstep=None,freq=F0,limit=None):
    """Average model with optional bridge voltage clip (no resonant anti-windup)."""
    b,a=coeff(kind); n=len(a)-1;state=np.zeros(n);J=np.eye(n,k=1)
    t=np.arange(round(stop/Ts)+1)*Ts; Y=np.zeros((len(t),7));x=np.zeros(2);queue=np.zeros(d)
    # exact ZOH for each load; load change placed on a sample boundary
    loads=[rload] if loadstep is None else [rload,loadstep[1]]
    matrices=[zoh(rr) for rr in loads]
    for k,tk in enumerate(t):
        j=int(loadstep is not None and k>=round(loadstep[0]/Ts))
        rr=loads[j];Ad,Bd=matrices[j]; g=0 if np.isinf(rr) else 1/rr
        ref=VPK*min(tk/.1,1)*np.sin(2*np.pi*freq*tk);e=ref-x[1]
        cor=b[0]*e+state[0];state=J@state+b[1:]*e-a[1:]*cor
        iref=cor+ff*g*x[1];u=x[1]+KPI*(iref-x[0])
        sat=u if limit is None else np.clip(u,-limit,limit)
        if d:act=queue[0];queue=np.r_[queue[1:],sat]
        else:act=sat
        Y[k]=ref,x[1],x[0],u,iref,sat,act
        x=Ad@x+Bd[:,0]*act
    return t,Y
def out_impedance(kind='PR',rload=np.inf,ff=1,freqs=(50.,150.,250.,350.),kr=KR,wc=WC):
    g=0. if np.isinf(rload) else 1./rload
    Ac=np.array([[-R/L,-1/L],[1/C,-g/C]]);Bcu=np.array([[1/L],[0.]]);Bcd=np.array([[0.],[-1/C]])
    M=expm(np.block([[Ac,Bcu,Bcd],[np.zeros((2,4))]])*Ts)
    Ad=M[:2,:2];Bdu=M[:2,2:3];Bdd=M[:2,3:4]
    b,a=coeff(kind,KP,kr,wc);out=[]
    for f in np.atleast_1d(freqs):
        z=np.exp(2j*np.pi*f*Ts);cz=cf(b,a,f)
        S=np.block([[z*np.eye(2)-Ad,-Bdu],[np.array([[KPI,-(1+KPI*ff*g-KPI*cz),z]])]])
        sol=np.linalg.solve(S,np.vstack([Bdd,[[KPI*ff]]]))
        out.append(abs(sol[1,0]))
    return np.array(out)
def discrete_ideal_poles():
    q=1j*W0*Ts
    return np.array([1+q,1/(1-q),(1+q/2)/(1-q/2),np.exp(q)])
def damping(ka,d=1):
    # isolated LC, unloaded: u = -ka*i_C; i_C=i_L; no voltage ff.
    Ad,Bd=zoh(np.inf); F=np.array([[-ka,0.]])
    if d==0:return np.linalg.eigvals(Ad+Bd@F)
    A=np.zeros((2+d,2+d));A[:2,:2]=Ad;A[:2,2:3]=Bd
    if d>1:A[2:-1,3:]=np.eye(d-1)
    A[-1,:2]=F
    return np.linalg.eigvals(A)
def lc_decay(ka,n=301,d=1):
    Ad,Bd=zoh(np.inf);x=np.array([0.,100.]);queue=np.zeros(d); y=[]
    for k in range(n):
        y.append(x.copy());cmd=-ka*x[0]
        if d:act=queue[0];queue=np.r_[queue[1:],cmd]
        else:act=cmd
        x=Ad@x+Bd[:,0]*act
    return np.array(y)
if __name__=='__main__':
    np.set_printoptions(precision=10)
    print('L,C fLC =',1/(2*np.pi*np.sqrt(L*C)),'Rload nominal',Rnom,'voltage PI',KP,KI,'PR',KP,KR,WC)
    br,a=resonator(); print('PR resonance b,a',br,a)
    print('resonator pole',np.roots(a),'radius',max(abs(np.roots(a))))
    A,B,H=model();
    print('effective plant at 50,200 Hz',plant(A,B,H,[50,200]),'inner radius',max(abs(np.linalg.eigvals(A))))
    for kind in ['PI','PR','ideal']:
        m=metrics(kind=kind);t,y=simulate(kind);sel=(t>=.4)&(t<.5)
        rms=lambda x:np.sqrt(np.mean(x*x))
        e=rms(y[sel,0]-y[sel,1])/230*100
        print(kind,m,'time-domain err %',e,'rms V',rms(y[sel,1]),'max u/i_ref',np.max(abs(y[:,3])),np.max(abs(y[:,4])))
        assert m['rho']<1 and (kind=='ideal' or abs(e-m['err'][1])<1e-5)
        if kind=='ideal':assert e<1e-6
        assert np.max(abs(y[:,3]))<VDC
    for rr in [np.inf,26.45,13.225,10.58]:
        m=metrics(rr);print('load',rr,m);assert m['rho']<1 and len(m['fc'])==1
    print('FF off Kr=1.5 4kW',metrics(ff=0,kr=1.5))
    print('FF off Kr=8.0 4kW',metrics(ff=0,kr=8.0))
    print('FF off Kr=8.0 NoLoad',metrics(rload=np.inf,ff=0,kr=8.0))
    print('Zo unloaded PI ff=1',out_impedance('PI',np.inf,1))
    print('Zo unloaded PR ff=1',out_impedance('PR',np.inf,1))
    print('Zo unloaded PR ff=0',out_impedance('PR',np.inf,0))
    print('Zo 4kW incr PR ff=0',out_impedance('PR',Rnom,0))
    for wc in [2*np.pi*.5,WC,2*WC]:
        print('wc Hz',wc/(2*np.pi),metrics(wc=wc))
    for d in range(9):
        a1,b1,h1=model(d=d);m=max(abs(np.linalg.eigvals(closed(a1,b1,h1,*coeff()))))
        print('delay',d,'inner',max(abs(np.linalg.eigvals(a1))),'full',m)
    for typ,z in zip(['FE','BE','Tustin','Prewarp'],discrete_ideal_poles()):
        print(typ,'radius',abs(z),'f Hz',np.angle(z)/Ts/(2*np.pi),'envelope 0.2s',abs(z)**4000)
    for n in [None,4]:
        ar=a if n is None else np.round(a,n)
        print('coefficient round',n,'pole f',abs(np.angle(np.roots(ar)[0]))/Ts/(2*np.pi),'50Hz G',abs(cf(br,ar,50)))
    for ka in [0,3,6,10,20]:
        print('damping',ka,'radius',max(abs(damping(ka))),'poles',damping(ka))
    for tstep in [.4,.405]:
        t,y=simulate(rload=26.45,loadstep=(tstep,13.225))
        _,ys=simulate(rload=26.45,loadstep=(tstep,13.225),limit=400.)
        print('load step',tstep,'raw linear demand',max(abs(y[:,3])),
              'clipped case raw demand',max(abs(ys[:,3])),
              'clipped samples',sum(abs(ys[:,3])>400),
              'maximum output delta vs linear',max(abs(ys[:,1]-y[:,1])))
    # all combinations: L/C +/-20%, 4 loads, delays 0,1,2
    records=[]
    for l in [L*.8,L,L*1.2]:
      for c in [C*.8,C,C*1.2]:
       for rr in [np.inf,26.45,13.225,10.58]:
        for d in [0,1,2]:
         A,B,H=model(rr,d,1,l,c);p=np.linalg.eigvals(closed(A,B,H,*coeff()))
         records.append((max(abs(p)),l,c,rr,d))
    print('robustness combinations',len(records),'worst',max(records))
    assert max(records)[0]<1
    print('ALL reference checks passed.')
