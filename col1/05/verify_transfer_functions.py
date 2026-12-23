"""Independent transfer-function vs time-domain recurrence check (requires SciPy)."""
import numpy as np
from scipy.signal import dlsim
T=50e-6; a=np.exp(-.2*T/.002); b=-np.expm1(-.2*T/.002)/.2
z=np.exp(2j*np.pi*800*T)
for q in (a,1/(1+2*np.pi*100*T)):
    S=abs((z-1)*(z-a))/(b*abs(z-q))
    den=[1,-(1+a),a+b*S,-b*S*q]
    for r,d in ((1,0),(0,-2)):
        n=3001; y=np.zeros(n); x=act=0.
        for k in range(n-1):
            e=r-y[k];x+=(1-q)*S*e;cmd=q*S*e+x
            y[k+1]=a*y[k]+b*(act+d);act=cmd
        num=[b*S,-b*S*q] if r else [b,-b,0]
        _,y2=dlsim((num,den,T),np.ones(n)*(r if r else d))
        err=np.max(abs(y-y2[:,0]))
        assert err<1e-11
        print('q, reference, disturbance:',q,r,d,'maximum difference:',err)
print('Transfer-function cross-check passed.')
