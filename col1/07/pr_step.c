/* Linear quasi-PR resonant branch only; NOT power-stage firmware.
 * Input e in V; output in A. Caller must handle actual actuator limits,
 * coordinated resonant-state anti-windup, current limits and protection.
 * Prewarped Tustin, fs=20 kHz, f0=50 Hz, Kr=1.5 A/V, fb=1 Hz.
 */
#include <math.h>
#include <stdio.h>
#include <assert.h>
typedef struct {
    float e1,e2,y1,y2;
    float kp,g,a1,a2;
} PR;
static float pr_step(PR *p,float e)
{
    float y = p->g*(e-p->e2) - p->a1*p->y1 - p->a2*p->y2;
    p->e2=p->e1; p->e1=e;
    p->y2=p->y1; p->y1=y;
    return p->kp*e+y;
}
#ifdef PR_SELFTEST
int main(void)
{
    PR p={0,0,0,0,0.05f,0.000471071533953f,-1.99912524707f,0.999371904621f};
    double sin_sum=0,cos_sum=0,ss=0;
    const int n=40000, start=36000;
    for(int k=0;k<n;k++) {
        double theta=2.0*3.14159265358979323846*50.0*k/20000.0;
        float e=(float)sin(theta),y=pr_step(&p,e);
        assert(isfinite(y));
        if(k>=start){sin_sum+=y*sin(theta);cos_sum+=y*cos(theta);ss+=y*y;}
    }
    double inphase=2*sin_sum/(n-start),quad=2*cos_sum/(n-start);
    printf("float32 at 50 Hz: in-phase %.8f A/V, quadrature %.8f A/V, rms %.8f A\n",inphase,quad,sqrt(ss/(n-start)));
    assert(fabs(inphase-1.55)<.01);assert(fabs(quad)<.01);
    return 0;
}
#endif
