/*
 * Beyond steady state, Part 04
 * Independent PI algorithms. Not production firmware.
 * Inputs/configuration assumed finite, umin <= umax, state initialized.
 * ki_ts = Ki * Ts; kaw_ts = Kaw * Ts. Output is a command, not an actual
 * PWM register update. Caller owns error handling, scheduling and safety.
 *
 * Host C self-test:
 *   cc -std=c99 -O2 -Wall -Wextra -Werror -DPI_SELF_TEST pi_step.c -lm -o pi_test
 *   ./pi_test
 */
typedef struct {
    float integral;
} PIState;

static float clip(float u, float umin, float umax)
{
    if (u > umax) return umax;
    if (u < umin) return umin;
    return u;
}

/* Exact conditional integration ordering used in the article and MATLAB. */
float pi_step(PIState *s, float e,
              float kp, float ki_ts,
              float umin, float umax)
{
    float di = ki_ts * e;
    float itry = s->integral + di;
    float utry = kp * e + itry;
    if ((utry > umax && di > 0.0f) ||
        (utry < umin && di < 0.0f)) {
        itry = s->integral;
    }
    s->integral = itry;
    float u = kp * e + s->integral;
    return clip(u, umin, umax);
}

/* Output clip only, without anti-windup, for comparison. */
float pi_step_noaw(PIState *s, float e,
                   float kp, float ki_ts,
                   float umin, float umax)
{
    s->integral += ki_ts * e;
    return clip(kp * e + s->integral, umin, umax);
}

/* Correction is saved for next call; current output is not recalculated. */
float pi_step_backcalc(PIState *s, float e,
                       float kp, float ki_ts, float kaw_ts,
                       float umin, float umax)
{
    float itry = s->integral + ki_ts * e;
    float raw = kp * e + itry;
    float sat = clip(raw, umin, umax);
    s->integral = itry + kaw_ts * (sat - raw);
    return sat;
}

#ifdef PI_SELF_TEST
#include <math.h>
#include <stdio.h>
#include <assert.h>
#include <stdlib.h>

int main(void)
{
    PIState s = {0.0f};
    const float e_seq[] = {1.0f, 1.0f, 0.5f, -0.5f, 0.0f};
    const float expected[] = {1.01f, 1.02f, 0.525f, -0.480f, 0.020f};
    for (int k=0; k<5; ++k) {
        float u = pi_step(&s, e_seq[k], 1.0f, 0.01f, -100.0f, 100.0f);
        assert(fabsf(u-expected[k])<1e-6f);
    }
    s.integral=0.0f;
    assert(pi_step(&s, 8.0f, 1.0f, 0.01f, -1.0f, 1.0f)==1.0f);
    assert(s.integral==0.0f);
    assert(pi_step(&s,-8.0f, 1.0f, 0.01f, -1.0f, 1.0f)==-1.0f);
    assert(s.integral==0.0f);
    /* Existing over-limit state: allow integration in the helpful direction. */
    s.integral=3.0f;
    assert(pi_step(&s,-0.5f,1.0f,0.01f,-1.0f,1.0f)==1.0f);
    assert(fabsf(s.integral-2.995f)<1e-6f);
    s.integral=-3.0f;
    assert(pi_step(&s,0.5f,1.0f,0.01f,-1.0f,1.0f)==-1.0f);
    assert(fabsf(s.integral+2.995f)<1e-6f);

    /* RL exact ZOH recursion with one extra sample of command delay. */
    const float Ts=50e-6f, R=0.2f, L=0.002f;
    const float a=expf(-R*Ts/L), b=-expm1f(-R*Ts/L)/R;
    const float prev_expect[3]={33.8904858f,0.0f,-0.9001346f};
    const float cmd_expect[3]={1.0f,-1.0f,-1.0f};
    for (int m=0; m<3; ++m) {
        PIState st={0.0f};
        float i=0.0f, act=0.0f;
        int first_exit=-1;
        for (int k=0;k<=2400;++k) {
            float ref=k<800?8.0f:2.0f;
            if (k==800) {
                assert(fabsf(i-4.9079628f)<3e-4f);
                assert(fabsf(st.integral-prev_expect[m])<3e-3f);
            }
            float e=ref-i;
            float cmd=m==0?pi_step_noaw(&st,e,1.0f,0.01f,-1.0f,1.0f)
                :m==1?pi_step(&st,e,1.0f,0.01f,-1.0f,1.0f)
                :pi_step_backcalc(&st,e,1.0f,0.01f,0.025f,-1.0f,1.0f);
            assert(cmd>=-1.0f && cmd<=1.0f);
            if (k==800) assert(cmd==cmd_expect[m]);
            if (k>=800 && first_exit<0 && cmd<1.0f) first_exit=k-800;
            i=a*i+b*act;
            act=cmd;
        }
        assert(first_exit>=0);
        if(m==0) assert(abs(first_exit-1002)<=1);
        else assert(first_exit==0);
        printf("mode %d: release after %d samples (%.2f ms)\n",m,first_exit,first_exit*Ts*1000.0f);
    }
    puts("All C checks passed.");
    return 0;
}
#endif
