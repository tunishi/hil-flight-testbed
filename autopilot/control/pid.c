#include "pid.h"

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

void pid_init(pid_ctrl *c, float kp, float ki, float kd, float out_min, float out_max)
{
    c->kp = kp;
    c->ki = ki;
    c->kd = kd;
    c->out_min = out_min;
    c->out_max = out_max;
    pid_reset(c);
}

void pid_reset(pid_ctrl *c)
{
    c->integ = 0.0f;
    c->prev_meas = 0.0f;
    c->has_prev = 0;
}

float pid_step(pid_ctrl *c, float ref, float meas, float dt, float ff)
{
    float err = ref - meas;
    float d = 0.0f;
    if (c->has_prev && dt > 0.0f)
        d = -(meas - c->prev_meas) / dt;
    c->prev_meas = meas;
    c->has_prev = 1;

    float u_noi = c->kp * err + c->kd * d + ff;
    float integ_new = c->integ + c->ki * err * dt;
    float u = u_noi + integ_new;
    /* Doymuşken ve hata doymayı artıracak yöndeyse integrali dondur. */
    if ((u > c->out_max && err > 0.0f) || (u < c->out_min && err < 0.0f))
        integ_new = c->integ;
    c->integ = integ_new;
    return clampf(u_noi + c->integ, c->out_min, c->out_max);
}
