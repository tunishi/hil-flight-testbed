#include "takeoff.h"

#include <math.h>

#define PI_F 3.14159265f
#define LN10 2.302585f
#define THR_START 0.001f

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static float wrap_pi(float a)
{
    while (a > PI_F)
        a -= 2.0f * PI_F;
    while (a < -PI_F)
        a += 2.0f * PI_F;
    return a;
}

void takeoff_init(takeoff_state *s)
{
    s->phase = TO_OFF;
    s->yaw0 = 0.0f;
    s->alt0 = 0.0f;
    s->thr = 0.0f;
}

void takeoff_start(takeoff_state *s, const ap_estimate *est)
{
    s->phase = TO_SPOOL;
    s->yaw0 = est->yaw;
    s->alt0 = est->alt;
    s->thr = THR_START;
}

void takeoff_step(takeoff_state *s, cascade_state *ctl, const ap_config *c,
                  const ap_estimate *est, const float rates[3], float dt, ap_output *out)
{
    if (s->phase == TO_ABORT || s->phase == TO_OFF) {
        out->aileron = out->elevator = out->rudder = out->throttle = 0.0f;
        out->roll_cmd = out->pitch_cmd = 0.0f;
        return;
    }

    float herr = wrap_pi(s->yaw0 - est->yaw);
    float h = est->alt - s->alt0;

    /* --- faz geçişleri --- */
    if (s->phase == TO_SPOOL) {
        /* thr' = ln10 · thr: saniyede ~10 kat */
        s->thr += LN10 * s->thr * dt;
        if (s->thr >= c->to_thr) {
            s->thr = c->to_thr;
            s->phase = TO_ROLL;
        }
    }
    if (s->phase == TO_ROLL && est->airspeed >= c->to_vr)
        s->phase = TO_ROTATE;
    if ((s->phase == TO_ROLL || s->phase == TO_ROTATE) && h > c->to_lift_h)
        s->phase = TO_CLIMB;
    int on_ground = s->phase == TO_SPOOL || s->phase == TO_ROLL || s->phase == TO_ROTATE;
    if (on_ground && fabsf(herr) > c->to_abort_hdg) {
        s->phase = TO_ABORT;
        out->aileron = out->elevator = out->rudder = out->throttle = 0.0f;
        out->roll_cmd = out->pitch_cmd = 0.0f;
        return;
    }
    if (s->phase == TO_CLIMB && h > c->to_climb_h && est->airspeed >= c->v_min)
        s->phase = TO_DONE;

    /* --- tutum komutları: kaskadın orta + iç halkası uygular --- */
    if (on_ground) {
        /* Yerde yatış ve pitch'i tekerlekler belirler; integraller birikmesin
         * (yoksa ayrılma anında birikmiş aileron/elevator boşalır). */
        ctl->p.integ = 0.0f;
        ctl->q.integ = 0.0f;
        ctl->roll_cmd = 0.0f;
        ctl->pitch_cmd = s->phase == TO_ROTATE ? c->to_pitch : est->pitch;
    } else {
        ctl->roll_cmd = clampf(c->hdg_kp * herr, -c->roll_max, c->roll_max);
        ctl->pitch_cmd = c->to_pitch;
    }
    cascade_attitude(ctl, c, est, rates, dt, out);

    /* Rudder yönü tutar: yerde kuyruk tekerleği ve dikey kuyruk, havada motor
     * torkunun burnu çevirmesine karşı. + rudder burnu sağa çevirir. */
    out->rudder = clampf(c->to_rud_kp * herr - c->to_rud_kd * rates[2], -1.0f, 1.0f);
    out->throttle = s->phase == TO_SPOOL ? s->thr : c->to_thr;
}
