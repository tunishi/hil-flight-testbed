#include "cascade.h"

#include <math.h>

#define G0 9.80665f
#define PI_F 3.14159265f

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static float wrap_pi(float a)
{
    while (a > PI_F)
        a -= 2.0f * PI_F;
    while (a < -PI_F)
        a += 2.0f * PI_F;
    return a;
}

void cascade_init(cascade_state *s, const ap_config *c)
{
    pid_init(&s->p, c->p_kp, c->p_ki, 0.0f, -1.0f, 1.0f);
    /* Elevator işareti ters: + burun aşağı. PID'i "burun yukarı" pozitif
     * kurup çıkışı eksiyle yollarız. */
    pid_init(&s->q, c->q_kp, c->q_ki, 0.0f, -1.0f, 1.0f);
    pid_init(&s->r, c->r_kp, 0.0f, 0.0f, -1.0f, 1.0f);
    pid_init(&s->vz, c->vz_kp, c->vz_ki, 0.0f, c->pitch_min, c->pitch_max);
    pid_init(&s->spd, c->spd_kp, c->spd_ki, 0.0f, 0.0f, 1.0f);
    s->roll_cmd = s->pitch_cmd = 0.0f;
    s->throttle = c->thr_trim;
    s->p_cmd = s->q_cmd = s->r_cmd = 0.0f;
    s->tick = 0;
}

void cascade_step(cascade_state *s, const ap_config *c, const ap_targets *tg,
                  const ap_estimate *est, const float rates[3], float dt, ap_output *out)
{
    float V = est->airspeed > 10.0f ? est->airspeed : 10.0f;

    /* --- dış halka, 10 Hz --- */
    if (s->tick % 10u == 0u) {
        float dt10 = 10.0f * dt;
        float hdg_err = wrap_pi(tg->heading - est->yaw);
        s->roll_cmd = clampf(c->hdg_kp * hdg_err, -c->roll_max, c->roll_max);
        float vz_cmd = clampf(c->alt_kp * (tg->alt - est->alt), -c->vz_max, c->vz_max);
        /* Stall koruması dikey hız komutundan düşer, pitch'ten değil: pitch'e
         * eklenseydi vz integrali karşı koyup şişerdi. Sınırın dışına
         * çıkabilir — hızı kurtarmak irtifadan önce gelir. */
        if (est->airspeed < c->v_min)
            vz_cmd -= c->vmin_k * (c->v_min - est->airspeed);
        s->pitch_cmd = pid_step(&s->vz, vz_cmd, est->vz, dt10, 0.0f);
        s->throttle = pid_step(&s->spd, tg->airspeed, est->airspeed, dt10, c->thr_trim);
    }

    /* --- orta halka, 50 Hz --- */
    if (s->tick % 2u == 0u) {
        float phi = est->roll, theta = est->pitch;
        /* Koordineli dönüş: yatış açısında sabit irtifa için gereken dönüş
         * hızları. Bunlar beslenmezse iç halka dönüşe karşı direnir. */
        float psi_dot = G0 / V * tanf(clampf(phi, -1.2f, 1.2f));
        float q_turn = psi_dot * sinf(phi) * cosf(theta);
        s->r_cmd = psi_dot * cosf(phi) * cosf(theta);
        s->p_cmd = clampf(c->roll_kp * (s->roll_cmd - phi), -c->p_max, c->p_max);
        s->q_cmd = clampf(c->pitch_kp * (s->pitch_cmd - theta) + q_turn, -c->q_max, c->q_max);
    }

    /* --- iç halka, 100 Hz --- */
    out->aileron = pid_step(&s->p, s->p_cmd, rates[0], dt, 0.0f);
    out->elevator = -pid_step(&s->q, s->q_cmd, rates[1], dt, 0.0f);
    out->rudder = pid_step(&s->r, s->r_cmd, rates[2], dt, 0.0f);
    out->throttle = s->throttle;
    out->roll_cmd = s->roll_cmd;
    out->pitch_cmd = s->pitch_cmd;
    s->tick++;
}
