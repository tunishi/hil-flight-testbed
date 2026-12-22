#include "nn_cruise.h"

#include <math.h>

#include "nn_weights.h"

#define DEG 0.0174532925f
#define PI_F 3.14159265f

#define AGENT_DT 0.05f           /* ağ 20 Hz */
#define ROLL_MAX (25.0f * DEG)
#define ROLL_RATE (30.0f * DEG)  /* roll hedefinin değişim sınırı [rad/s] */
#define PITCH_MID (2.0f * DEG)
#define PITCH_HALF (10.0f * DEG)
#define THR_RATE 0.5f            /* gazın değişim sınırı [1/s] */
#define KP_R 2.0f
#define KD_R 0.3f
#define KP_T 4.0f
#define KD_T 1.0f
#define V_MID 25.0f
#define V_SCALE 5.0f
#define IE_TAU 20.0f             /* integral sızıntısı [s] */

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static float wrap_pi(float a)
{
    while (a > PI_F)
        a -= 2.0f * PI_F;
    while (a < -PI_F)
        a += 2.0f * PI_F;
    return a;
}

static void dense(const float *w, const float *b, const float *x, int n_in, int n_out, float *y, int act)
{
    for (int i = 0; i < n_out; i++) {
        float acc = b[i];
        const float *row = w + i * n_in;
        for (int j = 0; j < n_in; j++)
            acc += row[j] * x[j];
        y[i] = act ? tanhf(acc) : acc;
    }
}

void nn_policy(const float obs[15], float act[3])
{
    float h1[NN_H], h2[NN_H];
    dense(NN_W1, NN_B1, obs, NN_IN, NN_H, h1, 1);
    dense(NN_W2, NN_B2, h1, NN_H, NN_H, h2, 1);
    dense(NN_W3, NN_B3, h2, NN_H, NN_OUT, act, 0);
}

/* Hedef hataları: irtifa [m], heading [rad, ±pi], hız [m/s]. */
static void errors(const ap_targets *tg, const ap_estimate *est, float e[3])
{
    e[0] = tg->alt - est->alt;
    e[1] = wrap_pi(tg->heading - est->yaw);
    e[2] = tg->airspeed - est->airspeed;
}

/* Eğitim ortamındaki ölçekleme ve sıra. */
static void observe(const nn_cruise_state *s, const ap_targets *tg, const ap_estimate *est,
                    const float rates[3], float obs[15])
{
    float e[3];
    errors(tg, est, e);
    obs[0] = clampf(e[0] / 50.0f, -3.0f, 3.0f);
    obs[1] = clampf(e[1] / (45.0f * DEG), -3.0f, 3.0f);
    obs[2] = clampf(e[2] / V_SCALE, -3.0f, 3.0f);
    obs[3] = est->roll / (30.0f * DEG);
    obs[4] = est->pitch / (10.0f * DEG);
    obs[5] = (est->airspeed - V_MID) / V_SCALE;
    obs[6] = est->vz / 3.0f;
    obs[7] = rates[0] / 0.5f;
    obs[8] = rates[1] / 0.5f;
    obs[9] = rates[2] / 0.5f;
    obs[10] = s->prev_a[0];
    obs[11] = s->prev_a[1];
    obs[12] = s->prev_a[2];
    obs[13] = clampf(s->ie[0] / 200.0f, -3.0f, 3.0f);
    obs[14] = clampf(s->ie[1] / (100.0f * DEG), -3.0f, 3.0f);
}

void nn_cruise_start(nn_cruise_state *s, const ap_targets *tg, const ap_estimate *est,
                     const float rates[3], float thr0)
{
    s->thr = clampf(thr0, 0.0f, 1.0f);
    s->phic = est->roll;
    s->thc = est->pitch;
    s->prev_a[0] = clampf(est->roll / ROLL_MAX, -1.0f, 1.0f);
    s->prev_a[1] = clampf((est->pitch - PITCH_MID) / PITCH_HALF, -1.0f, 1.0f);
    s->prev_a[2] = clampf(2.0f * s->thr - 1.0f, -1.0f, 1.0f);
    s->ie[0] = s->ie[1] = 0.0f;
    observe(s, tg, est, rates, s->obs_prev);
    s->t_acc = AGENT_DT;   /* ilk tikte ağ adımı */
}

void nn_cruise_step(nn_cruise_state *s, const ap_targets *tg, const ap_estimate *est,
                    const float rates[3], float dt, ap_output *out)
{
    s->t_acc += dt;
    if (s->t_acc >= AGENT_DT - 1e-4f) {
        s->t_acc = 0.0f;
        /* Eğitimdeki sıra: önce son adımın hatasıyla integral güncellenir,
         * yeni gözlem ölçülür; ağ bir önceki gözlemi görür. */
        float e[3];
        errors(tg, est, e);
        s->ie[0] = s->ie[0] * (1.0f - AGENT_DT / IE_TAU) + clampf(e[0], -10.0f, 10.0f) * AGENT_DT;
        s->ie[1] = s->ie[1] * (1.0f - AGENT_DT / IE_TAU) + clampf(e[1], -10.0f * DEG, 10.0f * DEG) * AGENT_DT;
        float obs_now[15];
        observe(s, tg, est, rates, obs_now);

        float a[3];
        nn_policy(s->obs_prev, a);
        for (int i = 0; i < 3; i++)
            a[i] = clampf(a[i], -1.0f, 1.0f);
        for (int i = 0; i < 15; i++)
            s->obs_prev[i] = obs_now[i];

        s->thc = PITCH_MID + PITCH_HALF * a[1];
        float dthr = clampf((a[2] + 1.0f) * 0.5f - s->thr, -THR_RATE * AGENT_DT, THR_RATE * AGENT_DT);
        s->thr += dthr;
        s->prev_a[0] = a[0];
        s->prev_a[1] = a[1];
        s->prev_a[2] = 2.0f * s->thr - 1.0f;
    }

    /* İç halka: her tikte. Roll hedefi hız sınırlı. */
    float dmax = ROLL_RATE * dt;
    s->phic += clampf(ROLL_MAX * s->prev_a[0] - s->phic, -dmax, dmax);
    out->aileron = clampf(KP_R * (s->phic - est->roll) - KD_R * rates[0], -1.0f, 1.0f);
    out->elevator = clampf(-(KP_T * (s->thc - est->pitch) - KD_T * rates[1]), -1.0f, 1.0f);
    out->rudder = 0.0f;
    out->throttle = s->thr;
    out->roll_cmd = s->phic;
    out->pitch_cmd = s->thc;
}
