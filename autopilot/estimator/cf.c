#include "cf.h"

#include <math.h>

#define G0 9.80665f
#define RHO0 1.225f
#define TWO_PI 6.28318531f

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void cross(const float a[3], const float b[3], float out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static float dot(const float a[3], const float b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

static float norm3(const float a[3]) { return sqrtf(dot(a, a)); }

/* Gövde -> NED dönüşüm matrisi R(q). */
static void rot(const float q[4], float R[3][3])
{
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    R[0][0] = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    R[0][1] = 2.0f * (q1 * q2 - q0 * q3);
    R[0][2] = 2.0f * (q1 * q3 + q0 * q2);
    R[1][0] = 2.0f * (q1 * q2 + q0 * q3);
    R[1][1] = 1.0f - 2.0f * (q1 * q1 + q3 * q3);
    R[1][2] = 2.0f * (q2 * q3 - q0 * q1);
    R[2][0] = 2.0f * (q1 * q3 - q0 * q2);
    R[2][1] = 2.0f * (q2 * q3 + q0 * q1);
    R[2][2] = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
}

static void quat_from_euler(float phi, float theta, float psi, float q[4])
{
    float cf = cosf(0.5f * phi), sf = sinf(0.5f * phi);
    float ct = cosf(0.5f * theta), st = sinf(0.5f * theta);
    float cp = cosf(0.5f * psi), sp = sinf(0.5f * psi);
    q[0] = cf * ct * cp + sf * st * sp;
    q[1] = sf * ct * cp - cf * st * sp;
    q[2] = cf * st * cp + sf * ct * sp;
    q[3] = cf * ct * sp - sf * st * cp;
}

float cf_pressure_altitude(float p_pa)
{
    return (1.0f - powf(p_pa / 101325.0f, 0.190263f)) / 2.25577e-5f;
}

void cf_init(cf_state *s)
{
    s->q[0] = 1.0f;
    s->q[1] = s->q[2] = s->q[3] = 0.0f;
    s->integral[0] = s->integral[1] = s->integral[2] = 0.0f;
    s->h = s->vz = s->ab = 0.0f;
    s->airspeed = 0.0f;
    s->airspeed_dot = 0.0f;
    /* Köprünün ilk paketinde zaman damgaları 0'dır; başlangıç değeri 0 olsaydı
     * ilk örnek "eski" sanılıp atlanırdı. Hiç görülmeyecek bir değer. */
    s->last_mag_t = s->last_baro_t = s->last_pitot_t = 0xFFFFFFFFu;
    s->t_since_start = 0.0f;
    s->started_att = s->started_alt = s->started_air = 0;
}

/* İlk örnekte tutumu doğrudan ivmeölçer + manyetometreden kur: filtrenin
 * sıfırdan yakınsamasını beklemek yerine makul bir başlangıç. */
static void init_attitude(cf_state *s, const ap_config *cfg, const ap_sensors *in)
{
    float d[3] = {-in->accel[0], -in->accel[1], -in->accel[2]};   /* "aşağı" yönü */
    float phi = atan2f(d[1], d[2]);
    float theta = atan2f(-d[0], sqrtf(d[1] * d[1] + d[2] * d[2]));
    float psi = 0.0f;
    if (in->valid & (1u << 2)) {
        const float *m = in->mag;
        float cphi = cosf(phi), sphi = sinf(phi), cth = cosf(theta), sth = sinf(theta);
        /* Manyetometreyi yatay düzleme indir (eğim telafili pusula). */
        float mx = cth * m[0] + sth * sphi * m[1] + sth * cphi * m[2];
        float my = cphi * m[1] - sphi * m[2];
        psi = atan2f(-my, mx) + cfg->declination;
    }
    quat_from_euler(phi, theta, psi, s->q);
    s->started_att = 1;
}

static void attitude_step(cf_state *s, const ap_config *cfg, const ap_sensors *in, float dt)
{
    float R[3][3];
    rot(s->q, R);
    /* Tahminin "aşağı" yönü, gövde ekseninde: R'nin üçüncü satırı. */
    float v[3] = {R[2][0], R[2][1], R[2][2]};
    float e_acc[3] = {0.0f, 0.0f, 0.0f};
    float e_mag[3] = {0.0f, 0.0f, 0.0f};
    const float *w = in->gyro;
    /* Açılışta ilk tutum tek bir (belki manevradaki) ivmeölçer örneğinden
     * kurulur ve yanlış olabilir: kısa süre yüksek kazançla hizala. */
    int aligning = s->t_since_start < cfg->align_time;
    float kp_acc = aligning ? cfg->kp_align : cfg->kp_acc;
    float kp_mag = aligning ? cfg->kp_align : cfg->kp_mag;
    s->t_since_start += dt;

    if (in->valid & (1u << 1)) {
        /* İvmeölçer yerçekimini ve uçağın kendi ivmesini birlikte görür.
         * Gövde ivmesi a = dv/dt + w x v (v_govde ~ [V,0,0]) çıkarılmazsa filtre
         * dönüşte "aşağı"yı yana, hızlanma/yavaşlamada öne/arkaya yatık sanır.
         * Pitot hızı ve türeviyle telafi. */
        float a[3] = {0.0f, 0.0f, 0.0f};
        if (s->started_air && s->airspeed > cfg->min_airspeed_comp) {
            a[0] = s->airspeed_dot;
            a[1] = w[2] * s->airspeed;
            a[2] = -w[1] * s->airspeed;
        }
        float d[3] = {a[0] - in->accel[0], a[1] - in->accel[1], a[2] - in->accel[2]};
        float n = norm3(d);
        /* Telafiden sonra da büyüklük 1 g'den farklıysa uçak telafi
         * edilemeyen bir ivme altında (çekiş, spin, hücum açısı); ivmeölçerin
         * "aşağı"sına o oranda az güvenilir. */
        float trust = 1.0f - fabsf(n / G0 - 1.0f) / cfg->acc_trust_band;
        if (trust > 0.0f && n > 0.1f * G0) {
            d[0] /= n; d[1] /= n; d[2] /= n;
            cross(d, v, e_acc);
            e_acc[0] *= trust; e_acc[1] *= trust; e_acc[2] *= trust;
        }
    }

    if ((in->valid & (1u << 2)) && in->mag_t_us != s->last_mag_t) {
        s->last_mag_t = in->mag_t_us;
        float n = norm3(in->mag);
        if (n > 1.0f) {
            float m[3] = {in->mag[0] / n, in->mag[1] / n, in->mag[2] / n};
            /* Ölçülen alanı NED'e çevir, yatay kısmını kuzeye (+ sapma) hizala,
             * gövdeye geri çevir: "pusula bu yönü göstermeliydi". */
            float h[3] = {
                R[0][0] * m[0] + R[0][1] * m[1] + R[0][2] * m[2],
                R[1][0] * m[0] + R[1][1] * m[1] + R[1][2] * m[2],
                R[2][0] * m[0] + R[2][1] * m[1] + R[2][2] * m[2],
            };
            float bh = sqrtf(h[0] * h[0] + h[1] * h[1]);
            float b[3] = {bh * cosf(cfg->declination), bh * sinf(cfg->declination), h[2]};
            float wb[3] = {
                R[0][0] * b[0] + R[1][0] * b[1] + R[2][0] * b[2],
                R[0][1] * b[0] + R[1][1] * b[1] + R[2][1] * b[2],
                R[0][2] * b[0] + R[1][2] * b[1] + R[2][2] * b[2],
            };
            float e[3];
            cross(m, wb, e);
            /* Yalnız düşey eksen etrafındaki bileşen: manyetometre roll/pitch'i
             * bozmasın, yalnız heading'i düzeltsin.
             * Ölçek: m ve wb birim vektör, aralarındaki fark yalnız yatay
             * kısmın Δψ kadar dönmesi; çarpımın düşey bileşeni bh² sin(Δψ).
             * Bu enlemde alan dik (bh ≈ 0,53, bh² ≈ 0,28): bölmezsek kp_mag
             * yazılanın ~%28'i olur — heading hatası 10 s yerine ~36 s'de
             * kapanıyordu (2026-10-23, SIL/HIL dönüşten sonraki yavaş ayrılma). */
            float k = bh > 0.1f ? dot(e, v) / (bh * bh) : 0.0f;
            e_mag[0] = k * v[0]; e_mag[1] = k * v[1]; e_mag[2] = k * v[2];
        }
    }

    float omega[3];
    for (int i = 0; i < 3; i++) {
        if (!aligning)   /* hizalama hatası bias diye öğrenilmesin */
            s->integral[i] += (cfg->ki_acc * e_acc[i] + cfg->ki_mag * e_mag[i]) * dt;
        omega[i] = w[i] + s->integral[i] + kp_acc * e_acc[i] + kp_mag * e_mag[i];
    }

    float q0 = s->q[0], q1 = s->q[1], q2 = s->q[2], q3 = s->q[3];
    float hd = 0.5f * dt;
    s->q[0] = q0 + hd * (-q1 * omega[0] - q2 * omega[1] - q3 * omega[2]);
    s->q[1] = q1 + hd * (q0 * omega[0] + q2 * omega[2] - q3 * omega[1]);
    s->q[2] = q2 + hd * (q0 * omega[1] - q1 * omega[2] + q3 * omega[0]);
    s->q[3] = q3 + hd * (q0 * omega[2] + q1 * omega[1] - q2 * omega[0]);
    float n = sqrtf(s->q[0] * s->q[0] + s->q[1] * s->q[1] + s->q[2] * s->q[2] + s->q[3] * s->q[3]);
    for (int i = 0; i < 4; i++)
        s->q[i] /= n;
}

static void altitude_step(cf_state *s, const ap_config *cfg, const ap_sensors *in, float dt)
{
    if (s->started_alt && s->started_att && (in->valid & (1u << 1))) {
        float R[3][3];
        rot(s->q, R);
        /* Dikey ivme: özgül ivmeyi NED'e çevir, yerçekimini ekle, yukarı +. */
        float a_down = R[2][0] * in->accel[0] + R[2][1] * in->accel[1] + R[2][2] * in->accel[2] + G0;
        s->vz += (-a_down - s->ab) * dt;
        s->h += s->vz * dt;
    }
    if ((in->valid & (1u << 3)) && in->baro_t_us != s->last_baro_t) {
        float hb = cf_pressure_altitude(in->baro_pa);
        if (!s->started_alt) {
            s->h = hb;
            s->vz = 0.0f;
            s->ab = 0.0f;
            s->started_alt = 1;
        } else {
            float dtb = clampf((float)(in->baro_t_us - s->last_baro_t) * 1e-6f, 0.0f, 1.0f);
            float w = cfg->alt_omega;
            float err = hb - s->h;
            s->h += 3.0f * w * err * dtb;
            s->vz += 3.0f * w * w * err * dtb;
            s->ab -= w * w * w * err * dtb;
        }
        s->last_baro_t = in->baro_t_us;
    }
}

static void airspeed_step(cf_state *s, const ap_config *cfg, const ap_sensors *in)
{
    if (!(in->valid & (1u << 4)) || in->pitot_t_us == s->last_pitot_t)
        return;
    float v = sqrtf(2.0f * (in->pitot_pa > 0.0f ? in->pitot_pa : 0.0f) / RHO0);
    if (!s->started_air) {
        s->airspeed = v;
        s->started_air = 1;
    } else {
        float dtp = (float)(in->pitot_t_us - s->last_pitot_t) * 1e-6f;
        float prev = s->airspeed;
        float k = clampf(dtp / cfg->airspeed_tau, 0.0f, 1.0f);
        s->airspeed += (v - s->airspeed) * k;
        /* Türev gürültüyü büyütür; aynı zaman sabitiyle bir kez daha süzülür. */
        if (dtp > 0.0f)
            s->airspeed_dot += ((s->airspeed - prev) / dtp - s->airspeed_dot) * k;
    }
    s->last_pitot_t = in->pitot_t_us;
}

void cf_step(cf_state *s, const ap_config *cfg, const ap_sensors *in, float dt)
{
    airspeed_step(s, cfg, in);
    if (!s->started_att) {
        if ((in->valid & 3u) == 3u)
            init_attitude(s, cfg, in);
    } else if (in->valid & 1u) {
        attitude_step(s, cfg, in, dt);
    }
    altitude_step(s, cfg, in, dt);
}

void cf_estimate(const cf_state *s, ap_estimate *est)
{
    float q0 = s->q[0], q1 = s->q[1], q2 = s->q[2], q3 = s->q[3];
    est->roll = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2));
    est->pitch = asinf(clampf(2.0f * (q0 * q2 - q3 * q1), -1.0f, 1.0f));
    float yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3));
    est->yaw = yaw < 0.0f ? yaw + TWO_PI : yaw;
    for (int i = 0; i < 3; i++)
        est->gyro_bias[i] = -s->integral[i];
    est->alt = s->h;
    est->vz = s->vz;
    est->accel_bias_z = s->ab;
    est->airspeed = s->airspeed;
}
