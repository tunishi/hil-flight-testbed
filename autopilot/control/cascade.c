#include "cascade.h"

#include <math.h>

#define G0 9.80665f
#define PI_F 3.14159265f
/* Dönüş yönü kilidi: |heading hatası| bu değeri aşınca yön seçilir ve hata
 * işaret değiştirse de korunur; hata bırakma eşiğinin altına inince (yani
 * dönüş belirgin ilerleyince) kilit kalkar. Bkz. heading_error(). */
#define HDG_LOCK_RAD    2.967f /* 170° */
#define HDG_RELEASE_RAD 2.618f /* 150° */
#define HDG_HALF_RAD    1.571f /*  90° */
#define LOCK_ROLL_RAD   0.05f  /* ~3°: uçak zaten bu kadar yatıksa o yöne dön */
/* Devralmada pitch trimi önyüklemesi yalnız düz uçuşta (cascade_preload). */
#define PRELOAD_ROLL_RAD 0.26f /* 15° */
#define PRELOAD_VZ       1.5f  /* m/s */

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static float wrap_pi(float a)
{
    while (a > PI_F)
        a -= 2.0f * PI_F;
    while (a < -PI_F)
        a += 2.0f * PI_F;
    return a;
}

/* Heading hatası [rad], dönüş yönü kilidiyle.
 *
 * Neden: hedef ~180° arkadayken wrap_pi(hedef − kestirim) ±π sınırında işaret
 * değiştirir. Uçuşta (hil_seed42_20261201_003749, 345. s) ilk yatışın ters
 * yalpası heading'i sınırın öbür yanına itti; dış halka roll komutunu ~1 s
 * içinde 7 kez +25° ↔ −25° çevirdi, aileron ±1'e vurdu.
 *
 * Kural: |hata| ≥ 170° iken yön seçilir: uçak zaten belirgin yatıksa o yöne
 * (dönüşü tersine çevirmek en pahalısı), değilse hatanın işaretine. Kilitliyken
 * hata ters işarete geçerse ve hâlâ büyükse (> 90°) aynı yönde devam edilir
 * (hata ±2π kaydırılır; roll komutu zaten sınırda olduğundan büyüklüğü önemsiz).
 * |hata| < 150°'ye inince ya da hedef yakın bir yöne değişince (ters işaret,
 * ≤ 90°) kilit kalkar ve kısa yol geri gelir. */
static float heading_error(cascade_state *s, float target, float yaw, float roll)
{
    float e = wrap_pi(target - yaw);
    float ae = fabsf(e);
    if (s->turn_dir == 0 && ae >= HDG_LOCK_RAD) {
        if (fabsf(roll) > LOCK_ROLL_RAD)
            s->turn_dir = roll > 0.0f ? 1 : -1;
        else
            s->turn_dir = e >= 0.0f ? 1 : -1;
    }
    if (s->turn_dir != 0) {
        if ((float)s->turn_dir * e < 0.0f && ae > HDG_HALF_RAD)
            e += (float)s->turn_dir * 2.0f * PI_F;
        else if (ae < HDG_RELEASE_RAD)
            s->turn_dir = 0;
    }
    return e;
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
    s->turn_dir = 0;
    s->tick = 0;
}

/* Sarsıntısız devralma (bumpless transfer).
 *
 * Sorun: integraller sıfırdan başlarsa otopilot devreye girdiği tikte uçağın
 * trimini (sabit aileron/elevator, düz uçuş gazı) bilmez; yüzeyler o tikte
 * nötre, gaz thr_trim'e sıçrar. Kart kaybı provasında (hil_seed42_20261103_231810)
 * gaz 0,81 → 0,65, aileron 0,25 sıçradı.
 *
 * Çözüm: iç halkaların (aileron, elevator) ve hız halkasının (gaz) integralleri
 * o anki kumandayla başlatılır; P terimi sıfırdan hemen çalışır.
 *
 * Bilerek yapılmayan: P'nin o anki farkını da integrale yükleyip ilk çıkışı
 * kumandaya tam eşitlemek. Spiral dalıştan kurtarmada (68° yatış) P aileronu
 * hemen doyurmak ister; fark integrale yüklenirse aileron eski değerinde kalır
 * ve integral açılana kadar (ki = 0,5: ~0,26 /s) kurtarma birkaç saniye
 * gecikir. Düz uçuşta P terimi ~0, iki yol aynı sonucu verir.
 * Dikey hız integrali (pitch trimi): uçak düz uçuyorsa (|yatış| < 15°,
 * |dikey hız| < 1,5 m/s) o anki pitch zaten trimdir, integral onunla başlar;
 * yoksa pitch komutu ~0'dan başlar ve P terimi aradaki farkı elevator'e çevirir
 * (Rascal ilk devreye almada elevator −0,02 → −0,10, sil_seed42_20261203_185004).
 * Düz uçuş değilse (dalış, sert yatış) sıfırdan öğrenilir: dalıştaki pitch'i trim
 * diye önyüklemek kurtarmayı bozar. Rudder'ın integrali yok (yalnız yaw sönümü). */
void cascade_preload(cascade_state *s, const ap_config *c, const float ctl0[4],
                     const ap_estimate *est)
{
    if (fabsf(est->roll) < PRELOAD_ROLL_RAD && fabsf(est->vz) < PRELOAD_VZ)
        s->vz.integ = clampf(est->pitch, c->pitch_min, c->pitch_max);
    s->p.integ = clampf(ctl0[0], -1.0f, 1.0f);
    s->q.integ = clampf(-ctl0[1], -1.0f, 1.0f);   /* elevator işareti ters (cascade_init) */
    float thr = clampf(ctl0[3], 0.0f, 1.0f);
    s->spd.integ = thr - c->thr_trim;            /* gaz = PI + thr_trim ileri besleme */
    s->throttle = thr;
}

void cascade_step(cascade_state *s, const ap_config *c, const ap_targets *tg,
                  const ap_estimate *est, const float rates[3], float dt, ap_output *out)
{

    /* --- dış halka, 10 Hz --- */
    if (s->tick % 10u == 0u) {
        float dt10 = 10.0f * dt;
        float hdg_err = heading_error(s, tg->heading, est->yaw, est->roll);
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
    cascade_attitude(s, c, est, rates, dt, out);
}

void cascade_attitude(cascade_state *s, const ap_config *c, const ap_estimate *est,
                      const float rates[3], float dt, ap_output *out)
{
    float V = est->airspeed > 10.0f ? est->airspeed : 10.0f;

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
