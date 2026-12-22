/*
 * Otopilot çekirdeği: kestirim (tamamlayıcı filtre) + kaskad PID.
 *
 * Tek örnek, statik durum: dinamik bellek yok. Kartta da PC'de de
 * aynı derlenir.
 */
#include "autopilot.h"

#include "control/cascade.h"
#include "control/nn_cruise.h"
#include "control/takeoff.h"
#include "estimator/cf.h"

#define DEG 0.0174532925f

static ap_config g_cfg;
static cf_state g_cf;
static cascade_state g_ctl;
static takeoff_state g_to;
static ap_targets g_tg;
static uint32_t g_was_engaged;
static nn_cruise_state g_nn;
static uint32_t g_nn_active;

void ap_default_config(ap_config *cfg)
{
    cfg->kp_acc = 0.1f;      /* gerçek uçuş kayıtlarında taranarak seçildi (analysis/estimator_replay.py) */
    cfg->ki_acc = 0.005f;
    /* Manyetometre: bilerek zayıf. Kalibrasyon artığı heading'e bağlı ~5°
     * hata verir ve dik alanda tilt hatası heading'e ~1,6 katı yansır;
     * sıkı bağlanan filtre bu hatayı sadakatle izler. 7 kayıtta tarandı
     * (analysis/ki_mag_sweep.py): kp 0,03 / ki 0,001 en iyi bölge. cf.c'deki
     * bh² ölçek düzeltmesinden önce yazılan 0,1 / 0,005 fiilen 0,028 / 0,0014
     * olarak çalışıyordu. */
    cfg->kp_mag = 0.03f;
    cfg->ki_mag = 0.001f;
    cfg->declination = 0.1087f;     /* LTAC ~6,2° doğu = atan(2,74/25,11) (bridge/transform MAG_NED_UT) */
    cfg->min_airspeed_comp = 10.0f;
    cfg->acc_trust_band = 0.2f;
    cfg->align_time = 5.0f;
    cfg->kp_align = 2.0f;
    cfg->alt_omega = 1.0f;
    cfg->airspeed_tau = 0.2f;

    /* Kontrol kazançları — başlangıç değerleri, c172p ~45-50 m/s için.
     * Kayıttan: aileron 0.25 -> p ~0.16 rad/s, elevator 0.15 -> q ~0.1 rad/s.
     * SIL'de FlightGear ile ayarlanacak. */
    cfg->p_kp = 1.5f;
    cfg->p_ki = 0.5f;
    cfg->q_kp = 2.0f;
    cfg->q_ki = 1.5f;
    cfg->r_kp = 1.0f;
    cfg->roll_kp = 2.0f;
    cfg->pitch_kp = 1.5f;
    cfg->p_max = 30.0f * DEG;
    cfg->q_max = 15.0f * DEG;
    cfg->hdg_kp = 1.0f;
    cfg->roll_max = 25.0f * DEG;
    /* İrtifa -> dikey hız -> pitch. 45 m/s'de 1° yol açısı ~0,8 m/s dikey
     * hız eder; vz_kp = 0,02 rad/(m/s) bu ölçekte ~1 döngü kazancı verir.
     * alt_kp = 0,15 1/s: hata ~6,7 s zaman sabitiyle kapanır, vz halkasından
     * (~2 s) yeterince yavaş. vz_max: c172p 45 m/s'de tam gazla ~3 m/s
     * tırmanabiliyor; üstü hızı yer (ilk SIL uçuşunda 5,8 m/s -> 38,7 m/s). */
    cfg->alt_kp = 0.15f;
    cfg->vz_max = 2.5f;
    cfg->vz_kp = 0.02f;
    cfg->vz_ki = 0.008f;
    cfg->pitch_min = -8.0f * DEG;
    cfg->pitch_max = 12.0f * DEG;
    cfg->spd_kp = 0.05f;
    cfg->spd_ki = 0.01f;
    cfg->thr_trim = 0.65f;
    cfg->v_min = 30.0f;     /* c172p temiz stall ~25 m/s (48 kt) */
    cfg->vmin_k = 1.0f;

    /* Kalkış: Rascal tezgâh ölçümünden (tam gazda ~13 m/s'de, üç nokta
     * duruşunda ~10° pitch'te kendiliğinden ayrılıyor). Uçağa göre
     * aircraft/<ad>.yaml'da ezilir. */
    cfg->to_thr = 1.0f;
    cfg->to_vr = 13.0f;
    cfg->to_pitch = 10.0f * DEG;
    cfg->to_rud_kp = 2.0f;
    cfg->to_rud_kd = 0.3f;
    cfg->to_lift_h = 2.0f;
    cfg->to_climb_h = 30.0f;
    cfg->to_abort_hdg = 30.0f * DEG;
}

void ap_init(const ap_config *cfg)
{
    g_cfg = *cfg;
    cf_init(&g_cf);
    cascade_init(&g_ctl, &g_cfg);
    takeoff_init(&g_to);
    g_tg.alt = g_tg.heading = g_tg.airspeed = 0.0f;
    for (int i = 0; i < 4; i++)
        g_tg.ctl0[i] = 0.0f;
    g_tg.engaged = 0;
    g_was_engaged = 0;
    g_nn_active = 0;
}

void ap_set_targets(const ap_targets *tg)
{
    g_tg = *tg;
}

void ap_step(const ap_sensors *in, float dt, ap_output *out)
{
    cf_step(&g_cf, &g_cfg, in, dt);
    cf_estimate(&g_cf, &out->est);

    if (g_tg.engaged == AP_MODE_OFF) {
        out->aileron = out->elevator = out->rudder = 0.0f;
        out->throttle = 0.0f;
        out->roll_cmd = out->pitch_cmd = 0.0f;
        out->to_phase = TO_OFF;
        g_was_engaged = 0;
        g_nn_active = 0;
        takeoff_init(&g_to);
        return;
    }
    /* İç halka filtrenin bulduğu bias'tan arındırılmış jiroskopla çalışır. */
    float rates[3];
    for (int i = 0; i < 3; i++)
        rates[i] = (in->valid & 1u) ? in->gyro[i] - out->est.gyro_bias[i] : 0.0f;

    if (g_tg.engaged == AP_MODE_NN) {
        /* Öğrenmeli seyir: uçağın o anki hâlinden ve gazından başlar. Kaskada
         * dönülürse kaskad yeniden önyüklenir. */
        if (!g_nn_active)
            nn_cruise_start(&g_nn, &g_tg, &out->est, rates, g_tg.ctl0[3]);
        g_nn_active = 1;
        g_was_engaged = 0;
        nn_cruise_step(&g_nn, &g_tg, &out->est, rates, dt, out);
        out->to_phase = g_to.phase;
        return;
    }
    g_nn_active = 0;

    if (g_tg.engaged == AP_MODE_TAKEOFF && g_to.phase != TO_DONE) {
        if (g_to.phase == TO_OFF) {
            cascade_init(&g_ctl, &g_cfg);
            takeoff_start(&g_to, &out->est);
        }
        takeoff_step(&g_to, &g_ctl, &g_cfg, &out->est, rates, dt, out);
        if (g_to.phase == TO_DONE) {
            /* Seyre devir: integraller kalkışın son kumandasıyla önyüklenir. */
            float ctl[4] = {out->aileron, out->elevator, out->rudder, out->throttle};
            cascade_init(&g_ctl, &g_cfg);
            cascade_preload(&g_ctl, &g_cfg, ctl, &out->est);
            /* Tırmanıştan seyre: pitch komutu o anki pitch'ten başlasın.
             * Devirde uçak dikey hız sınırının (vz_max) üstünde tırmanıyor;
             * dikey hız PI'ının P terimi pitch komutunu tek tikte ~3° düşürür,
             * elevator ~0,2 sıçrar. Fark integrale yüklenir, integral onu
             * ~1°/s ile kapatır. (Kart kaybından devralmada bu yapılmaz,
             * orada P'nin hemen çalışması kurtarmayı hızlandırır; tırmanış ise
             * kontrollü bir hâl.) Hesap cascade_step'in dış halkasıyla aynı. */
            float vz_cmd = g_cfg.alt_kp * (g_tg.alt - out->est.alt);
            vz_cmd = vz_cmd > g_cfg.vz_max ? g_cfg.vz_max : (vz_cmd < -g_cfg.vz_max ? -g_cfg.vz_max : vz_cmd);
            g_ctl.vz.integ = out->est.pitch - g_cfg.vz_kp * (vz_cmd - out->est.vz);
            g_was_engaged = 1;
        }
        out->to_phase = g_to.phase;
        return;
    }

    if (!g_was_engaged) {
        /* Devreye girişte önceki devreye almadan kalma birikim atılır, integraller
         * uçağın o anki kumandasıyla önyüklenir (sarsıntısız devralma). */
        cascade_init(&g_ctl, &g_cfg);
        cascade_preload(&g_ctl, &g_cfg, g_tg.ctl0, &out->est);
        g_was_engaged = 1;
    }
    cascade_step(&g_ctl, &g_cfg, &g_tg, &out->est, rates, dt, out);
    out->to_phase = g_to.phase;
}

void ap_nn_eval(const float obs[15], float act[3]) { nn_policy(obs, act); }

uint32_t ap_sizeof_sensors(void) { return sizeof(ap_sensors); }
uint32_t ap_sizeof_output(void) { return sizeof(ap_output); }
uint32_t ap_sizeof_config(void) { return sizeof(ap_config); }
uint32_t ap_sizeof_targets(void) { return sizeof(ap_targets); }
