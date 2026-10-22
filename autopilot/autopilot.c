/*
 * Otopilot çekirdeği: kestirim + (sırada) kaskad PID.
 *
 * Tek örnek, statik durum: dinamik bellek yok (Karar 4). Kartta da PC'de de
 * aynı derlenir.
 */
#include "autopilot.h"

#include "estimator/cf.h"

static ap_config g_cfg;
static cf_state g_cf;

void ap_default_config(ap_config *cfg)
{
    cfg->kp_acc = 0.1f;      /* gerçek uçuş kayıtlarında taranarak seçildi (analysis/estimator_replay.py) */
    cfg->ki_acc = 0.005f;
    cfg->kp_mag = 0.1f;
    cfg->declination = 0.0449f;     /* LFMD civarı ~2,6° doğu = atan(1,1/24,5) (bridge/transform MAG_NED_UT) */
    cfg->min_airspeed_comp = 10.0f;
    cfg->acc_trust_band = 0.2f;
    cfg->align_time = 5.0f;
    cfg->kp_align = 2.0f;
    cfg->alt_omega = 1.0f;
    cfg->airspeed_tau = 0.2f;
}

void ap_init(const ap_config *cfg)
{
    g_cfg = *cfg;
    cf_init(&g_cf);
}

void ap_step(const ap_sensors *in, float dt, ap_output *out)
{
    cf_step(&g_cf, &g_cfg, in, dt);
    cf_estimate(&g_cf, &out->est);
    /* Kontrol henüz yok: yüzeyler nötr, gaz kapalı. */
    out->aileron = 0.0f;
    out->elevator = 0.0f;
    out->rudder = 0.0f;
    out->throttle = 0.0f;
}

uint32_t ap_sizeof_sensors(void) { return sizeof(ap_sensors); }
uint32_t ap_sizeof_output(void) { return sizeof(ap_output); }
uint32_t ap_sizeof_config(void) { return sizeof(ap_config); }
