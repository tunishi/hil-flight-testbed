/*
 * Otopilot çekirdeğinin dış arayüzü (DESIGN.md Karar 4, 5).
 *
 * Donanımdan bağımsızdır: HAL, printf, dinamik bellek, zaman okuma yok.
 * Girdi bir struct (ham sensör), çıktı bir struct, dt parametre. Aynı kaynak
 * PC'de DLL olarak (SIL, Python ctypes) ve kartta (HIL) derlenir.
 *
 * Sayısal tip: yalnız float (Karar 4). double yok.
 *
 * Eksenler ICD ile aynı: gövde x burun, y sağ kanat, z aşağı; NED; açılar
 * radyan, Euler 3-2-1.
 *
 * Python tarafı (autopilot/sil.py) bu struct'ların ctypes karşılığını tutar;
 * boyutlar import'ta ap_sizeof_*() ile karşılaştırılır.
 */
#ifndef AUTOPILOT_H
#define AUTOPILOT_H

#include <stdint.h>

#ifdef _WIN32
#define AP_API __declspec(dllexport)
#else
#define AP_API
#endif

/* Ham sensör girdisi — köprünün ICD sensör paketinden doldurulur.
 * Bir sensörün zaman damgası öncekiyle aynıysa yeni örnek yoktur ve çekirdek
 * o veriyi tekrar işlemez. */
typedef struct {
    uint32_t imu_t_us;      /* gyro + accel örnek zamanı */
    uint32_t mag_t_us;
    uint32_t baro_t_us;
    uint32_t pitot_t_us;
    uint32_t gps_t_us;
    float gyro[3];          /* p, q, r [rad/s] */
    float accel[3];         /* özgül ivme [m/s^2] */
    float mag[3];           /* [µT] */
    float baro_pa;          /* statik basınç [Pa] */
    float pitot_pa;         /* dinamik basınç [Pa] */
    uint32_t valid;         /* ICD sensor_valid bit maskesi */
} ap_sensors;

/* Kestirim — tamamlayıcı filtrenin çıktısı. */
typedef struct {
    float roll, pitch, yaw;     /* [rad]; yaw = gerçek kuzeye göre heading, 0..2pi */
    float gyro_bias[3];         /* filtrenin bulduğu jiroskop bias'ı [rad/s] */
    float alt;                  /* basınç irtifası [m] (ISA, 1013.25 hPa) */
    float vz;                   /* dikey hız, yukarı + [m/s] */
    float accel_bias_z;         /* dikey ivme bias'ı [m/s^2] */
    float airspeed;             /* gösterge hava hızı [m/s] */
} ap_estimate;

typedef struct {
    float aileron, elevator, rudder;   /* -1..1 */
    float throttle;                    /* 0..1 */
    ap_estimate est;
} ap_output;

typedef struct {
    /* tutum filtresi (Mahony) */
    float kp_acc;           /* ivmeölçer düzeltme kazancı [1/s] */
    float ki_acc;           /* bias öğrenme kazancı [1/s^2] */
    float kp_mag;           /* manyetometre (yalnız yaw) düzeltme kazancı [1/s] */
    float declination;      /* manyetik sapma [rad], doğu + */
    float min_airspeed_comp;/* bu hızın altında merkezcil düzeltme yapılmaz [m/s] */
    float acc_trust_band;   /* telafi sonrası |f| 1 g'den bu kadar (g cinsinden) saparsa
                               ivmeölçere güven 0'a iner; arası doğrusal */
    float align_time;       /* açılıştan sonra hızlı hizalama süresi [s] */
    float kp_align;         /* hizalama süresince ivmeölçer/manyetometre kazancı [1/s] */
    /* irtifa filtresi */
    float alt_omega;        /* baro düzeltme bant genişliği [rad/s] */
    /* hava hızı */
    float airspeed_tau;     /* alçak geçiren zaman sabiti [s] */
} ap_config;

AP_API void ap_default_config(ap_config *cfg);
AP_API void ap_init(const ap_config *cfg);
AP_API void ap_step(const ap_sensors *in, float dt, ap_output *out);

AP_API uint32_t ap_sizeof_sensors(void);
AP_API uint32_t ap_sizeof_output(void);
AP_API uint32_t ap_sizeof_config(void);

#endif
