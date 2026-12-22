/*
 * Otopilot çekirdeğinin dış arayüzü (HAL/printf/dinamik bellek yok; SIL ve HIL aynı kaynak).
 *
 * Donanımdan bağımsızdır: HAL, printf, dinamik bellek, zaman okuma yok.
 * Girdi bir struct (ham sensör), çıktı bir struct, dt parametre. Aynı kaynak
 * PC'de DLL olarak (SIL, Python ctypes) ve kartta (HIL) derlenir.
 *
 * Sayısal tip: yalnız float. double yok.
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

/* Pilotun (köprünün) istediği: dış halkanın referansları. */
typedef struct {
    float alt;              /* basınç irtifası [m] */
    float heading;          /* [rad] */
    float airspeed;         /* [m/s] */
    float ctl0[4];          /* uçağa şu an uygulanan kumanda (aileron, elevator, rudder,
                               throttle; FlightGear işaretleri). Yalnız devreye giriş
                               anında okunur: integraller bununla önyüklenir
                               (sarsıntısız devralma, cascade_preload). */
    uint32_t engaged;       /* AP_MODE_*: 0 kapalı (yüzeyler nötr, integraller sıfır),
                               1 seyir, 2 kalkış (pist başından; bitince seyre geçer,
                               seyirde yukarıdaki hedefler kullanılır), 3 öğrenmeli
                               seyir (aynı hedefler, kaskad yerine sinir ağı;
                               control/nn_cruise.h) */
} ap_targets;

#define AP_MODE_OFF     0u
#define AP_MODE_CRUISE  1u
#define AP_MODE_TAKEOFF 2u
#define AP_MODE_NN      3u

typedef struct {
    float aileron, elevator, rudder;   /* -1..1, FlightGear işaretleri */
    float throttle;                    /* 0..1 */
    float roll_cmd, pitch_cmd;         /* dış halkanın ürettiği açı komutları [rad] (kayıt için) */
    ap_estimate est;
    uint32_t to_phase;                 /* kalkış fazı (control/takeoff.h TO_*); kalkış yoksa 0 */
} ap_output;

typedef struct {
    /* tutum filtresi (Mahony) */
    float kp_acc;           /* ivmeölçer düzeltme kazancı [1/s] */
    float ki_acc;           /* bias öğrenme kazancı [1/s^2] */
    float kp_mag;           /* manyetometre (yalnız yaw) düzeltme kazancı [1/s] */
    float ki_mag;           /* manyetometreden bias öğrenme kazancı [1/s^2] — ayrı ve küçük:
                               mag hatası heading'e bağlıdır, dönüşte değişen kısmı
                               jiroskop bias'ı diye öğrenilmesin */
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

    /* kontrol — iç halka (100 Hz): açısal hız hatası [rad/s] -> yüzey [-1..1] */
    float p_kp, p_ki;
    float q_kp, q_ki;
    float r_kp;
    /* orta halka (50 Hz): açı hatası [rad] -> açısal hız komutu [rad/s] */
    float roll_kp, pitch_kp;
    float p_max, q_max;     /* [rad/s] */
    /* dış halka (10 Hz) */
    float hdg_kp;           /* heading hatası [rad] -> roll komutu [rad] */
    float roll_max;         /* [rad] */
    float alt_kp;           /* irtifa hatası [m] -> dikey hız komutu [m/s] */
    float vz_max;           /* dikey hız komutu sınırı [m/s] */
    float vz_kp, vz_ki;     /* dikey hız hatası [m/s] -> pitch komutu [rad] */
    float pitch_min, pitch_max;  /* [rad] */
    float spd_kp, spd_ki;   /* hız hatası [m/s] -> gaz */
    float thr_trim;         /* düz uçuş için yaklaşık gaz */
    /* stall koruması: hız v_min'in altına inerse dikey hız komutu düşürülür —
       irtifadan vazgeçip hızı kurtarmak. Motorsuz/gazsız durumda irtifa
       tutmaya çalışan otopilot aksi hâlde uçağı stall'a sokar (ilk SIL uçuşu). */
    float v_min;            /* [m/s] */
    float vmin_k;           /* hız açığı başına dikey hız indirimi [(m/s)/(m/s)] */

    /* otonom kalkış (control/takeoff.h) */
    float to_thr;           /* kalkış gazı */
    float to_vr;            /* dönme hava hızı [m/s] */
    float to_pitch;         /* dönme/tırmanış pitch komutu [rad] */
    float to_rud_kp;        /* yön hatası [rad] -> rudder */
    float to_rud_kd;        /* yaw hızı [rad/s] -> rudder (sönüm) */
    float to_lift_h;        /* pistin bu kadar üstü: yerden ayrıldı [m] */
    float to_climb_h;       /* pistin bu kadar üstü: seyre devret [m] */
    float to_abort_hdg;     /* yerdeyken bu yön hatasında kalkıştan vazgeç [rad] */
} ap_config;

AP_API void ap_default_config(ap_config *cfg);
AP_API void ap_init(const ap_config *cfg);
AP_API void ap_set_targets(const ap_targets *tg);
AP_API void ap_step(const ap_sensors *in, float dt, ap_output *out);

/* Sinir ağı politikasını tek başına çalıştırır (test ve zamanlama için):
 * 15 girdi -> 3 çıkış, kırpmasız. */
AP_API void ap_nn_eval(const float obs[15], float act[3]);
AP_API uint32_t ap_sizeof_sensors(void);
AP_API uint32_t ap_sizeof_output(void);
AP_API uint32_t ap_sizeof_config(void);
AP_API uint32_t ap_sizeof_targets(void);

#endif
