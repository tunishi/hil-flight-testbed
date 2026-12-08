/*
 * Otonom kalkış durum makinesi (pist başında duran uçaktan güvenli irtifaya).
 *
 *   SPOOL   gaz 0,001'den saniyede ~10 kat üstel açılır, to_thr'ye kadar
 *   ROLL    tam gaz; rudder (kuyruk tekerleği + dikey kuyruk) yönü tutar,
 *           kanatlar düz, elevator nötr
 *   ROTATE  hava hızı >= to_vr: pitch komutu to_pitch
 *   CLIMB   pist irtifasının to_lift_h üstü (yerden ayrıldı): yön artık
 *           yatışla da tutulur, rudder yön tutmayı sürdürür (motor torku
 *           ayrılma anında burnu sola çeviriyor), pitch to_pitch, tam gaz
 *   DONE    pistin to_climb_h üstü ve hız >= v_min: normal kaskada devredilir
 *   ABORT   yerdeyken yön hatası to_abort_hdg'yi aşarsa: gaz 0, yüzeyler nötr
 *
 * Yön referansı: kalkış emri geldiği andaki heading kestirimi (uçak pist
 * ekseninde durur). Mutlak yön değil, emir anındaki kestirim tutulur; böylece
 * manyetometrenin heading'e bağlı kalibrasyon artığı yön tutmayı bozmaz.
 * İrtifa referansı: aynı anın baro irtifası.
 *
 * Neden üstel gaz rampası: JSBSim'in elektrik motoru + pervane modelinde
 * pervane dururken tork = güç (ω yerine 1'e bölünür). Hafif pervanede tek
 * FDM adımında devir ~15 000 rpm'e fırlıyor, itki darbesi uçağı fırlatıyor.
 * Üstel rampada her adımdaki devir artışı devrin yanında küçük kalır. Gerçek
 * bir elektrikli uçakta da yumuşak gaz açılışı motor sürücüsünü ve pervaneyi
 * korur.
 */
#ifndef TAKEOFF_H
#define TAKEOFF_H

#include "autopilot.h"
#include "cascade.h"

enum {
    TO_OFF = 0,
    TO_SPOOL = 1,
    TO_ROLL = 2,
    TO_ROTATE = 3,
    TO_CLIMB = 4,
    TO_DONE = 5,
    TO_ABORT = 6,
};

typedef struct {
    uint32_t phase;
    float yaw0;         /* pist yönü (emir anındaki kestirim) [rad] */
    float alt0;         /* pist irtifası (emir anındaki kestirim) [m] */
    float thr;          /* rampadaki gaz */
} takeoff_state;

void takeoff_init(takeoff_state *s);
/* Kalkış emri geldiğinde: pist yönünü ve irtifasını yakalar, SPOOL'a geçer. */
void takeoff_start(takeoff_state *s, const ap_estimate *est);
/* Bir tik. Kumandayı out'a yazar; faz DONE olunca çağıran kaskada devreder. */
void takeoff_step(takeoff_state *s, cascade_state *ctl, const ap_config *c,
                  const ap_estimate *est, const float rates[3], float dt, ap_output *out);

#endif
