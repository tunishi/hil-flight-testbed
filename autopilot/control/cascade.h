/*
 * Kaskad kontrol / successive loop closure (iç döngü açısal hız, orta tutum, dış irtifa/hız/heading).
 *
 *   dış  (10 Hz): irtifa  -> dikey hız komutu (P, ±vz_max)
 *                 dikey hız -> pitch komutu   (PI)
 *                 heading -> roll komutu      (P, ±roll_max)
 *                 hız     -> gaz              (PI + trim)
 *   orta (50 Hz): roll/pitch hatası -> istenen açısal hız p, q
 *                 koordineli dönüş için r ve q ileri beslemesi
 *   iç  (100 Hz): açısal hız hatası -> aileron, elevator, rudder (PI)
 *
 * Sezgi: her halka bir içtekinden yavaş olmalı (yaklaşık 3-5 kat). İç halka
 * "şu hızla dön" der ve bunu hızlıca yapar; orta halka "şu açıya git" der ve
 * içtekini kullanır; dış halka "şu irtifaya çık" der ve ortadakini kullanır.
 * Böylece her halka ayrı ayrı, içten dışa ayarlanabilir.
 *
 * İrtifa neden doğrudan pitch'e bağlanmıyor: ilk SIL uçuşunda irtifa PI'ı
 * +50 m adımda %30 aştı. Tırmanış boyunca hata büyük kaldığı için integral
 * şişti (windup) ve hedefe varıldığında hâlâ ~6° burun yukarı tutuyordu.
 * Integrali dikey hız hatasına koyunca tırmanışta hata küçük kalır, integral
 * yalnız düz uçuş trimini öğrenir; vz_max da tırmanışı motorun
 * karşılayabileceği hızla sınırlar.
 *
 * İşaretler FlightGear'ınkiyle aynı (canlı kayıttan doğrulandı):
 *   aileron + -> p + (sağa yatış), elevator + -> q - (burun aşağı),
 *   rudder + -> r + (burun sağa).
 */
#ifndef CASCADE_H
#define CASCADE_H

#include "autopilot.h"
#include "pid.h"

typedef struct {
    pid_ctrl p, q, r;           /* iç */
    pid_ctrl vz, spd;           /* dış */
    float roll_cmd, pitch_cmd, throttle;
    float p_cmd, q_cmd, r_cmd;
    int32_t turn_dir;           /* büyük heading hatasında seçilen dönüş yönü: +1 sağ, -1 sol, 0 yok */
    uint32_t tick;
} cascade_state;

void cascade_init(cascade_state *s, const ap_config *cfg);
/* Sarsıntısız devralma: integralleri uçağa o an uygulanan kumandayla (ve düz
 * uçuştaysa pitch trimini o anki pitch'le) önyükler. ctl0: aileron, elevator,
 * rudder, throttle. cascade_init'ten sonra. */
void cascade_preload(cascade_state *s, const ap_config *cfg, const float ctl0[4],
                     const ap_estimate *est);
void cascade_step(cascade_state *s, const ap_config *cfg, const ap_targets *tg,
                  const ap_estimate *est, const float rates[3], float dt, ap_output *out);
/* Yalnız orta + iç halka: s->roll_cmd, s->pitch_cmd ve s->throttle'ı uygular.
 * cascade_step dış halkadan sonra bunu çağırır; kalkış gibi dış halkayı
 * kendisi kuran modlar doğrudan çağırır. */
void cascade_attitude(cascade_state *s, const ap_config *cfg, const ap_estimate *est,
                      const float rates[3], float dt, ap_output *out);

#endif
