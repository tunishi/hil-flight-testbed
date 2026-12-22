/*
 * Öğrenmeli seyir kontrolcüsü: pekiştirmeli öğrenmeyle (PPO) eğitilmiş küçük
 * bir sinir ağı, irtifa + heading + hava hızı tutar. Kaskad PID'in yerine
 * geçen bir mod (AP_MODE_NN); kestirim aynı tamamlayıcı filtreden gelir.
 *
 * Yapı (eğitim ortamıyla aynı, ağ bu düzenle eğitildi):
 *   - ağ 20 Hz: gözlem (15) -> roll hedefi, pitch hedefi, gaz (-1..1)
 *   - gözlem bir ağ adımı (50 ms) gecikmeli verilir
 *   - roll hedefi ±25°, en fazla 30 °/s değişir; pitch hedefi 2° ± 10°
 *   - gaz hedefe en fazla 0,5 /s hızla gider
 *   - iç halka her tikte sabit PD:
 *       aileron  =  2,0·(φc − φ) − 0,3·p
 *       elevator = −(4,0·(θc − θ) − 1,0·q)      (+elevator burun aşağı)
 *   - rudder kullanılmaz (0)
 *
 * Dinamik bellek yok; ağırlıklar const (kartta flash'ta).
 */
#ifndef NN_CRUISE_H
#define NN_CRUISE_H

#include "autopilot.h"

typedef struct {
    float obs_prev[15];   /* bir önceki ağ adımında ölçülen gözlem (50 ms gecikme) */
    float prev_a[3];      /* son eylem: roll, pitch, gaz (gaz 2·thr − 1) */
    float ie[2];          /* sızdıran irtifa/heading hata integrali */
    float phic, thc;      /* iç halkanın roll/pitch hedefi [rad] */
    float thr;            /* gaz 0..1 */
    float t_acc;          /* son ağ adımından beri geçen süre [s] */
} nn_cruise_state;

/* Devreye girişte: uçağın o anki hâlinden başlar (thr0: o anki gaz). */
void nn_cruise_start(nn_cruise_state *s, const ap_targets *tg, const ap_estimate *est,
                     const float rates[3], float thr0);
void nn_cruise_step(nn_cruise_state *s, const ap_targets *tg, const ap_estimate *est,
                    const float rates[3], float dt, ap_output *out);

/* Ağın kendisi (test ve zamanlama ölçümü için dışarıda): 15 girdi -> 3 çıkış, kırpmasız. */
void nn_policy(const float obs[15], float act[3]);

#endif
