/*
 * Tamamlayıcı filtre (kestirim döngünün parçası: köprü ham veri yollar).
 *
 * Tutum: Mahony'nin quaternion tabanlı tamamlayıcı filtresi.
 * Sezgi: jiroskop kısa vadede çok iyi ama zamanla kayar (bias). İvmeölçer
 * uzun vadede yerçekiminin yönünü, yani "aşağısı"nı söyler ama anlık olarak
 * gürültülü ve manevrada yanıltıcıdır. Filtre jiroskopla ilerler, her adımda
 * "jiroskobun dediği aşağı" ile "ivmeölçerin dediği aşağı" arasındaki açıyı
 * ölçer ve tahmini yavaşça ivmeölçere doğru çeker (kp). Aynı hata zaman içinde
 * toplanınca (ki) jiroskobun sabit kaymasını, yani bias'ı verir.
 *
 * Quaternion seçildi çünkü Euler açılarıyla yazılan filtre pitch ±90°'de
 * tıkanır; kayıtlarımızda spin sırasında pitch -89,7°'ye gitti.
 *
 * İrtifa: üç durumlu tamamlayıcı filtre (irtifa, dikey hız, dikey ivme
 * bias'ı). İvme entegrasyonu hızlı değişimi, baro uzun vadeli değeri verir.
 */
#ifndef CF_H
#define CF_H

#include "autopilot.h"

typedef struct {
    float q[4];                 /* q0 skaler; gövde -> NED dönüşümü */
    float integral[3];          /* bias tahmininin eksisi [rad/s] */
    float h, vz, ab;            /* irtifa, dikey hız, ivme bias'ı */
    float airspeed;
    float airspeed_dot;         /* hava hızı türevi, ileri ivme telafisi için [m/s^2] */
    uint32_t last_mag_t, last_baro_t, last_pitot_t;
    float t_since_start;        /* hizalama için geçen süre [s] */
    int started_att, started_alt, started_air;
} cf_state;

void cf_init(cf_state *s);
void cf_step(cf_state *s, const ap_config *cfg, const ap_sensors *in, float dt);
void cf_estimate(const cf_state *s, ap_estimate *est);

/* ISA basınç irtifası [m]; köprünün isa_altitude'u ile aynı formül. */
float cf_pressure_altitude(float p_pa);

#endif
