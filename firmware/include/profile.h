/*
 * Kart içi zaman profili. Son işlenen sensör çerçevesinin aşama süreleri
 * (DWT çevrim, 1 çevrim = 1/96 MHz) bu dizide tutulur. Kart çalışırken
 * ST-Link üzerinden okunur (firmware/tools/read_profile.py); işlemciyi
 * durdurmaz, USB protokolüne de bir şey eklemez.
 *
 *   [0] son USB kesmesinin toplam süresi
 *   [1] kesme girişi -> CDC alma geri çağrısı (paket damgası)
 *   [2] paket damgası -> kesme çıkışı
 *   [3] paket damgası -> ana döngü baytları okudu
 *   [4] paket damgası -> çerçeve çözüldü (CRC dahil)
 *   [5] paket damgası -> aktüatör dolduruldu
 *   [6] paket damgası -> aktüatör çerçevesi kodlandı (= compute_cyc)
 *   [7] sayaç: işlenen sensör çerçevesi
 *   [8] paket damgası -> kodlandı arasında giren USB kesmesi sayısı
 *   [9] sayaç: toplam USB kesmesi
 */
#ifndef PROFILE_H
#define PROFILE_H

#include <stdint.h>

extern volatile uint32_t g_prof[10];

#endif
