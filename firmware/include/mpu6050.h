/* MPU6050 sürücüsü — I2C1, PB6 = SCL, PB7 = SDA, 400 kHz.
 *
 * GY-521 modülünde AD0 boşta bırakılırsa modülün kendi direnci onu GND'ye
 * çeker -> adres 0x68. AD0 3.3V'a bağlanırsa 0x69 olur.
 *
 * Ölçüm zinciri sensörün içinde: 1 kHz örnekleme, dijital alçak geçiren
 * filtre ~44 Hz (CONFIG = 3). Kart 100 Hz okuduğunda filtre örtüşmeyi
 * (aliasing) önler: 50 Hz'in üstündeki titreşim 100 Hz okumaya sızmaz. */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

/* Ham değerler, sensörün kendi birimi (LSB). Çevirme PC'de yapılır ki kayıt
 * kayıpsız kalsın (Allan varyansı için ham sayı lazım). */
typedef struct {
    int16_t accel[3];
    int16_t temp;
    int16_t gyro[3];
} mpu6050_raw_t;

/* Jiroskop ölçüm aralığı. Küçük aralık = daha ince çözünürlük ama hızlı
 * dönüşte doyma. SG90 yüksüz ~600 °/s döner; servo denemesinde 1000 gerekir. */
typedef enum {
    MPU6050_GYRO_250 = 0,   /* 131,0 LSB/(°/s) */
    MPU6050_GYRO_500 = 1,   /*  65,5 */
    MPU6050_GYRO_1000 = 2,  /*  32,8 */
    MPU6050_GYRO_2000 = 3,  /*  16,4 */
} mpu6050_gyro_fs_t;

/* I2C'yi kurar, takılı kalmış hattı kurtarır, sensörü sıfırlayıp ayarlar.
 * Başarılıysa 0. Hata kodları: -1 I2C cevap vermedi (kablo/adres/güç),
 * -2 WHO_AM_I tanınmadı, -3 ayar yazılamadı. */
int mpu6050_init(mpu6050_gyro_fs_t fs);

/* Son init'te okunan WHO_AM_I (gerçek MPU6050 = 0x68; klonlarda 0x70 = MPU6500,
 * 0x98 vb. görülebilir, yazmaç haritası aynı). */
uint8_t mpu6050_who_am_i(void);

int mpu6050_set_gyro_fs(mpu6050_gyro_fs_t fs);
mpu6050_gyro_fs_t mpu6050_gyro_fs(void);

/* 14 baytı tek seferde okur (ivme, sıcaklık, jiroskop aynı andan). ~0,4 ms
 * sürer, bloklar. Başarılıysa 0. */
int mpu6050_read(mpu6050_raw_t *out);

#endif
