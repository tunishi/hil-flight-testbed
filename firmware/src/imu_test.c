/*
 * IMU deneme firmware'i (gimbal ön denemesi, A aşaması, 2026-11-19).
 * Derleme: pio run -e blackpill_f411ce_imu -t upload
 * PC tarafı: firmware/tools/imu_oku.py
 *
 * Uçuş firmware'inin (main.c) yerine geçer; ICD yok, otopilot yok. Kart
 * MPU6050'yi kendi saatinde 100 Hz okur ve her örneği USB'den bir metin
 * satırı olarak yollar:
 *
 *   t_us,ax,ay,az,temp,gx,gy,gz\n      (ham LSB, ondalık tamsayı)
 *
 * Metin seçildi çünkü bu bir deneme aracı: herhangi bir seri terminalde
 * gözle okunur. En uzun satır 60 bayt, tek USB paketine (<= 63) sığar.
 * printf kullanılmaz: newlib'in printf'i double kodunu da bağlar ve
 * derleme sonrası float kuralı taraması derlemeyi düşürür.
 *
 * '#' ile başlayan satırlar durum mesajıdır. PC'den gelen emirler:
 *   '?'          durum satırı (WHO_AM_I, jiroskop aralığı, hata/kayıp sayaçları)
 *   '0'..'3'     jiroskop aralığı ±250 / 500 / 1000 / 2000 °/s
 *   'P<a> <b>\n' servo darbeleri, µs: a = A6 (alt servo, roll), b = A7 (üst
 *                servo, pitch). 500..2500'e kırpılır, 0 = o servonun sinyali
 *                kapalı. Cevap: "# servo a b".
 *   'X'          iki servonun da sinyalini kes (servolar gevşer)
 *
 * Servo sinyali (B aşaması): TIM3, 1 MHz sayaç, 20 ms periyot (50 Hz). Darbe
 * genişliği açıyı belirler: ~1000 µs bir uç, ~1500 orta, ~2000 öbür uç
 * (SG90'da kabaca 10 µs ≈ 1°). Açılışta sinyal yok: servolar ilk komuta kadar
 * gevşek durur, kart resetlenince zıplamaz.
 *
 * t_us: DWT'den genişletilmiş mikrosaniye, okumanın başladığı an. 32 bit,
 * ~71,6 dakikada bir sarar (PC açar). PC satırı okumazsa USB gönderici
 * meşgul kalır ve örnek atlanır; atlama t_us'taki boşluktan görülür.
 *
 * LED (PC13): sensör çalışıyorsa 1 Hz, bulunamadıysa 5 Hz yanıp söner.
 */
#include <stdint.h>

#include "stm32f4xx_hal.h"
#include "board.h"
#include "mpu6050.h"
#include "usb_cdc.h"

#define SAMPLE_CYC (MCU_HZ / 100U) /* 10 ms */
#define SERVO_MIN_US 500U
#define SERVO_MAX_US 2500U

static TIM_HandleTypeDef htim3;
static uint32_t servo_us[2];

static uint32_t i2c_errors, usb_drops, init_tries, zero_resets;
static int sensor_ok;
static int init_code;

static char *put_u32(char *p, uint32_t v)
{
    char tmp[10];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + v % 10U);
        v /= 10U;
    } while (v != 0U);
    while (n > 0) {
        *p++ = tmp[--n];
    }
    return p;
}

static char *put_i32(char *p, int32_t v)
{
    if (v < 0) {
        *p++ = '-';
        return put_u32(p, (uint32_t)(-v));
    }
    return put_u32(p, (uint32_t)v);
}

static char *put_str(char *p, const char *s)
{
    while (*s != '\0') {
        *p++ = *s++;
    }
    return p;
}

static char *put_hex8(char *p, uint8_t v)
{
    static const char h[] = "0123456789abcdef";
    *p++ = '0';
    *p++ = 'x';
    *p++ = h[v >> 4];
    *p++ = h[v & 0xFU];
    return p;
}

/* Durum satırını gönderici boşalana kadar dener (en fazla 20 ms). */
static void send_line_blocking(const char *buf, uint32_t len)
{
    uint32_t t0 = HAL_GetTick();
    while (!usb_cdc_try_write((const uint8_t *)buf, len)) {
        if (HAL_GetTick() - t0 > 20U) {
            return;
        }
    }
}

static void send_status(void)
{
    static const uint16_t fs_dps[4] = {250, 500, 1000, 2000};
    char buf[64];
    char *p = buf;

    if (sensor_ok) {
        p = put_str(p, "# ok who=");
        p = put_hex8(p, mpu6050_who_am_i());
        p = put_str(p, " gyro=");
        p = put_u32(p, fs_dps[mpu6050_gyro_fs()]);
        p = put_str(p, " accel=2 i2c_err=");
        p = put_u32(p, i2c_errors);
        p = put_str(p, " drop=");
        p = put_u32(p, usb_drops);
    } else {
        p = put_str(p, "# HATA kod=");
        p = put_i32(p, init_code);
        p = put_str(p, " who=");
        p = put_hex8(p, mpu6050_who_am_i());
        p = put_str(p, " deneme=");
        p = put_u32(p, init_tries);
    }
    *p++ = '\n';
    send_line_blocking(buf, (uint32_t)(p - buf));

    /* Ayrı satır: tek USB paketi 63 baytı aşmasın. */
    p = put_str(buf, "# sayac sifir_okuma=");
    p = put_u32(p, zero_resets);
    p = put_str(p, " yeniden_kurma=");
    p = put_u32(p, init_tries - 1U);
    *p++ = '\n';
    send_line_blocking(buf, (uint32_t)(p - buf));
}

static void try_init(mpu6050_gyro_fs_t fs)
{
    init_tries++;
    init_code = mpu6050_init(fs);
    sensor_ok = (init_code == 0);
}

/* TIM3 APB1'de: APB1 48 MHz, bölücü 1'den farklı olduğu için zamanlayıcı
 * saati 2 x 48 = 96 MHz. PSC 95 -> 1 MHz (1 sayım = 1 µs), ARR 19999 -> 20 ms.
 * CCR = darbe genişliği µs cinsinden. PA6 = TIM3_CH1, PA7 = TIM3_CH2 (AF2). */
static void servo_init(void)
{
    GPIO_InitTypeDef g = {0};
    TIM_OC_InitTypeDef oc = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLDOWN; /* sinyal kapalıyken hat LOW kalsın */
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &g);

    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 95;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 19999;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK) {
        Error_Handler();
    }
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0; /* 0 = darbe yok */
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
}

/* Yeni değer bir sonraki 20 ms periyodun başında geçerli olur (CCR ön
 * yüklemesi), yarım darbe çıkmaz. */
static void servo_set(int ch, uint32_t us)
{
    if (us != 0U) {
        if (us < SERVO_MIN_US) {
            us = SERVO_MIN_US;
        }
        if (us > SERVO_MAX_US) {
            us = SERVO_MAX_US;
        }
    }
    servo_us[ch] = us;
    if (ch == 0) {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, us);
    } else {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, us);
    }
}

static void send_servo_ack(void)
{
    char buf[32];
    char *p = put_str(buf, "# servo ");
    p = put_u32(p, servo_us[0]);
    *p++ = ' ';
    p = put_u32(p, servo_us[1]);
    *p++ = '\n';
    send_line_blocking(buf, (uint32_t)(p - buf));
}

/* "P<a> <b>" satırını çözer (baştaki 'P' alınmış, sondaki satır sonu yok). */
static void handle_servo_line(const char *s, uint32_t n)
{
    uint32_t v[2] = {0, 0};
    int k = 0, have = 0;

    for (uint32_t i = 0; i < n && k < 2; i++) {
        if (s[i] >= '0' && s[i] <= '9') {
            v[k] = v[k] * 10U + (uint32_t)(s[i] - '0');
            have = 1;
            if (v[k] > 100000U) {
                return; /* saçma değer, satırı yok say */
            }
        } else if (have) {
            k++;
            have = 0;
        }
    }
    if (have) {
        k++;
    }
    if (k != 2) {
        return;
    }
    servo_set(0, v[0]);
    servo_set(1, v[1]);
    send_servo_ack();
}

int main(void)
{
    GPIO_InitTypeDef gpio = {0};
    mpu6050_gyro_fs_t fs = MPU6050_GYRO_250;
    uint64_t cyc_total = 0;
    uint32_t cyc_last;
    uint32_t next;
    uint32_t last_blink = 0, last_retry = 0;
    uint32_t consecutive_err = 0;
    uint8_t rx[64];
    char line[24];
    uint32_t line_n = 0;
    int in_line = 0;

    HAL_Init();
    SystemClock_Config();
    DWT_Init();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio);

    servo_init();
    usb_cdc_init();
    try_init(fs);

    cyc_last = DWT->CYCCNT;
    next = cyc_last + SAMPLE_CYC;

    while (1) {
        /* PC'den emir */
        uint32_t n = usb_cdc_read(rx, sizeof(rx));
        for (uint32_t i = 0; i < n; i++) {
            if (in_line) {
                if (rx[i] == '\n' || rx[i] == '\r') {
                    handle_servo_line(line, line_n);
                    in_line = 0;
                } else if (line_n < sizeof(line)) {
                    line[line_n++] = (char)rx[i];
                } else {
                    in_line = 0; /* çok uzun, yok say */
                }
                continue;
            }
            if (rx[i] == 'P') {
                in_line = 1;
                line_n = 0;
            } else if (rx[i] == 'X') {
                servo_set(0, 0);
                servo_set(1, 0);
                send_servo_ack();
            } else if (rx[i] == '?') {
                send_status();
            } else if (rx[i] >= '0' && rx[i] <= '3') {
                fs = (mpu6050_gyro_fs_t)(rx[i] - '0');
                if (sensor_ok && mpu6050_set_gyro_fs(fs) != 0) {
                    i2c_errors++;
                }
                send_status();
            }
        }

        /* 100 Hz örnek. İşaretli fark DWT sarmasını (~44,7 s) doğru halleder. */
        if ((int32_t)(DWT->CYCCNT - next) >= 0) {
            uint32_t now = DWT->CYCCNT;
            next += SAMPLE_CYC;
            if ((int32_t)(now - next) >= 0) {
                next = now + SAMPLE_CYC; /* çok geride kaldıysak (init) yakala */
            }
            cyc_total += (uint32_t)(now - cyc_last);
            cyc_last = now;

            if (sensor_ok) {
                mpu6050_raw_t r;
                /* Sensör gücünü bir an kaybedip yeniden başlarsa uyku modunda
                 * açılır ve I2C'ye cevap verdiği hâlde her şeyi 0 okur
                 * (2026-11-19: gimbal sallanırken kablo teması, 800 örnek
                 * sıfır). Gerçek ölçümde altı eksenin birden tam 0 olması
                 * olanaksız: bunu hata say, aşağıdaki yeniden kurma devreye girsin. */
                int rd = mpu6050_read(&r);
                if (rd == 0 && r.accel[0] == 0 && r.accel[1] == 0 && r.accel[2] == 0
                    && r.gyro[0] == 0 && r.gyro[1] == 0 && r.gyro[2] == 0) {
                    rd = -1;
                    zero_resets++;
                }
                if (rd == 0) {
                    char buf[64];
                    char *p = put_u32(buf, (uint32_t)(cyc_total / (MCU_HZ / 1000000U)));
                    for (int k = 0; k < 3; k++) {
                        *p++ = ',';
                        p = put_i32(p, r.accel[k]);
                    }
                    *p++ = ',';
                    p = put_i32(p, r.temp);
                    for (int k = 0; k < 3; k++) {
                        *p++ = ',';
                        p = put_i32(p, r.gyro[k]);
                    }
                    *p++ = '\n';
                    if (!usb_cdc_try_write((const uint8_t *)buf, (uint32_t)(p - buf))) {
                        usb_drops++;
                    }
                    consecutive_err = 0;
                } else {
                    i2c_errors++;
                    /* Kablo oynadıysa: 3 ardışık hatadan (30 ms) sonra yeniden kur. */
                    if (++consecutive_err >= 3U) {
                        sensor_ok = 0;
                        init_code = -1;
                        consecutive_err = 0;
                    }
                }
            }
        }

        /* Sensör yoksa saniyede bir yeniden dene ve durumu bildir. */
        if (!sensor_ok && HAL_GetTick() - last_retry >= 1000U) {
            last_retry = HAL_GetTick();
            try_init(fs);
            send_status();
        }

        if (HAL_GetTick() - last_blink >= (sensor_ok ? 500U : 100U)) {
            last_blink = HAL_GetTick();
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        }
    }
}
