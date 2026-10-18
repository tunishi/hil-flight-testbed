/*
 * HIL firmware — şimdilik ICD loopback modu.
 *
 * Kart USB-C üzerinden sanal seri port olarak görünür. Köprüden gelen bayt
 * akışını ICD çerçevesi olarak çözer (icd/c/icd_frame.c); her geçerli sensör
 * paketine bir aktüatör paketiyle cevap verir. Otopilot henüz yok: aktüatör
 * alanları sensör alanlarından PC'nin de hesaplayabileceği basit toplamlarla
 * üretilir (loopback_fill). PC tarafı (firmware/tools/icd_loopback.py) bu
 * toplamları kendisi de hesaplayıp karşılaştırır; böylece struct'ın her
 * alanının iki tarafta aynı ofsette olduğu uçtan uca doğrulanır.
 * Otopilot geldiğinde loopback_fill'in yerini autopilot_step() alacak.
 *
 * Zamanlama (DWT çevrim sayacı, 1 çevrim = 1/96 MHz):
 *   period_cyc  : bu sensör çerçevesiyle bir öncekinin tamamlanması arası
 *   compute_cyc : çerçevenin tamamlanmasından cevabın hazırlanmasına kadar
 * "Tamamlanma anı" = çerçevenin son baytını taşıyan USB paketinin kesmede
 * damgalandığı an. HIL'de kart pakete senkron çalışır (paket = tick, Karar 6).
 *
 * Saat: HSE 25 MHz -> PLL -> SYSCLK 96 MHz, USB 48 MHz.
 * LED (PC13): 1 Hz heartbeat. Hızlı yanıp sönme = saat kurulamadı.
 * PB0: sensör çerçevesi tamamlanınca HIGH, cevap USB'ye verilince LOW.
 */
#include <string.h>

#include "stm32f4xx_hal.h"
#include "usb_cdc.h"
#include "icd_frame.h"
#include "profile.h"

#define TIMING_PORT GPIOB
#define TIMING_PIN  GPIO_PIN_0

static void SystemClock_Config(void);
static void GPIO_Init(void);
static void DWT_Init(void);
void Error_Handler(void);

static icd_parser_t parser;
volatile uint32_t g_prof[10];

/* Otopilotun yerini tutan geçici fonksiyon. Toplama sırası PC tarafındaki
 * kontrolle aynı olmalı (float toplama sıraya duyarlıdır). Çarpma yok ki
 * derleyici FMA'ya çevirip PC ile bit düzeyinde farklı sonuç üretmesin. */
static void loopback_fill(const icd_sensor_t *s, icd_actuator_t *a)
{
    a->seq = s->seq;
    a->aileron = s->gyro[0] + s->gyro[1] + s->gyro[2];
    a->elevator = s->accel[0] + s->accel[1] + s->accel[2];
    a->rudder = s->mag[0] + s->mag[1] + s->mag[2];
    a->throttle = s->baro_pa + s->pitot_pa + s->gps_alt_m
                + s->gps_vel_ned[0] + s->gps_vel_ned[1] + s->gps_vel_ned[2];
    a->status = s->valid;
}

int main(void)
{
    uint8_t rx[64];
    uint8_t tx_frame[ICD_MAX_FRAME];
    uint32_t tx_len = 0;
    uint32_t last_blink = 0;
    uint32_t prev_done = 0;
    int have_prev = 0;

    HAL_Init();
    SystemClock_Config();
    GPIO_Init();
    DWT_Init();
    icd_parser_init(&parser);
    usb_cdc_init();

    while (1) {
        /* Önceki cevap henüz USB'ye verilmediyse yeni bayt okumuyoruz; gelen
         * baytlar halka tamponda bekler. Kilitli adımda bu durum olmaz. */
        if (tx_len == 0U) {
            uint32_t n = usb_cdc_read(rx, sizeof(rx));
            uint32_t t_read = DWT->CYCCNT;
            for (uint32_t i = 0; i < n; i++) {
                if (!icd_parser_feed(&parser, rx[i])) {
                    continue;
                }
                if (parser.msg_id != ICD_MSG_SENSOR_ID || parser.len != ICD_MSG_SENSOR_SIZE) {
                    continue;
                }

                uint32_t t_parsed = DWT->CYCCNT;
                uint32_t done = usb_cdc_last_rx_cycles();
                uint32_t irq_at_done = g_prof[9];
                TIMING_PORT->BSRR = TIMING_PIN;

                icd_sensor_t s;
                icd_actuator_t a;
                memcpy(&s, parser.payload, sizeof(s)); /* hizalı kopya */
                memset(&a, 0, sizeof(a));
                loopback_fill(&s, &a);
                uint32_t t_filled = DWT->CYCCNT;

                /* İşaretsiz çıkarma sayaç taşmasını (her ~44,7 s) doğru halleder. */
                a.period_cyc = have_prev ? done - prev_done : 0U;
                prev_done = done;
                have_prev = 1;
                a.rx_errors = (uint16_t)(parser.crc_errors + parser.len_errors);
                a.compute_cyc = DWT->CYCCNT - done;

                tx_len = icd_encode(ICD_MSG_ACTUATOR_ID, &a, sizeof(a),
                                    tx_frame, sizeof(tx_frame));
                g_prof[3] = t_read - done;
                g_prof[4] = t_parsed - done;
                g_prof[5] = t_filled - done;
                g_prof[6] = DWT->CYCCNT - done;
                g_prof[7]++;
                g_prof[8] = g_prof[9] - irq_at_done;
                /* Bir okumada birden fazla sensör çerçevesi varsa yalnız
                 * sonuncusu cevaplanır: köprü her cevabı bekler, bu durum
                 * ancak bir aksaklıktan sonra oluşur. */
            }
        }
        if (tx_len > 0U && usb_cdc_try_write(tx_frame, tx_len)) {
            tx_len = 0;
            TIMING_PORT->BSRR = (uint32_t)TIMING_PIN << 16U;
        }

        if (HAL_GetTick() - last_blink >= 500U) {
            last_blink = HAL_GetTick();
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        }
    }
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* VCO girişi = 25 MHz / M(25) = 1 MHz
     * VCO çıkışı = 1 MHz * N(192) = 192 MHz
     * SYSCLK     = 192 / P(2) = 96 MHz
     * USB (48)   = 192 / Q(4) = 48 MHz
     * 96 MHz seçildi (tavan 100 MHz) çünkü USB tam 48 MHz ister. */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 25;
    osc.PLL.PLLN = 192;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 4;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    /* AHB 96 MHz, APB1 48 MHz (sınır 50), APB2 96 MHz (sınır 100).
     * 96 MHz / 3.3 V için flash 3 bekleme durumu ister. */
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                  | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) {
        Error_Handler();
    }
}

static void GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET); /* LED başlangıçta sönük */
    gpio.Pin = GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio);

    HAL_GPIO_WritePin(TIMING_PORT, TIMING_PIN, GPIO_PIN_RESET);
    gpio.Pin = TIMING_PIN;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH; /* keskin kenar, ölçüm temiz olsun */
    HAL_GPIO_Init(TIMING_PORT, &gpio);
}

/* DWT: Cortex-M4'ün hata ayıklama birimindeki çevrim sayacı. Her işlemci
 * saatinde bir artar; 96 MHz'de çözünürlük ~10,4 ns. Kesme gerektirmez,
 * okumak tek bir bellek erişimi. */
static void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* HAL_Delay / HAL_GetTick için 1 ms'lik tik. */
void SysTick_Handler(void)
{
    HAL_IncTick();
}

void Error_Handler(void)
{
    /* Saat kurulamadıysa hâlâ HSI (16 MHz) üzerindeyiz; HAL_Delay'e
     * güvenmeden kaba bir bekleme döngüsüyle hızlı yanıp sön. */
    GPIO_InitTypeDef gpio = {0};

    __disable_irq();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_13;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOC, &gpio);
    while (1) {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        for (volatile uint32_t i = 0; i < 200000; i++) {
        }
    }
}
