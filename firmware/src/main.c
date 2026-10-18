/*
 * Donanım spike'ı — adım 2-3: USB CDC echo + kart içi zaman ölçümü.
 *
 * Kart USB-C üzerinden PC'ye sanal seri port (COMx) olarak görünür; gelen her
 * paketi geri yollar. PC tarafı (firmware/tools/usb_rtt.py) gidiş-dönüş
 * süresini ölçer.
 *
 * Cevap paketi, gelen paketin aynısıdır; yalnız 4..11. baytlara kartın kendi
 * ölçümü yazılır (little-endian uint32, DWT çevrim sayısı, 1 çevrim = 1/96 MHz):
 *   [0..3]   sıra no (aynen geri)
 *   [4..7]   bu paketin gelişi ile bir öncekinin gelişi arası  -> döngü periyodu/jitter
 *   [8..11]  paketin gelişinden cevabın hazırlanmasına kadar   -> kartın tepki süresi
 *   [12..]   aynen geri
 * Geliş anı USB kesmesinde damgalanır. HIL'de kart pakete senkron çalışacağı
 * için (paket = tick, Karar 6) paketler arası süre kartın döngü periyodudur.
 *
 * Saat: HSE 25 MHz kristal -> PLL -> SYSCLK 96 MHz, USB 48 MHz.
 *   96 MHz seçildi (F411'in tavanı 100 MHz) çünkü USB tam 48 MHz ister ve
 *   100 MHz ile bu tutturulamaz.
 *
 * LED (PC13, ters mantık): 1 Hz yanıp sönme = çalışıyor.
 *   Hızlı (~10 Hz) yanıp sönme = saat kurulamadı (Error_Handler).
 *
 * Zamanlama pini PB0: bayt gelince HIGH, cevap USB'ye verilince LOW.
 *   Logic analyzer ile kartın echo'ya harcadığı süre görülür (adım 3).
 */
#include "stm32f4xx_hal.h"
#include "usb_cdc.h"

#define TIMING_PORT GPIOB
#define TIMING_PIN  GPIO_PIN_0

static void SystemClock_Config(void);
static void GPIO_Init(void);
static void DWT_Init(void);
void Error_Handler(void);

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

int main(void)
{
    uint8_t pending[63];
    uint32_t pending_len = 0;
    uint32_t last_blink = 0;
    uint32_t prev_rx = 0;
    int have_prev = 0;

    HAL_Init();
    SystemClock_Config();
    GPIO_Init();
    DWT_Init();
    usb_cdc_init();

    while (1) {
        if (pending_len == 0U) {
            pending_len = usb_cdc_read(pending, sizeof(pending));
            if (pending_len > 0U) {
                TIMING_PORT->BSRR = TIMING_PIN; /* set: tek komut, HAL çağrısından hızlı */
                uint32_t rx = usb_cdc_last_rx_cycles();
                /* İşaretsiz çıkarma sayaç taşmasını (her ~44,7 s) doğru halleder. */
                uint32_t period = have_prev ? rx - prev_rx : 0U;
                prev_rx = rx;
                have_prev = 1;
                if (pending_len >= 12U) {
                    put_u32(&pending[4], period);
                    put_u32(&pending[8], DWT->CYCCNT - rx);
                }
            }
        }
        if (pending_len > 0U && usb_cdc_try_write(pending, pending_len)) {
            pending_len = 0;
            TIMING_PORT->BSRR = (uint32_t)TIMING_PIN << 16U; /* reset */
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
     * USB (48)   = 192 / Q(4) = 48 MHz */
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
