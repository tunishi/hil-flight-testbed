/* Kartın ortak açılışı — bkz. include/board.h. main.c'den taşındı (2026-11-19),
 * davranış aynı. */
#include "stm32f4xx_hal.h"
#include "board.h"
#include "profile.h"

/* Kart içi zaman profili (include/profile.h); USB katmanı da yazar, bu yüzden
 * ortak dosyada tanımlı. */
volatile uint32_t g_prof[10];

void SystemClock_Config(void)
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

/* DWT: Cortex-M4'ün hata ayıklama birimindeki çevrim sayacı. Her işlemci
 * saatinde bir artar; 96 MHz'de çözünürlük ~10,4 ns. Kesme gerektirmez,
 * okumak tek bir bellek erişimi. */
void DWT_Init(void)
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
