/* Kartın ortak açılışı: saat (96 MHz), DWT çevrim sayacı, SysTick, hata
 * göstergesi. Uçuş firmware'i (main.c) ve IMU deneme firmware'i (imu_test.c)
 * aynı saati kullansın diye tek yerde. */
#ifndef BOARD_H
#define BOARD_H

#define MCU_HZ 96000000U

/* HSE 25 MHz -> PLL -> SYSCLK 96 MHz, USB 48 MHz, APB1 48 MHz, APB2 96 MHz. */
void SystemClock_Config(void);

/* DWT->CYCCNT her işlemci saatinde bir artar (~10,4 ns). */
void DWT_Init(void);

/* LED'i (PC13) hızlı yakıp söndürerek sonsuza dek bekler. */
void Error_Handler(void);

#endif
