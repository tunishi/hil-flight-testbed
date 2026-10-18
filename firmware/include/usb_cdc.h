/* USB sanal seri port: başlatma ve bayt akışı. */
#ifndef USB_CDC_H
#define USB_CDC_H

#include <stdint.h>

void usb_cdc_init(void);

/* Gelen baytlardan en fazla max tanesini buf'a kopyalar, kopyalananı döndürür. */
uint32_t usb_cdc_read(uint8_t *buf, uint32_t max);

/* Gönderici boşsa len baytı (<= 63) yollar ve 1 döndürür; meşgulse 0.
 * 63 sınırı: tek USB paketi, sıfır uzunluklu paket gerektirmez. Aktüatör
 * çerçevesi (37 B) buna sığar. */
int usb_cdc_try_write(const uint8_t *buf, uint32_t len);

/* Son USB paketinin geldiği an, DWT çevrim sayacı cinsinden (kesme içinde
 * damgalanır). Ana döngünün paketi ne zaman fark ettiğinden bağımsızdır. */
uint32_t usb_cdc_last_rx_cycles(void);

#endif
