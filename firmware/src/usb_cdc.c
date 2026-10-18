/*
 * USB CDC (sanal seri port) arayüzü.
 *
 * Alma: USB kesmesi her paket geldiğinde cdc_receive() çağrılır. Baytları
 * halka tampona yazıp bir sonraki paketi kabul etmeye hazırlanırız. Ana döngü
 * usb_cdc_read() ile tampondan okur. Kesme yazar, ana döngü okur; tek yazar
 * tek okur olduğu için kilit gerekmez.
 *
 * Gönderme: en fazla 63 bayt. 64 baytlık (paket boyunun tam katı) bir aktarım
 * USB'de "devamı var" anlamına gelir ve PC sıfır uzunluklu bir paket bekler;
 * 63 ile sınırlamak bu tuzaktan kaçırır.
 */
#include "usb_cdc.h"
#include "usbd_core.h"
#include "usbd_cdc.h"
#include "usbd_desc.h"

#define RX_RING_SIZE 1024U /* 2'nin kuvveti olmalı */

static USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t rx_packet[CDC_DATA_FS_MAX_PACKET_SIZE];
static uint8_t tx_packet[CDC_DATA_FS_MAX_PACKET_SIZE];
static uint8_t line_coding[7] = {0x00, 0x10, 0x0E, 0x00, 0x00, 0x00, 0x08}; /* 921600 8N1 */

static uint8_t rx_ring[RX_RING_SIZE];
static volatile uint32_t rx_head; /* kesme yazar */
static volatile uint32_t rx_tail; /* ana döngü yazar */
static volatile uint32_t rx_cycles; /* son paketin geliş anı (DWT) */

static int8_t cdc_init(void)
{
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, tx_packet, 0);
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, rx_packet);
    return USBD_OK;
}

static int8_t cdc_deinit(void)
{
    return USBD_OK;
}

static int8_t cdc_control(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
    /* Baud ayarı USB'de anlamsız (hat hep 12 Mbit/s), ama PC'deki terminal
     * programları sorar; söylediğini saklayıp aynısını geri veririz. */
    if (cmd == CDC_SET_LINE_CODING && length >= 7U) {
        memcpy(line_coding, pbuf, 7);
    } else if (cmd == CDC_GET_LINE_CODING && length >= 7U) {
        memcpy(pbuf, line_coding, 7);
    }
    return USBD_OK;
}

static int8_t cdc_receive(uint8_t *buf, uint32_t *len)
{
    rx_cycles = DWT->CYCCNT;
    for (uint32_t i = 0; i < *len; i++) {
        uint32_t next = (rx_head + 1U) & (RX_RING_SIZE - 1U);
        if (next == rx_tail) {
            break; /* tampon dolu: fazlası düşer */
        }
        rx_ring[rx_head] = buf[i];
        rx_head = next;
    }
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, rx_packet);
    USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    return USBD_OK;
}

static int8_t cdc_transmit_cplt(uint8_t *buf, uint32_t *len, uint8_t epnum)
{
    (void)buf;
    (void)len;
    (void)epnum;
    return USBD_OK;
}

static USBD_CDC_ItfTypeDef cdc_fops = {
    cdc_init, cdc_deinit, cdc_control, cdc_receive, cdc_transmit_cplt
};

void usb_cdc_init(void)
{
    USBD_Init(&hUsbDeviceFS, &FS_Desc, DEVICE_FS);
    USBD_RegisterClass(&hUsbDeviceFS, &USBD_CDC);
    USBD_CDC_RegisterInterface(&hUsbDeviceFS, &cdc_fops);
    USBD_Start(&hUsbDeviceFS);
}

uint32_t usb_cdc_read(uint8_t *buf, uint32_t max)
{
    uint32_t n = 0;

    while (n < max && rx_tail != rx_head) {
        buf[n++] = rx_ring[rx_tail];
        rx_tail = (rx_tail + 1U) & (RX_RING_SIZE - 1U);
    }
    return n;
}

uint32_t usb_cdc_last_rx_cycles(void)
{
    return rx_cycles;
}

int usb_cdc_try_write(const uint8_t *buf, uint32_t len)
{
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

    if (hcdc == NULL || hcdc->TxState != 0U || len > 63U) {
        return 0;
    }
    memcpy(tx_packet, buf, len);
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, tx_packet, len);
    return USBD_CDC_TransmitPacket(&hUsbDeviceFS) == USBD_OK;
}
